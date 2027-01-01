# SPDX-License-Identifier: MIT OR Apache-2.0
"""Dependency-free radix-2 FFT for the ESP32 DAC and ADC loopback experiment.
Power ratios are at the applied level, not corrected for backoff. No metrics without a qualified tone.
"""
import cmath, io, math, random, statistics, struct, sys
from pathlib import Path
from math import sin, cos, tau, log10, sqrt
from statistics import fmean, pstdev


def fft(v):
    if len(v)==1:
        return v
    a,b=fft(v[::2]),fft(v[1::2])
    c=[w*cmath.exp(-1j*tau*i/len(v)) for i,w in enumerate(b)]
    return [x+y for x,y in zip(a,c)]+[x-y for x,y in zip(a,c)]


def spectrum(v, fs, step_pass=True):
    n=len(v)
    if n<256 or n&(n-1) or not math.isfinite(fs) or fs<=0 or not all(map(math.isfinite,v)):
        raise ValueError('finite power-of-two record required')
    mu=fmean(v)
    w=[.35875-.48829*cos(tau*i/n)+.14128*cos(2*tau*i/n)-.01168*cos(3*tau*i/n) for i in range(n)]
    ft=fft([(x-mu)*y for x,y in zip(v,w)])
    top=n//2
    norm=n*sum(y*y for y in w)
    p=[abs(z)**2*(1 if i in (0,top) else 2)/norm for i,z in enumerate(ft[:top+1])]
    if not math.isclose(sum(p),sum(((x-mu)*y)**2 for x,y in zip(v,w))/sum(y*y for y in w),rel_tol=1e-10):
        raise ArithmeticError('Parseval power mismatch')
    # Require a resolved tone with the global peak in the CW search band.
    k=max(range(1,top+1),key=p.__getitem__)
    def bins(pos):
        return set(range(max(1,round(pos)-4),min(top,round(pos)+4)+1))
    def total(indices): return sum(p[i] for i in indices)
    sig=bins(k); ac=sum(p[1:]); power=total(sig)
    r={'n':n,'peak_hz':round(k*fs/n,3),'peak_band_rms':round(sqrt(power),5),
       'power_fraction':round(power/ac if ac else 0,6),'metrics':None}
    reasons=[]
    if k==top: reasons.append('Nyquist peak')
    if not step_pass: reasons.append('no static transfer')
    if not 500<=fs*k/n<=1800: reasons.append('out of CW band')
    if power<=.8*ac or power<25**2: reasons.append('weak or absent line')
    if min(v)<=0 or max(v)>=4095: reasons.append('rail contact')
    if reasons:
        return dict(r,reject=reasons)
    # Log-power parabolic interpolation, H2..H5 folded into first Nyquist zone.
    a,b,c=[math.log(max(1e-300,p[t])) for t in (k-1,k,k+1)]
    denom=a-2*b+c
    if not (denom<0):
        return dict(r,reject=['unresolved peak'])
    f=k+.5*(a-c)/denom
    harmonics=set()
    for j in range(2,6):
        folded=(j*f)%n
        region=bins(min(folded,n-folded))
        if region & (harmonics|sig) or len(region)!=9:
            return dict(r,reject=['unresolved harmonics'])
        harmonics |= region
    other=set(range(1,top+1))-sig
    noise=total(other-harmonics)
    distortion=total(harmonics)
    spur=max(total(bins(i)&other) for i in other)
    if min(noise,distortion,spur)<=0:
        return dict(r,reject=['unresolved residual'])
    sinad=10*log10(power/(noise+distortion))
    r['metrics']=dict(tone_Hz=fs*f/n, SINAD_dB=sinad, SNR_dB=10*log10(power/noise),
                      THD_dBc=10*log10(distortion/power), SFDR_dBc=10*log10(power/spur),
                      ENOB_bits=(sinad-1.76)/6.02)
    return r


def controls():
    for freq,snr,h2,h3,spur in [(211.,50,40,48,70),(199.31,54,47,55,37)]:
        rng=random.Random(2232)
        n=4096
        z=[rng.gauss(0,1) for _ in range(n)]; sd=pstdev(z)
        gain=lambda d:10**(-d/20)
        v=[]
        for i in range(n):
            t=tau*i/n
            x=sin(freq*t)+gain(h2)*sin(2*freq*t)+gain(h3)*sin(3*freq*t)+gain(spur)*sin(827*t)
            v.append(2048+1300*(x+gain(snr)*z[i]/(sd*sqrt(2))))
        noise=gain(snr)**2+gain(spur)**2
        dist=gain(h2)**2+gain(h3)**2
        truth=-10*log10(noise+dist)
        expected=dict(tone_Hz=freq*20000/n,SINAD_dB=truth,SNR_dB=-10*log10(noise),
                      THD_dBc=10*log10(dist),SFDR_dBc=min(h2,h3,spur),ENOB_bits=(truth-1.76)/6.02)
        got=spectrum(v,20000)['metrics']
        for name,ref in expected.items():
            tol=.15 if name in ('tone_Hz','ENOB_bits') else .9
            print('synthetic',freq,name,'target %.5f measured %.5f tolerance %.2f'%(ref,got[name],tol))
            if abs(ref-got[name])>tol: raise ArithmeticError(name)


def verified(path):
    import ebm_stream as rc
    wire=path.read_bytes(); frames=[]
    result=rc.verify(io.BytesIO(wire),lambda i,x: frames.append(x))
    if result!=(2,16384,len(wire)) or frames[0]!=frames[1] or len(frames[0])!=8192:
        raise ValueError('expected two copies of 8192 conversions')
    if wire[6]!=0 or wire[28+16384+6]!=1 or not all(0<=x<=4095 for x in frames[0]):
        raise ValueError('not RAW then DELTA_RICE or non-12-bit')
    print('EBM1 verified',result,'same codes: RAW == DELTA_RICE, CLOSE',rc.CLOSE.unpack(wire[-25:]))
    bad=bytearray(wire); bad[28+2*379]^=1
    try: rc.verify(io.BytesIO(bad))
    except ValueError as err:
        if str(err)!='crc': raise
        print('one payload bit flip: rejected by EBM1:',err)
    else: raise ValueError('bad CRC accepted')
    return frames[0]


def analyze(v,fs):
    def describe(label,x):
        print('%s n=%d min=%d max=%d mean=%.5f sigma=%.5f unique=%d changes=%d'%
              (label,len(x),min(x),max(x),fmean(x),pstdev(x),len(set(x)),sum(a!=b for a,b in zip(x,x[1:]))))
    describe('DAC_off',v[:2048]); base=v[1024:2048]; describe('off_tail',base)
    print('off_tail AC RMS dBFS (4096 codes, full-scale sine)',20*log10(max(1e-300,pstdev(base))*sqrt(2)/2048))
    print('off_tail FFT',spectrum(base,fs,False))
    means=[]
    for i,code in enumerate([48,144,96]*2):
        first=2048+256*i
        b=v[first:first+256]
        describe('DAC_%d'%code,b)
        means.append(fmean(b[-64:]))
    print('static final 64 means',means)
    threshold=max(100,10*pstdev(base))
    # Require reproducible separation in the same direction on both trials.
    steps=[means[i+2]-means[i] for i in (0,3)]+[means[i+1]-means[i+2] for i in (0,3)]
    transfer=min(steps)>threshold or max(steps)<-threshold
    print('threshold',threshold,'steps',steps,'transfer',transfer)
    cw=v[3584:7680]; describe('CW',cw); describe('CW_tail',cw[-2048:])
    describe('UP',v[7680:7936]); describe('DOWN',v[7936:]);
    print('CW live FFT',spectrum(cw,fs,transfer))
    print('CW tail FFT',spectrum(cw[-2048:],fs,transfer))

if __name__=='__main__':
    controls()
    if len(sys.argv)>1:
        analyze(verified(Path(sys.argv[1])),float(sys.argv[2]) if len(sys.argv)>2 else 20000.)
