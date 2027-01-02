/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host checks for the OTG link: the real driver and the real apps against a model of the chip and of a USB host.
 *
 * The model stops at the first thing the documentation forbids: an unknown register, a controller without clock, a FIFO
 * touched beside the DMA, a transfer started on top of another, a watchdog write without its key. It cannot tell whether
 * the documentation is right about the silicon. Every scenario is a process of its own. It ends with a chip reset, and
 * the way back to USB Serial/JTAG is checked there. With two file names, it only writes a raw and a compressed capture
 * to them, for host/ebm_stream.py. With one, it writes what bench/firmware/otg_stall_main.c sends to a PC that pauses,
 * for bench/otg_stall_test.py. */
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "capture_stream.h"
#include "cpu1_rt.h"
#include "dwc2_otg_s3.h"
#include "ebm_telemetry.h"
#include "usb_packets.h"

#define B(k) (1u << (k))
#define MS   1000000ull

static u64 now;                  /* ns */
static u32 access_ns = 62u;      /* about 15 CPU cycles */
static u32 frame_ns = 105000u;   /* CPU time to encode, check and copy a frame of 1,024 samples */
static u32 patience_ns = 500000u; /* how long the host stays away after a NAK: the worst PC measured so far */
static u32 dma_ns = 1500u;       /* to bring a packet from memory into the FIFO */
static u32 prefetch = 7u;        /* packets that the DMA keeps there. With 1 it reads the memory as late as it can */
static u32 seed = 1u;

static u32 rnd(void)
{
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return seed;
}

/* ---- The chip around the controller ---- */

enum { CORE_RESET = 3, SYSTEM_RESET = 16 }; /* reset causes. Only the second one includes the RTC domain */
enum { NOTHING, SERIAL_JTAG, OTG_LINK };    /* what the host sees on the bus */

static struct { u32 usb_conf, option1, wdt_conf, wdt_hold, key; u64 fed; } rtc;
static struct { u32 clk0, rst0, rst1, wrap, pad[2], signal[4]; } sys;
static u32 efuse_wdt, core_id = 0x4f54400au, core_stuck;
static int serial_restarted, bus = SERIAL_JTAG, bus_changes;
static u64 bus_since, opened, pulled;
static void (*at_reset)(int cause);

static void core_defaults(void);

static int on_bus(void)
{
    if ((rtc.usb_conf & (B(20) | B(19))) != (B(20) | B(19))) return sys.rst1 & B(10) ? NOTHING : SERIAL_JTAG;
    extern u32 dctl;
    if (sys.rst0 & B(23) || !(sys.clk0 & B(23)) || !(sys.wrap & B(18)) || sys.wrap & B(2)) return NOTHING;
    if (sys.wrap & B(12)) return NOTHING; /* the driver only ever overrides the pulls to leave the bus */
    return dctl & 2u || sys.signal[2] != (B(7) | 0x38u) ? NOTHING : OTG_LINK;
}

/* A host needs to see the lines low for a while between two devices. */
static void bus_check(void)
{
    int is = on_bus();
    if (is == bus) return;
    if (is != NOTHING) assert(bus == NOTHING && now - bus_since >= 20u * MS);
    bus = is;
    bus_since = now;
    ++bus_changes;
}

static void chip_defaults(int cause)
{
    if (cause == SYSTEM_RESET) memset(&rtc, 0, sizeof rtc);
    memset(&sys, 0, sizeof sys);
    sys.clk0 = B(23);
    sys.wrap = B(20) | B(19) | B(18);
    core_defaults();
}

static void chip_reset(int cause)
{
    chip_defaults(cause);
    at_reset(cause);
    exit(0);
}

static void host_step(void);
static void fetch(u32 n);
static u64 host_due;
static void (*other_core)(void);

static void tick(u32 ns)
{
    static int in_host;
    now += ns;
    if (rtc.wdt_conf & B(31) && (now - rtc.fed) * 136u / 1000000u >= (u64)rtc.wdt_hold << (1u + efuse_wdt)) {
        assert((rtc.wdt_conf >> 28 & 7u) == 4u); /* any other action would leave the transceiver where it is */
        chip_reset(SYSTEM_RESET);
    }
    if (in_host) return;
    in_host = 1;
    fetch(0u);
    fetch(1u);
    while (host_due <= now) host_step();
    if (other_core) other_core();
    in_host = 0;
}

u32 cycles(void)
{
    tick(access_ns / 6u + 1u);
    return (u32)(now * CPU_MHZ / 1000u);
}

static void spend(u64 ns)
{
    for (u64 end = now + ns; now < end;) tick(1000u);
}

void delay_us(u32 us)
{
    spend(us * 1000ull);
}

/* ---- The controller: buffer DMA, dedicated FIFOs ---- */

enum { ENABLE = 31, DISABLE = 30, DATA0 = 28, SNAK = 27, CNAK = 26, STALL = 21, NAK_ON = 17, PID = 16, ACTIVE = 15 };
enum { DONE = 0, DISABLED = 1, SETUP_DONE = 3, ASKED_EMPTY = 4, STATUS_SEEN = 5, NAK_ACTIVE = 6, NAK_SENT = 13, SETUP_STORED = 15 };

u32 dctl;
static u32 gahbcfg, gdfifocfg, diepmsk, doepmsk, daintmsk;
static u32 gusbcfg, gintsts, dcfg, grxfsiz, busy_reads, setup_open, own_address, configuration, dsts_read, answered;
static struct {
    u32 ctl, flags, dma, start, depth, packets, bytes, left, words, fifo_pkts; /* packets and left are DIEPTSIZ, which counts down */
    u64 ready; /* when the DMA can bring the next packet */
    u8 fifo[1024];
} in[2];
static struct { u32 ctl, tsiz, flags, dma; } out[2];

static void core_defaults(void)
{
    memset(in, 0, sizeof in);
    memset(out, 0, sizeof out);
    in[0].ctl = B(ACTIVE) | 3u;
    out[0].ctl = B(ACTIVE);
    dctl = 0x2000u; /* attached, as the SVD file has it */
    gahbcfg = gdfifocfg = diepmsk = doepmsk = daintmsk = 0u;
    gusbcfg = gintsts = setup_open = own_address = dsts_read = answered = 0u;
    dcfg = 0x08100000u; /* RESVALID = 2, EPMISCNT = 4 reset defaults */
    grxfsiz = 256u;
}

/* What the driver gave the DMA: the lower half of a pointer to something static. So it is not far from any other. */
static u8 *memory(u32 address)
{
    const uintptr_t here = (uintptr_t)&rtc;
    assert(!(address & 3u));
    return (u8 *)(here + (uintptr_t)(intptr_t)(i32)(address - (u32)here));
}

/* The DMA fills the FIFO while there is room for a whole packet. Its counter of packets has 3 bits. */
static void fetch(u32 n)
{
    while (in[n].left && in[n].ctl & B(ENABLE) && now >= in[n].ready && in[n].fifo_pkts < prefetch) {
        const u32 k = in[n].left < 64u ? in[n].left : 64u, words = (k + 3u) / 4u;
        if (in[n].depth - in[n].words < words) return;
        memcpy(in[n].fifo + 4u * in[n].words, memory(in[n].dma), k);
        in[n].words += words;
        in[n].dma += 4u * words;
        in[n].left -= k;
        ++in[n].fifo_pkts;
        in[n].ready = now + dma_ns;
    }
}

static u32 core_read(u32 o)
{
    u32 n = o >> 5 & 1u, events = 0u;
    switch (o) {
    case 0x008: return gahbcfg;
    case 0x010:
        if (busy_reads) --busy_reads;
        return (core_stuck ? 0u : B(31)) | (busy_reads ? B(0) | B(4) | B(5) : 0u);
    case 0x014:
        for (u32 i = 0u; i < 2u; ++i) {
            if (in[i].flags & diepmsk && daintmsk >> i & 1u) events |= B(18);
            if (out[i].flags & doepmsk && daintmsk >> (16u + i) & 1u) events |= B(19);
        }
        return gintsts | events | (sys.signal[0] != (B(7) | 0x38u));
    case 0x024: return grxfsiz;
    case 0x028: return in[0].depth << 16 | in[0].start;
    case 0x040: return core_id;
    case 0x104: return in[1].depth << 16 | in[1].start;
    case 0x800: return dcfg;
    case 0x808: dsts_read = 1u; return 3u << 1; /* full speed, 48 MHz PHY */
    case 0x900: case 0x920: return in[n].ctl;
    case 0x908: case 0x928: return in[n].flags;
    case 0x910: case 0x930: return in[n].packets << 19 | in[n].left;
    case 0x914: case 0x934: return in[n].dma;
    case 0x918: case 0x938: return in[n].fifo_pkts >= 7u ? 0u : in[n].depth - in[n].words;
    case 0xb00: case 0xb20: return out[n].ctl;
    case 0xb08: case 0xb28: return out[n].flags;
    case 0xb14: case 0xb34: return out[n].dma;
    }
    fprintf(stderr, "read of controller register %#x\n", o); /* the FIFOs belong to the DMA */
    abort();
}

static void in_control(u32 n, u32 v)
{
    const u32 set = n ? 0x03ec87ffu : 3u; /* packet size, active, type, stall, FIFO: EP0 takes MPS and a stall */
    const u32 had_nak = in[n].flags & B(NAK_ACTIVE);
    in[n].ctl = (in[n].ctl & ~set) | (v & (set | B(STALL)));
    if (v & B(DATA0)) in[n].ctl &= ~B(PID);
    if (v & B(SNAK)) {
        if (!(v & B(DISABLE))) assert(!had_nak); /* W1C DIEPINT.INEPNakEff must be cleared before waiting on SNAK */
        in[n].ctl |= B(NAK_ON), in[n].flags |= B(NAK_ACTIVE);
    }
    if (v & B(CNAK)) in[n].ctl &= ~B(NAK_ON); /* CNAK does not clear W1C DIEPINT.INEPNakEff */
    if (v & B(DISABLE)) {
        assert(!(v & B(ENABLE)) && (in[n].ctl & B(ENABLE)) && had_nak);
        in[n].ctl &= ~B(ENABLE);
        in[n].flags |= B(DISABLED);
    } else if (v & B(ENABLE) && !(in[n].ctl & B(ENABLE))) {
        in[n].bytes = in[n].left;
        in[n].ready = now + dma_ns;
        assert(gahbcfg & B(5) && !(in[n].dma & 3u));
        assert(!(in[n].flags & B(NAK_ACTIVE)));
        assert(in[n].packets - 1u < (n ? 127u : 1u) && in[n].bytes <= 64u * in[n].packets); /* a counter of 7 bits */
        assert(in[n].packets == 1u || in[n].bytes > 64u * (in[n].packets - 1u));
        assert(!in[n].words); /* leftovers of the last transfer */
        if (n) {
            assert(configuration == 1u && !(in[1].flags & B(DONE)));
            assert((in[1].ctl & 0x03ec87ffu) == (1u << 22 | 2u << 18 | B(ACTIVE) | 64u));
        } else {
            assert((in[0].ctl & 3u) == 0u);
        }
        in[n].ctl |= B(ENABLE);
    }
}

static void out_control(u32 n, u32 v)
{
    const u32 set = n ? 0x002c87ffu : 0u;
    out[n].ctl = (out[n].ctl & ~set) | (v & (set | B(STALL)));
    if (v & B(DATA0)) out[n].ctl &= ~B(PID);
    if (v & B(SNAK)) out[n].ctl |= B(NAK_ON);
    if (v & B(CNAK)) {
        assert(n || answered); /* data behind a SETUP packet could lock up the DMA. Only an answer is followed by none */
        out[n].ctl &= ~B(NAK_ON);
    }
    if (v & B(ENABLE) && !(out[n].ctl & B(ENABLE))) {
        assert(out[n].tsiz == ((n ? 0u : 3u << 29) | 1u << 19 | 64u) && out[n].dma && gahbcfg & B(5));
        if (n) assert((out[1].ctl & 0x000c87ffu) == (2u << 18 | B(ACTIVE) | 64u));
        out[n].ctl |= B(ENABLE);
    }
}

static void core_write(u32 o, u32 v)
{
    u32 n = o >> 5 & 1u;
    assert(!(sys.rst0 & B(23)) && sys.clk0 & B(23));
    switch (o) {
    case 0x008: /* internal DMA, bursts of 4, no interrupt. Its own memory has to be known by then */
        assert(v == (B(5) | 3u << 1) && gdfifocfg);
        gahbcfg = v;
        return;
    case 0x00c: gusbcfg = v; return;
    case 0x010:
        busy_reads = core_stuck ? ~0u : 3u;
        if (v & B(0)) core_defaults();
        for (u32 i = 0u; i < 2u && v & B(5); ++i) {
            if ((v >> 6 & 31u) != i && (v >> 6 & 31u) != 16u) continue;
            assert(!(in[i].ctl & B(ENABLE)));
            in[i].words = in[i].fifo_pkts = in[i].left = 0u;
        }
        return;
    case 0x014: gintsts &= ~v; return;
    case 0x024: grxfsiz = v; return;
    case 0x028: in[0].start = v & 0xffffu; in[0].depth = v >> 16; return;
    case 0x05c: assert(!gahbcfg); gdfifocfg = v; return;
    case 0x104: in[1].start = v & 0xffffu; in[1].depth = v >> 16; return;
    case 0x800: /* a new address counts once its request is complete */
        assert((v & 0xfc7c0007u) == 0x08100007u);
        dcfg = v;
        if (!(v >> 4 & 127u)) own_address = 0u;
        return;
    case 0x804: dctl = v; return;
    case 0x810: diepmsk = v; return;
    case 0x814: doepmsk = v; return;
    case 0x81c: daintmsk = v; return;
    case 0x900: case 0x920: in_control(n, v); return;
    case 0x908: case 0x928: in[n].flags &= ~v; return;
    case 0x910: case 0x930:
        assert(!(in[n].ctl & B(ENABLE)));
        in[n].packets = v >> 19;
        in[n].left = v & 0x7ffffu;
        return;
    case 0x914: case 0x934: assert(!(in[n].ctl & B(ENABLE))); in[n].dma = v; return;
    case 0xb00: case 0xb20: out_control(n, v); return;
    case 0xb08: case 0xb28: out[n].flags &= ~v; return;
    case 0xb10: case 0xb30: assert(!(out[n].ctl & B(ENABLE))); out[n].tsiz = v; return;
    case 0xb14: case 0xb34: assert(!(out[n].ctl & B(ENABLE))); out[n].dma = v; return;
    }
    fprintf(stderr, "write to controller register %#x\n", o);
    abort();
}

u32 ebm_host_read(u32 a)
{
    tick(access_ns);
    switch (a) {
    case 0x600c0018: return sys.clk0;
    case 0x600c0020: return sys.rst0;
    case 0x600c0024: return sys.rst1;
    case 0x60008000: return 0x1c00a000u;
    case 0x60008120: return rtc.usb_conf;
    case 0x60007034: return efuse_wdt << 16;
    case 0x60007044: return 0x00abcdefu; /* a made-up MAC address, 02:00:00:AB:CD:EF */
    case 0x60007048: return 0x5a5a0200u;
    case 0x60009050: return sys.pad[0];
    case 0x60009054: return sys.pad[1];
    }
    assert(a >= 0x60080000u && a < 0x60083000u);
    return core_read(a - 0x60080000u);
}

void ebm_host_write(u32 a, u32 v)
{
    tick(access_ns);
    if (a >= 0x60008098u && a <= 0x600080acu) assert(rtc.key == 0x50d83aa1u);
    switch (a) {
    case 0x600c0018: assert(sys.clk0 == (v & ~B(23)) || sys.clk0 == v); sys.clk0 = v; break;
    case 0x600c0020: assert(!((sys.rst0 ^ v) & ~B(23))); sys.rst0 = v; if (v & B(23)) core_defaults(); break;
    case 0x600c0024: assert(!((sys.rst1 ^ v) & ~B(10))); sys.rst1 = v; serial_restarted |= v & B(10) && !bus; break;
    case 0x60008000:
        assert(v == (0x1c00a000u | B(31)) && bus == SERIAL_JTAG); /* the port is there before the chip restarts */
        chip_reset(CORE_RESET);
        break;
    case 0x60008098: rtc.wdt_conf = v; break;
    case 0x6000809c: rtc.wdt_hold = v; break;
    case 0x600080ac: rtc.fed = now; break;
    case 0x600080b0: rtc.key = v; break;
    case 0x60008120:
        rtc.usb_conf = v;
        if (v & B(20)) { /* the point of no return: everything has to be ready */
            assert(rtc.wdt_conf & B(31) && sys.pad[0] >> 10 == 3u && sys.pad[1] >> 10 == 3u && gusbcfg & B(30));
            assert(sys.wrap & B(12) && in[0].start == grxfsiz && in[1].start == in[0].start + in[0].depth);
            assert(in[1].depth <= 7u * 16u && grxfsiz >= 13u + 1u + 34u + 14u);
            assert(gahbcfg && gdfifocfg >> 16 >= in[1].start + in[1].depth && (gdfifocfg >> 16) + 14u <= 256u);
            opened = now;
        }
        break;
    case 0x6000812c: rtc.option1 = v; break;
    case 0x60009050: sys.pad[0] = v; break;
    case 0x60009054: sys.pad[1] = v; break;
    case 0x6000423c: case 0x60004240: case 0x60004244: case 0x60004248: sys.signal[(a - 0x6000423cu) / 4u] = v; break;
    case 0x60039000: assert(!(sys.rst0 & B(23))); sys.wrap = v; break;
    default:
        assert(a >= 0x60080000u && a < 0x60083000u);
        core_write(a - 0x60080000u, v);
    }
    bus_check();
}

/* ---- What the host's packets do to the controller ---- */

enum { NAK = -1, STALLED = -2, SILENCE = -3, TIMEOUT = -4 };

static int addressed(u32 address, u32 n)
{
    if (bus != OTG_LINK || address != own_address) return 0;
    if (!n && setup_open) { /* the first packet after SETUP packets closes that stage */
        setup_open = 0u;
        if (!(out[0].flags & (B(SETUP_DONE) | B(STATUS_SEEN)))) out[0].flags |= B(SETUP_DONE);
    }
    return 1;
}

static int ask_in(u32 address, u32 n, u8 *data)
{
    if (!addressed(address, n) || !(in[n].ctl & B(ACTIVE))) return SILENCE;
    if (in[n].ctl & B(STALL)) return STALLED;
    u32 k = in[n].bytes < 64u ? in[n].bytes : 64u;
    if (!(in[n].ctl & B(ENABLE)) || in[n].ctl & B(NAK_ON) || (k && !in[n].fifo_pkts)) {
        in[n].flags |= B(NAK_SENT) | (!in[n].fifo_pkts ? B(ASKED_EMPTY) : 0u);
        return NAK;
    }
    memcpy(data, in[n].fifo, k);
    return (int)k;
}

static void took_in(u32 n, u32 k)
{
    u32 words = (k + 3u) / 4u;
    if (k) {
        assert(in[n].fifo_pkts && in[n].words >= words);
        --in[n].fifo_pkts;
        in[n].words -= words;
        memmove(in[n].fifo, in[n].fifo + 4u * words, 4u * in[n].words);
    }
    in[n].bytes -= k;
    in[n].ctl ^= B(PID);
    if (!n && !k) own_address = dcfg >> 4 & 127u;
    if (--in[n].packets) return;
    in[n].ctl = (in[n].ctl & ~B(ENABLE)) | B(NAK_ON);
    in[n].flags |= B(DONE);
}

/* The DMA stores a packet, and then the endpoint is off until the driver is ready for another one. */
static void store(u32 n, const u8 *data, u32 k, u32 flags)
{
    if (k) memcpy(memory(out[n].dma), data, k);
    out[n].dma += (k + 3u) & ~3u;
    out[n].ctl = (out[n].ctl & ~B(ENABLE)) | B(NAK_ON);
    out[n].flags |= B(DONE) | flags;
}

static int send_out(u32 address, u32 n, const u8 *data, u32 k)
{
    if (!addressed(address, n) || !(out[n].ctl & B(ACTIVE))) return SILENCE;
    if (out[n].ctl & B(STALL)) return STALLED;
    if (!(out[n].ctl & B(ENABLE)) || out[n].ctl & B(NAK_ON)) return NAK;
    out[n].ctl ^= B(PID);
    store(n, data, k, n ? 0u : B(STATUS_SEEN));
    return 0;
}

static void send_setup(u32 address, const u8 *data)
{
    if (bus != OTG_LINK || address != own_address) return;
    assert(dsts_read && !(gintsts & B(13)) && (in[0].ctl & 3u) == 0u);
    assert(out[0].ctl & B(ENABLE)); /* DWC2 >= v3.00a requires DOEPCTL0.EPENA = 1 to accept SETUP */
    answered = data[0] >> 7 && (data[6] || data[7]);
    store(0u, data, 8u, B(SETUP_STORED));
    in[0].ctl = (in[0].ctl & ~B(STALL)) | B(NAK_ON);
    out[0].ctl &= ~B(STALL);
    setup_open = 1u;
    if (data[0] == 0u && data[1] == 9u) configuration = data[2];
}

/* ---- The host: a list of things to do ---- */

enum { REST, RESET, CONTROL, LETTER, READ, READ_ALL, READ_LINE, AWAY, FORGET, SUSPEND, PULL, RANDOM };
typedef struct { u8 what, type, request; u16 value, index, length; int expect; } step_t;
#define ASK(type, request, value, index, length, expect) { CONTROL, type, request, value, index, length, expect }
#define DO(what)                { what, 0u, 0u, 0u, 0u, 0u, 0 }
#define FOR(what, ms)           { what, 0u, 0u, ms, 0u, 0u, 0 }
#define SAY(letter)             { LETTER, 0u, 0u, letter, 0u, 0u, 0 } /* 0: an empty packet */
#define UNHALT(endpoint)        ASK(0x02u, 1u, 0u, endpoint, 0u, 0)
#define STATISTICS              ASK(0xc0u, 1u, 0u, 0u, 64u, 12)
#define ENUMERATE               DO(RESET), ASK(0x00u, 5u, 9u, 0u, 0u, 0), ASK(0x00u, 9u, 1u, 0u, 0u, 0)

static const step_t *step;
static u8 answer[64][256];
static u32 done, phase, address, in_pid, out_pid, last_n, control_n;
static u64 since;
static u8 setup[8], packet[64], wire[1u << 22];
static u32 wire_n, parsed, closed, packets, empty; /* empty: packets without data in the middle of a capture */

static void next(int result)
{
    if (step->what != RANDOM && result != step->expect) {
        fprintf(stderr, "step %u: %d, not %d\n", done, result, step->expect);
        abort();
    }
    ++done;
    if (step->what != RANDOM) ++step;
    phase = 0u;
    since = now;
}

static void control(const step_t *s)
{
    u8 *data = answer[done % 64u];
    int r, reads = s->type >> 7 && s->length;
    if (now - since > (step->what == RANDOM ? 3u : 500u) * MS) {
        next(TIMEOUT);
        return;
    }
    host_due = now + 5000u;
    if (phase == 0u) {
        const u8 bytes[8] = { s->type, s->request, (u8)s->value, (u8)(s->value >> 8), (u8)s->index, (u8)(s->index >> 8),
                              (u8)s->length, (u8)(s->length >> 8) };
        memcpy(setup, bytes, 8u);
        send_setup(address, setup);
        control_n = 0u;
        phase = s->length ? 1u : 2u;
        return;
    }
    if (phase == 1u) { /* data */
        r = reads ? ask_in(address, 0u, packet) : send_out(address, 0u, packet, s->length < 64u ? s->length : 64u);
        if (r == STALLED) next(r);
        if (r < 0) return;
        if (reads) {
            took_in(0u, (u32)r);
            assert(control_n + (u32)r <= s->length && control_n + (u32)r <= 256u);
            memcpy(data + control_n, packet, (size_t)r);
            control_n += (u32)r;
        }
        if (!reads || r < 64 || control_n == s->length) phase = 2u;
        return;
    }
    r = reads ? send_out(address, 0u, NULL, 0u) : ask_in(address, 0u, packet); /* status */
    if (r == STALLED) next(r);
    if (r < 0) return;
    if (!reads) {
        assert(r == 0);
        took_in(0u, 0u);
    }
    if (s->type == 0u && s->request == 5u) address = s->value & 127u;
    if ((s->type == 0u && s->request == 9u) || (s->type == 1u && s->request == 11u)) in_pid = out_pid = 0u;
    if (s->type == 2u && s->request == 1u && s->index == 0x81u) in_pid = 0u;
    if (s->type == 2u && s->request == 1u && s->index == 0x01u) out_pid = 0u;
    next((int)control_n);
}

/* A bulk packet of 64 bytes takes 1/19 ms on the bus. The host asks again 3.4 us after the last one. */
static void read_stream(void)
{
    if (phase == 1u) {
        took_in(1u, last_n);
        in_pid ^= 1u;
        assert(wire_n + last_n <= sizeof wire);
        memcpy(wire + wire_n, packet, last_n);
        wire_n += last_n;
        ++packets;
        empty += !last_n && !closed;
        for (u32 size; !closed && wire_n - parsed >= 28u; parsed += 28u + size) {
            memcpy(&size, wire + parsed + 20u, 4u);
            if (wire_n - parsed < 28u + size) break;
            closed = wire[parsed + 5u] & 1u;
        }
        phase = 0u;
        host_due = now + 3400u;
        if (closed && last_n < 64u && (step->what != READ_LINE || wire[wire_n - 1u] == '\n')) next(0);
        return;
    }
    if (step->what == READ && now - since >= step->value * MS && in_pid) { /* leave the data toggle set */
        next(0);
        return;
    }
    assert(step->what == READ || now - since < step->value * MS); /* the close record never came */
    int r = ask_in(address, 1u, packet);
    assert(r == NAK || r >= 0);
    host_due = now + patience_ns;
    if (r < 0) return;
    assert((in[1].ctl >> PID & 1u) == in_pid);
    last_n = (u32)r;
    phase = 1u;
    host_due = now + (u64)(1000000u / 19u - 3400u) * (last_n + 13u) / 77u;
}

static void host_step(void)
{
    static int seen;
    host_due = now + 20000u;
    if (!step || bus != OTG_LINK || pulled) {
        since = now;
        return;
    }
    if (!seen && now - since < 100u * MS) return; /* let the contacts settle */
    seen = 1;
    switch (step->what) {
    case REST: return;
    case RESET:
        if (phase++ == 0u) {
            gintsts |= B(12);
            in[0].ctl = (in[0].ctl & ~B(STALL)) | 3u;
            out[0].ctl &= ~(B(ENABLE) | B(STALL));
            in[1].ctl &= ~B(ACTIVE);
            out[1].ctl &= ~B(ACTIVE);
            setup_open = address = configuration = dsts_read = 0u;
            host_due = now + 15u * MS;
            return;
        }
        gintsts |= B(13);
        host_due = now + 10u * MS;
        next(0);
        return;
    case CONTROL: control(step); return;
    case LETTER:
        packet[0] = (u8)step->value;
        assert((out[1].ctl >> PID & 1u) == out_pid);
        if (send_out(address, 1u, packet, !!step->value)) {
            assert(now - since < 500u * MS);
            return;
        }
        out_pid ^= 1u;
        next(0);
        return;
    case READ: case READ_ALL: case READ_LINE: read_stream(); return;
    case AWAY:
        if (now - since >= step->value * MS) next(0);
        return;
    case FORGET:
        wire_n = parsed = closed = packets = 0u; /* but not empty */
        next(0);
        return;
    case SUSPEND: case PULL:
        if (phase++ == 0u) {
            host_due = now + 3u * MS;
            return;
        }
        gintsts |= B(11);
        if (step->what == SUSPEND) next(0); else pulled = now;
        return;
    case RANDOM: {
        static step_t s;
        static const u16 likely[] = { 0x0680, 0x0500, 0x0900, 0x0880, 0x0080, 0x0082, 0x0102, 0x0b01, 0x0a81, 0x01c0 };
        if (phase == 0u && done >= step->value) {
            address = own_address; /* whatever the last request made it */
            ++step;
            since = now;
            return;
        }
        if (phase == 0u) {
            u16 r = rnd() % 4u ? likely[rnd() % 10u] : (u16)rnd();
            s.what = RANDOM;
            s.type = (u8)r;
            s.request = (u8)(r >> 8);
            s.value = (u16)(rnd() % 3u ? rnd() % 4u | (rnd() % 5u) << 8 : rnd());
            s.index = (u16)(rnd() % 2u ? (rnd() % 2u ? 0x81u : 0x01u) : rnd());
            s.length = (u16)(rnd() % 2u ? 0u : rnd() % 256u);
            address = own_address;
        }
        control(&s);
        return;
    }
    }
}

/* ---- The app ---- */

void flush(void) {}
static void send_log(void) {}

/* The app only prints if the controller did not start. The port must still be the old one then. */
static void line(const char *key, u32 value)
{
    static int calls;
    assert(!strcmp(key, "otg_failed") && value == 1u && !bus_changes && bus == SERIAL_JTAG && !(rtc.wdt_conf & B(31)));
    if (++calls == 3) exit(0);
}

static int timed_send(ebm_capture_t *c, u32 codec, u32 lanes, const i16 *x, u32 n)
{
    spend(frame_ns);
    return ebm_capture_send(c, codec, lanes, x, n);
}

#define main app_main
#define ebm_capture_send timed_send
#include "../apps/otg_stream_main.c"
#undef ebm_capture_send
#undef main

#define main stall_main
#include "../../bench/firmware/otg_stall_main.c"
#undef main

/* The other core of that one. It takes no time here, but each pair of samples comes at its moment: every 4 us. */
static void core_1(void)
{
    static u64 due;
    if (!go) due = now;
    while (go && (go == 'L' ? now >= due : at.word != HEAD || ebm_otg_room() >= FRAME || stop)) {
        if (at.word == HEAD && stop) go = 0u; else make_pair();
        due += 4000u;
    }
}

int ebm_cpu1_start(ebm_cpu1_fn_t fn)
{
    assert(fn == core1);
    other_core = core_1;
    return 1;
}

/* ---- Scenarios ---- */

/* The ROM loader is about to start, and esptool can reach it. */
static void back_in_rom(int cause)
{
    bus_check();
    assert(cause == CORE_RESET && bus == SERIAL_JTAG && bus_changes == 4 && serial_restarted);
    assert(rtc.option1 == 1u && !(rtc.wdt_conf & B(31)) && rtc.usb_conf == 0u);
    assert(ebm_otg_diag.grxfsiz == 64u && ebm_otg_diag.gnptxfsiz == (16u << 16 | 64u));
    assert(ebm_otg_diag.dieptxf1 == (112u << 16 | 80u) && ebm_otg_diag.dsts == (3u << 1) && ebm_otg_diag.gahbcfg == 0x26u);
    assert(now - opened < 15200u * MS);
}

static const char *save_as;

/* Everything the app sent, sample by sample. */
static void check_capture(u32 codec, u32 at_least)
{
    static i16 y[N];
    const u8 *p = wire;
    u32 k = 0u, h[7];
    assert(closed && parsed == wire_n);
    for (;; ++k, p += 28u + h[5]) {
        memcpy(h, p, sizeof h);
        assert(!memcmp(p, "EBM1\1", 5u) && !p[7] && h[2] == k && !h[3]);
        assert(h[6] == ~ebm_crc32c_update(ebm_crc32c_update(0xffffffffu, p, 24u), p + 28, h[5]));
        if (p[5]) break;
        assert(p[6] == codec && h[4] == N && ebm_decode(codec, 1u, p + 28, h[5], y, N, N) == N);
        assert(!memcmp(y, g_x[k % BLOCKS], sizeof y));
    }
    u64 total[3];
    memcpy(total, p + 28, sizeof total);
    assert(p + 53 == wire + wire_n && p[5] == 1u && p[52] == 1u && k >= at_least);
    assert(total[0] == (u64)k * N && total[1] == k && !total[2]);
    if (!save_as) return;
    FILE *f = fopen(save_as, "wb");
    assert(f && fwrite(wire, 1u, wire_n, f) == wire_n && !fclose(f));
}

static int (*program)(void) = app_main;

static void boot(const step_t *script, void (*check)(int))
{
    chip_defaults(SYSTEM_RESET);
    /* What the ROM loader leaves behind: the controller on, set up for an external transceiver. */
    sys.wrap |= B(2);
    rtc.usb_conf = B(17);
    step = script;
    at_reset = check;
    (void)program();
}

/* The requests of a Linux PC in their order, then others that it may send and some that nobody should. */
static const step_t k_enumerate[] = {
    DO(RESET),
    ASK(0x80u, 6u, 0x0100u, 0u, 64u, 18),       /* 1: device */
    DO(RESET),
    ASK(0x00u, 5u, 9u, 0u, 0u, 0),              /* address 9 */
    ASK(0x80u, 6u, 0x0100u, 0u, 18u, 18),       /* 4: device */
    ASK(0x80u, 6u, 0x0600u, 0u, 10u, STALLED),  /* no high speed */
    ASK(0x80u, 6u, 0x0200u, 0u, 9u, 9),         /* 6: start of the configuration */
    ASK(0x80u, 6u, 0x0200u, 0u, 32u, 32),       /* 7: all of it */
    ASK(0x80u, 6u, 0x0300u, 0u, 255u, 4),       /* 8: languages */
    ASK(0x80u, 6u, 0x0301u, 0x409u, 255u, 36),  /* 9: product */
    ASK(0x80u, 6u, 0x0302u, 0x409u, 255u, 36),  /* 10: serial number */
    ASK(0x80u, 8u, 0u, 0u, 1u, 1),              /* 11: not configured */
    ASK(0x00u, 9u, 1u, 0u, 0u, 0),
    ASK(0x80u, 8u, 0u, 0u, 1u, 1),              /* 13: configured */
    ASK(0x80u, 6u, 0x0100u, 0u, 8u, 8),         /* 14: less than there is */
    ASK(0x80u, 6u, 0x0100u, 0u, 0u, 0),         /* nothing */
    ASK(0x80u, 6u, 0x0303u, 0x409u, 255u, STALLED),
    ASK(0x80u, 0u, 0u, 0u, 2u, 2),              /* status of the device, */
    ASK(0x81u, 0u, 0u, 0u, 2u, 2),              /* the interface */
    ASK(0x82u, 0u, 0u, 0x81u, 2u, 2),           /* and an endpoint */
    ASK(0x81u, 10u, 0u, 0u, 1u, 1),
    STATISTICS,
    ASK(0xc0u, 1u, 1u, 0u, 64u, 44),            /* 22: live diagnostic register snapshot */
    ASK(0xc0u, 1u, 2u, 0u, 64u, STALLED),       /* unknown wValue */
    ASK(0xc0u, 2u, 0u, 0u, 64u, STALLED),       /* unknown vendor requests, */
    ASK(0x40u, 1u, 0u, 0u, 8u, STALLED),        /* one with data */
    ASK(0x00u, 9u, 2u, 0u, 0u, STALLED),        /* a configuration, */
    ASK(0x01u, 11u, 1u, 0u, 0u, STALLED),       /* a setting */
    UNHALT(0x81u),
    ASK(0x02u, 1u, 0u, 0x82u, 0u, STALLED),     /* and an endpoint that do not exist */
    SAY('?'),
    UNHALT(0x01u),
    SAY('?'),
    ASK(0x01u, 11u, 0u, 0u, 0u, 0),             /* the only setting */
    ASK(0x00u, 9u, 0u, 0u, 0u, 0),
    ASK(0x80u, 8u, 0u, 0u, 1u, 1),              /* 33: not configured again */
    ASK(0x02u, 1u, 0u, 0x81u, 0u, STALLED),
    ASK(0x00u, 9u, 1u, 0u, 0u, 0),
    SAY('Q'), DO(REST)
};

static void check_enumerate(int cause)
{
    static const char *const text[2] = { EBM_OTG_PRODUCT, "02:00:00:AB:CD:EF" };
    const u8 *d = answer[4], *c = answer[7];
    back_in_rom(cause);
    assert(done == 39u && now - opened < 1500u * MS);
    ebm_otg_diag_t diag;
    memcpy(&diag, answer[22], sizeof diag);
    assert(diag.grxfsiz == 64u && diag.gnptxfsiz == (16u << 16 | 64u) && diag.dieptxf1 == (112u << 16 | 80u));
    assert(diag.dtxfsts1 == 112u && diag.dsts == (3u << 1) && (diag.diepctl1 & 0x03ec87ffu) == (1u << 22 | 2u << 18 | B(ACTIVE) | 64u));
    assert(d[0] == 18u && d[1] == 1u && d[7] == 64u && d[8] == 0x09u && d[9] == 0x12u && d[10] == 1u && !d[11]);
    assert(!memcmp(d, answer[1], 18u) && !memcmp(d, answer[14], 8u) && !memcmp(c, answer[6], 9u));
    assert(c[1] == 2u && c[2] == 32u && !c[3] && c[4] == 1u && c[5] == 1u && c[9 + 4] == 2u && c[9 + 5] == 255u);
    /* The descriptors in the configuration have the lengths they claim and fill it exactly. */
    u32 at = 0u, endpoints = 0u;
    for (; at < 32u; at += c[at]) {
        assert(c[at] >= 7u && at + c[at] <= 32u);
        if (c[at + 1u] != 5u) continue;
        assert(c[at + 3u] == 2u && c[at + 4u] == 64u && !c[at + 5u]);
        endpoints |= c[at + 2u];
    }
    assert(at == 32u && endpoints == 0x81u);
    for (u32 s = 0u; s < 2u; ++s) {
        d = answer[9u + s];
        assert(d[0] == 2u + 2u * strlen(text[s]) && d[1] == 3u);
        for (u32 i = 0u; text[s][i]; ++i) assert(d[2u + 2u * i] == (u8)text[s][i] && !d[3u + 2u * i]);
    }
    assert(!answer[11][0] && answer[13][0] == 1u && !answer[35][0]);
}

static void enumerate(void) { boot(k_enumerate, check_enumerate); }

/* Sustained reading by the least patient host. The bus carries 1,216 bytes per ms. The controller may run dry before
 * the first frame and hardly ever after that. */
#define MEASURE(letter) \
    ENUMERATE, UNHALT(0x81u), SAY(letter), FOR(READ, 1000u), SAY('S'), FOR(READ_ALL, 100u), STATISTICS, \
    SAY('Q'), DO(REST)
static const step_t k_raw[] = { MEASURE('R') }, k_rice[] = { MEASURE('C') };

static void check_speed(int cause, u32 codec, const char *name)
{
    u32 stats[3], k = wire_n / 1000u;
    back_in_rom(cause);
    check_capture(codec, 500u);
    memcpy(stats, answer[8], sizeof stats);
    printf("%s: %u bytes in %u packets, board counts %u bytes, %u ms, asked in vain %u times\n", name, wire_n, packets,
           stats[0], stats[1], stats[2]);
    assert(stats[0] == wire_n && k >= 1190u && packets <= wire_n / 64u + 3u && stats[2] <= 3u);
}

static void check_raw(int cause)
{
    check_speed(cause, EBM_RAW, "raw");
    assert(!ebm_otg_stats.starved); /* what the host wanted before the first frame does not count */
}
static void check_rice(int cause) { check_speed(cause, EBM_DELTA_RICE, "compressed"); }
static void raw(void) { boot(k_raw, check_raw); }
static void rice(void) { boot(k_rice, check_rice); }

/* usb_packets.h on its own: records of every length up to 300 bytes plus exact 512-byte (8-packet) and 2048-byte
 * (32-packet) transfers. Each has to end the host's transfer, with an empty packet if it fills its last one. */
static const step_t k_records[] = { ENUMERATE, SAY('G'), FOR(READ, 1000u), DO(REST) };
static int records(void)
{
    static const u32 extra[] = { 512u, 2048u };
    u8 p[2048] = { 0u };
    u32 sent = 0u;
    assert(ebm_otg_open(2u) && !ebm_usb_write(p, 300u, 1)); /* not configured yet: refused and forgotten */
    while (!ebm_otg_command()) assert(ebm_otg_poll());
    ebm_otg_begin();
    assert(!ebm_otg_open(EBM_OTG_LONGEST + 1u) && ebm_otg_room() == 8192u);
    for (u32 n = 1u; n <= 300u; ++n) {
        for (u32 i = 0u; i < n; ++i) p[i] = (u8)(sent++ * 167u >> 4);
        assert(n < 3u || ebm_usb_write(p, n / 3u, 0));
        assert(ebm_usb_write(p + n / 3u, n - n / 3u, 1) && ebm_usb_drain());
    }
    for (u32 e = 0u; e < 2u; ++e) {
        u32 n = extra[e];
        for (u32 i = 0u; i < n; ++i) p[i] = (u8)(sent++ * 167u >> 4);
        assert(ebm_usb_write(p, n, 1) && ebm_otg_room() >= 8192u - n && ebm_otg_room() < 8192u);
        assert(ebm_usb_drain() && ebm_otg_room() == 8192u);
    }
    /* A piece that is written in place does not end a record: no empty packet follows. */
    u8 *piece = ebm_otg_claim(64u);
    assert(piece);
    for (u32 i = 0u; i < 64u; ++i) piece[i] = (u8)(sent++ * 167u >> 4);
    ebm_otg_commit(64u);
    for (const u32 t = ebm_otg_ms() + 3u; ebm_otg_ms() < t;) assert(ebm_otg_poll());
    ebm_otg_close();
}
static void check_records(int cause)
{
    u32 bytes = 512u + 2048u + 64u, expected = (512u / 64u + 1u) + (2048u / 64u + 1u) + 1u;
    back_in_rom(cause);
    for (u32 n = 1u; n <= 300u; ++n) bytes += n, expected += n / 64u + 1u; /* full packets, then a short one */
    assert(wire_n == bytes && packets == expected);
    for (u32 i = 0u; i < wire_n; ++i) assert(wire[i] == (u8)(i * 167u >> 4));
}
static void any_length(void) { program = records; boot(k_records, check_records); }

/* Exactly 128 pieces of 64 bytes fit into the queue. Then come larger ones, with 150 us of work for each. Nobody polls
 * meanwhile. So when a transfer ends, enough has to be left in the queue for a longer one. */
static int pieces(void)
{
    static const u8 p[512];
    u32 n = 0u;
    assert(ebm_otg_open(2u));
    while (!ebm_otg_command()) assert(ebm_otg_poll());
    ebm_otg_begin();
    for (; n < 200u && ebm_otg_claim(64u); ++n) ebm_otg_commit(64u);
    assert(n == 128u && !ebm_otg_room());
    for (u32 i = 0u; i < 500u; ++i) {
        spend(150000u);
        assert(ebm_usb_write(p, sizeof p, 0));
    }
    ebm_otg_close();
}
static void check_pieces(int cause)
{
    back_in_rom(cause);
    assert(wire_n > 490u * 512u && !ebm_otg_stats.starved);
}
static void busy_program(void) { program = pieces; boot(k_records, check_pieces); }

/* bench/firmware/otg_stall_main.c: the source keeps its time while the PC pauses. Before the host begins, the bus is quiet. */
#define LIVE(...) \
    DO(SUSPEND), ENUMERATE, UNHALT(0x81u), SAY('L'), FOR(READ, 300u), __VA_ARGS__, SAY('S'), FOR(READ_ALL, 600u), FOR(READ_LINE, 50u), \
    SAY('Q'), DO(REST)
static const step_t k_live[] = {
    LIVE(FOR(AWAY, 100u), FOR(READ, 700u), FOR(AWAY, 150u), FOR(READ, 900u), FOR(AWAY, 200u), FOR(READ, 1100u))
};
static const step_t k_overrun[] = { LIVE(FOR(AWAY, 450u), FOR(READ, 300u)) };
static const step_t k_flat_out[] = {
    ENUMERATE, SAY('F'), FOR(READ, 1000u), SAY('S'), FOR(READ_ALL, 600u), FOR(READ_LINE, 50u), SAY('Q'), DO(REST)
};
static const step_t k_three[] = {
    ENUMERATE, SAY('L'), FOR(READ, 50u), SAY('S'), FOR(AWAY, 50u), UNHALT(0x81u), DO(FORGET),
    SAY('L'), FOR(READ, 50u), SAY('S'), FOR(READ_ALL, 100u), FOR(READ_LINE, 50u), DO(FORGET),
    SAY('L'), FOR(READ, 500u), SAY('S'), FOR(READ_ALL, 100u), FOR(READ_LINE, 50u), SAY('Q'), DO(REST)
};

/* Every frame that has arrived is exactly the one with its number. Returns how many are missing. */
static u32 check_source(void)
{
    static u32 f[WORDS];
    const u8 *p = wire;
    u32 frames = 0u, next_number = 0u, lost = 0u, gaps = 0u, h[7];
    u64 total[3];
    for (;; p += FRAME) {
        memcpy(h, p, sizeof h);
        assert(h[0] == 0x314d4245u && !h[3]);
        if (h[1] >> 8 & 1u) break;
        memcpy(f, p, sizeof f);
        assert(h[1] == 1u && h[4] == SAMPLES && h[5] == 2u * SAMPLES && h[2] >= next_number);
        assert(h[6] == ~ebm_crc32c_update(ebm_crc32c_update(0xffffffffu, p, 24u), p + 28, h[5]));
        for (u32 i = HEAD; i < WORDS; ++i) assert(f[i] == (h[2] * (WORDS - HEAD) + i - HEAD + 1u) * 0x9e3779b1u);
        gaps += h[2] != next_number;
        lost += h[2] - next_number;
        next_number = h[2] + 1u;
        ++frames;
    }
    memcpy(total, p + 28, sizeof total);
    lost += h[2] - next_number; /* the last ones */
    assert(h[6] == ~ebm_crc32c_update(ebm_crc32c_update(0xffffffffu, p, 24u), p + 28, h[5]) && p[52] == !lost);
    assert(total[1] == frames && total[2] == lost && total[0] == (u64)(frames + lost) * SAMPLES && gaps == !!lost);
    assert(frames == source.frames && lost == source.dropped && !memcmp(p + 53, "REPORT live=", 12u));
    printf("%u frames, %u lost. At most %u of %u bytes queued, %u pauses\n", frames, lost, source.high, QUEUE, source.pauses);
    if (!save_as) return lost;
    FILE *out_file = fopen(save_as, "wb");
    assert(out_file && fwrite(wire, 1u, wire_n, out_file) == wire_n && !fclose(out_file));
    return lost;
}

static void check_live(int cause)
{
    back_in_rom(cause);
    assert(!check_source() && source.pauses == 3u && ebm_otg_stats.starved < 20u && !empty);
    assert(source.high > 200u * 1003u && source.high < 200u * 1003u + 4u * FRAME);
    for (u32 i = 0u; i < 3u; ++i) { /* it has grown by the length of each pause, and every time all of it went out again */
        const pause_t *q = &source.pause[i];
        const u32 bytes = (100u + 50u * i) * 1003u;
        assert(q->high > bytes && q->high < bytes + 4u * FRAME && q->begin < q->top && q->top < q->end);
    }
}
static void check_overrun(int cause)
{
    back_in_rom(cause);
    assert(source.high == QUEUE && check_source() >= (450u * 1003u - QUEUE) / FRAME);
}
/* One second and a full queue. A controller that is late after each transfer loses half a millisecond every time. */
static void check_flat_out(int cause)
{
    const u32 transfers = wire_n / FRAME;
    back_in_rom(cause);
    assert(!check_source());
    if (dma_ns < 3400u) assert(wire_n > 1190000u + QUEUE - 2u * FRAME && ebm_otg_stats.starved <= 1u);
    else assert(wire_n < 1120000u + QUEUE && ebm_otg_stats.starved + 3u >= transfers && ebm_otg_stats.starved <= transfers);
}
/* Three recordings. The host clears the endpoint before it has the end of the first one, and takes all of the second. Neither
 * leaves anything behind for the next one, and the third gets once around the queue. */
static void check_three(int cause)
{
    back_in_rom(cause);
    assert(!check_source() && source.frames > QUEUE / FRAME && !empty);
}
static void live(void) { program = stall_main; boot(k_live, check_live); }
static void overrun(void) { program = stall_main; prefetch = 1u; boot(k_overrun, check_overrun); }
static void flat_out(void) { program = stall_main; prefetch = 1u; boot(k_flat_out, check_flat_out); }
static void late_dma(void) { program = stall_main; dma_ns = 5000u; boot(k_flat_out, check_flat_out); }
static void three(void) { program = stall_main; boot(k_three, check_three); }

/* The program on the PC stops for 5 seconds, then goes on: nothing may be lost. */
static const step_t k_pause[] = {
    ENUMERATE, SAY('R'), FOR(READ, 50u), SAY(0u), FOR(AWAY, 5000u), FOR(READ, 50u), SAY('S'), FOR(READ_ALL, 100u),
    SAY('Q'), DO(REST)
};
static void check_pause(int cause) { back_in_rom(cause); check_capture(EBM_RAW, 40u); }
static void host_pause(void) { boot(k_pause, check_pause); }

/* It is killed in the middle of a capture and started again. It clears the endpoint first, or resets the device. In between,
 * the PC may let the bus sleep. What was queued for the first capture is no reason to leave then. */
#define AGAIN(...) \
    ENUMERATE, SAY('R'), FOR(READ, 50u), FOR(AWAY, 20u), __VA_ARGS__, DO(FORGET), SAY('C'), FOR(READ, 50u), SAY('S'), \
    FOR(READ_ALL, 100u), STATISTICS, SAY('Q'), DO(REST)
static const step_t k_cleared[] = { AGAIN(UNHALT(0x81u), DO(SUSPEND)) }, k_reset[] = { AGAIN(ENUMERATE) };
static void check_again(int cause)
{
    u32 bytes;
    back_in_rom(cause);
    check_capture(EBM_DELTA_RICE, 20u);
    assert(!empty);
    memcpy(&bytes, answer[(done - 2u) % 64u], sizeof bytes);
    assert(bytes == wire_n);
}
static void started_again(void) { boot(k_cleared, check_again); }
static void reset_again(void) { boot(k_reset, check_again); }

/* Nonsense on endpoint 0 for a while, then a capture that has to work. */
static const step_t k_random[] = {
    ENUMERATE, FOR(RANDOM, 8000u), ENUMERATE, DO(FORGET), SAY('C'), FOR(READ, 50u), SAY('S'), FOR(READ_ALL, 100u),
    STATISTICS, SAY('Q'), DO(REST)
};
static void random_requests(void) { boot(k_random, check_again); }

/* Nobody there, nobody interested, nobody reading any more: the time limit ends all of them. */
static const step_t k_idle[] = { ENUMERATE, DO(REST) };
static const step_t k_killed[] = { ENUMERATE, SAY('R'), FOR(READ, 50u), DO(REST) };
static void check_limit(int cause) { back_in_rom(cause); assert(now - opened > 15000u * MS); }
static void slowly(const step_t *script) { access_ns = 4000u; boot(script, check_limit); }
static void no_host(void) { slowly(NULL); }
static void idle_host(void) { slowly(k_idle); }
static void killed_host(void) { slowly(k_killed); }

/* A capture that nobody ends is closed in time by the app. */
static const step_t k_endless[] = { ENUMERATE, SAY('C'), FOR(READ_ALL, 16000u), DO(REST) };
static void check_endless(int cause)
{
    check_limit(cause);
    check_capture(EBM_DELTA_RICE, 100u);
}
static void endless(void)
{
    frame_ns = 100u * MS;
    access_ns = 1000u;
    boot(k_endless, check_endless);
}

/* The cable is pulled out of a board that has its own supply. */
static const step_t k_pull[] = { ENUMERATE, SAY('R'), FOR(READ, 50u), DO(PULL) };
static void check_pull(int cause) { back_in_rom(cause); assert(pulled && now - pulled < 150u * MS); }
static void unplugged(void) { boot(k_pull, check_pull); }

/* The program hangs. The watchdog resets the RTC domain too, so the transceiver switch is back at its default. */
static const step_t k_hang[] = { ENUMERATE, SAY('H'), DO(REST) };
static void check_hang(int cause)
{
    bus = NOTHING, bus_since = 0u; /* how the lines behave during this reset is not documented */
    bus_check();
    assert(cause == SYSTEM_RESET && bus == SERIAL_JTAG && !rtc.option1 && !(rtc.wdt_conf & B(31)));
    assert(now - opened > 15000u * MS && now - opened < 21000u * MS);
}
static void hang(void) { access_ns = 4000u; efuse_wdt = 0u; boot(k_hang, check_hang); }

/* The same for one that goes on polling but ignores the time limit, with another watchdog setting in the eFuses. */
static int polls_forever(void)
{
    assert(ebm_otg_open(15u));
    for (;;) (void)ebm_otg_poll();
}
static void overtime(void)
{
    access_ns = 4000u;
    efuse_wdt = 3u;
    program = polls_forever;
    boot(k_idle, check_hang);
}

/* A controller that does not answer or does not finish its reset: the port stays with Serial/JTAG. */
static void no_controller(void) { core_id = 0u; boot(NULL, NULL); }
static void dead_controller(void) { core_stuck = 1u; boot(NULL, NULL); }

static void run(const char *name, void (*scenario)(void))
{
    int status;
    fflush(NULL);
    pid_t child = fork();
    if (!child) {
        scenario();
        abort(); /* only a chip reset ends the app */
    }
    assert(waitpid(child, &status, 0) == child);
    if (status) {
        printf("%s: FAILED\n", name);
        exit(1);
    }
}
#define RUN(scenario) run(#scenario, scenario)

int main(int argc, char **argv)
{
    if (argc == 2) {
        save_as = argv[1];
        RUN(live);
        return 0;
    }
    save_as = argc == 3 ? argv[1] : NULL;
    RUN(raw);
    save_as = argc == 3 ? argv[2] : NULL;
    RUN(rice);
    if (save_as) return 0;
    RUN(enumerate);
    RUN(any_length);
    RUN(busy_program);
    RUN(live);
    RUN(overrun);
    RUN(flat_out);
    RUN(late_dma);
    RUN(three);
    RUN(host_pause);
    RUN(started_again);
    RUN(reset_again);
    RUN(random_requests);
    RUN(no_host);
    RUN(idle_host);
    RUN(killed_host);
    RUN(endless);
    RUN(unplugged);
    RUN(hang);
    RUN(overtime);
    RUN(no_controller);
    RUN(dead_controller);
    puts("dwc2_otg_s3: ALL CHECKS PASSED");
    return 0;
}
