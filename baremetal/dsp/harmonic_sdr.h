/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Receiving through the harmonics of a mixer, and telling them apart.
 *
 * A mixer does not only receive at the frequency of the PLL that drives it. Switching adds multiples of that frequency, and
 * dividers in the drive add fractions. The model here is k/6 of the PLL frequency with k = 1, 2, 3, 5, 6, 11 and 18. So a PLL
 * around 2.4 GHz also opens up bands near 400 MHz, 800 MHz, 1.2 GHz, 2 GHz, 4.4 GHz and 7.2 GHz. But all of them end up in the
 * same baseband: a radio frequency f that comes in through k/6 appears there at f - k/6 * PLL.
 *
 * Some harmonics arrive mirrored instead, at k/6 * PLL - f. A negative k stands for that, here and in all functions. It is so
 * for 3 times the PLL frequency if I and Q are mixed with square waves a quarter of a period apart. The third harmonics of
 * these are three quarters apart, and that is a quarter the other way round. For the fractions it has to be measured. Swapping
 * I and Q turns a mirrored signal back.
 *
 * Two tunings tell them apart. When the PLL moves up by d, whatever came in through k/6 moves down by k/6 * d. Shift the second
 * spectrum back by what the wanted k predicts, and only signals that came in through it line up. Images from another k don't.
 * Neither do spurs of the chip itself, which stay where they are (k = 0), nor the mirror image that an uneven I/Q pair makes,
 * which moves the other way (-k).
 *
 * Which harmonics a chip really has, how strong they are and where its PLL locks has to be measured on the board. All
 * frequencies are in Hz. This is arithmetic only: nothing here touches a radio. */
#ifndef EBM_HARMONIC_SDR_H
#define EBM_HARMONIC_SDR_H

#include "ebm_types.h"

#define EBM_HARMONICS 7u
extern const u8 ebm_harmonic_k[EBM_HARMONICS]; /* 1, 2, 3, 5, 6, 11, 18 */

typedef struct {
    u64 pll_min, pll_max;      /* the PLL locks from here to here */
    u32 pll_step;              /* and takes multiples of this, below 100 MHz */
    u32 if_min, if_max;        /* distance from 0 at which the baseband is usable, on both sides. if_max below 300 MHz */
    u8 loss_db[EBM_HARMONICS]; /* how much weaker each k receives. The planner takes the strongest that reaches a frequency */
    u8 mirrored;               /* bit n is set if entry n of ebm_harmonic_k arrives mirrored */
} ebm_tuner_t;

/* What the data sheets promise: channels from 2402 to 2484 MHz, and on the ESP32-C5 also from 5180 to 5885 MHz. if_max is for
 * the middle 0.8 of 16 MS/s. The losses are 0 for the PLL frequency itself and 10 dB for 3 times that, which arrives mirrored,
 * as with ideal switches. For all others, 40 dB and not mirrored are mere placeholders. Copy one and put in what you measured. */
enum { EBM_TUNER_C6, EBM_TUNER_S3, EBM_TUNER_C5_2G4, EBM_TUNER_C5_5G };
extern const ebm_tuner_t ebm_tuners[4];

typedef struct {
    i32 k;      /* the wanted frequency comes in through k/6, mirrored if k is negative */
    u64 pll[2]; /* the two tunings, the lower one first */
    i32 at[2];  /* where the wanted frequency then is in the baseband */
    u32 apart;  /* everything else moves at least this much differently, so images narrower than this can't line up */
} ebm_harmonic_plan_t;

/* Find the two tunings that receive rf, with span / 2 usable on either side of it, and that separate it best from everything
 * else. That is the pair with the largest step in between: on both sides of rf if the PLL gets there. Returns 0 if rf is out
 * of reach. */
int ebm_harmonic_plan(const ebm_tuner_t *t, u64 rf, u32 span, ebm_harmonic_plan_t *p);

/* By how many bins a signal that comes in through k/6 moves from the first spectrum to the second. n bins cover rate. */
i32 ebm_harmonic_shift(const ebm_harmonic_plan_t *p, i32 k, u32 n, u32 rate);

/* The functions below take the power per bin of both spectra in the order of an FFT: from 0 up, then the negative
 * frequencies. n is even. Average several spectra first if the signal is noise-like. A filter in front of the converter has
 * to stop what lies outside the sampled band.
 *
 * Keep only what came in through the wanted k: out[b] is the lower one of both powers at the radio frequency of bin b in the
 * first spectrum. Frequencies that the second tuning doesn't cover get 0. The two may be one bin off. out can be first.
 * Among many images, two that have nothing to do with each other can line up by chance. Another pair of tunings shows that. */
void ebm_harmonic_keep(const u32 *first, const u32 *second, u32 *out, u32 n, i32 shift);

/* How did the line at this bin of the first spectrum get in? Returns the k whose move leads to an equally strong line in the
 * second one: 0 for a spur of the chip, negative if it is mirrored, by the mixer or by an uneven I/Q pair. A signal that you
 * know shows this way how its harmonic arrives. EBM_HARMONIC_NONE if none is within 6 dB. */
#define EBM_HARMONIC_NONE 99
i32 ebm_harmonic_of(const ebm_harmonic_plan_t *p, const u32 *first, const u32 *second, u32 n, u32 rate, u32 bin);

#endif
