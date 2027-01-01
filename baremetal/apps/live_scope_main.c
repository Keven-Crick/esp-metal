/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Live oscilloscope for the ESP32-S3: GPIO1 (ADC1 channel 0) at 83,333 samples per second, sent to the PC over USB
 * while it measures. Keep the input between 0 and 3.3 V. The ADC sets the rate: how much USB can carry is measured by
 * APP=capture_stream, with samples from memory.
 *
 * DMA collects blocks of 512 samples. CPU0 moves each block into a ring, CPU1 compresses and sends it. CPU0 never
 * waits for the PC. Once the ring is full, after 0.39 seconds, new blocks are lost. They still count, so the EBM1
 * frame numbers show where they are missing and the close record how many.
 *
 * The PC sends single letters and the board ignores everything else:
 *   G    start, compressed
 *   R    start, uncompressed, for readers without the codec such as web/ebm1_console.js
 *   S    stop
 *   I40  between captures: 40 * 0.4 us from sample to sample, so 62,500 per second. Two digits, 30 to begin with.
 *        Less is refused: 30 is the limit in ESP-IDF, and at 26 and 25 a real board sent each value twice.
 *   T    test signal on or off, at any time: the weak pulls inside the chip move the pin up or down, 12 times in
 *        5 blocks
 *   L    make CPU0 late by 6 blocks, to see the DMA overflow: this has to end the capture as incomplete
 *   ?    describe the board, the settings and the last capture, up to the line READY
 * The answer to G or R is one EBM1 stream and nothing else. It ends with a close record after S, after BLOCK_LIMIT
 * blocks or on an error, and without one if the PC has not read for 10 seconds. The PC may send the next letter as soon
 * as it has the close record.
 * tests/live_report.py runs all of this and checks what arrives. */
#include "adc_rate.h"
#include "capture_stream.h"
#include "cpu1_rt.h"
#include "ebm_spsc.h"
#include "ebm_telemetry.h"

#if defined(EBM_HOST)
/* The test plays the chip. */
u32 ebm_host_read(u32 address);
void ebm_host_write(u32 address, u32 value);
u32 cycles(void);
void delay_us(u32 us);
u32 adc_start_value(void);
void send_log(void);
void text(const char *s);
void line(const char *key, u32 value);
void newline(void);
#define READ(a) ebm_host_read(a)
#define WRITE(a, v) ebm_host_write(a, v)
#else
#define READ(a) EBM_REG(a)
#define WRITE(a, v) (EBM_REG(a) = (v))
#endif

#ifndef BLOCK_LIMIT
#define BLOCK_LIMIT 1000000u /* 100 minutes at 83,333 samples per second */
#endif
#define ALIGN16  __attribute__((aligned(16)))
#define N        512u /* samples per block */
#define SLOTS    64u  /* blocks in the ring, a power of two */
#define BUFFERS  4u   /* DMA buffers of one block: CPU0 may be 3 blocks late */
static u32 interval = EBM_ADC_MIN_TICKS; /* timer ticks from sample to sample, up to 99 */
#define BLOCK    (N * interval * (CPU_MHZ * 1000u / (EBM_ADC_TIMER_HZ / 1000u))) /* CPU cycles in which the ADC fills one */
#define SWING    (BLOCK / 12u * 5u) /* 213 1/3 samples: losing 1 to 4 blocks clearly moves all later swings */
#define SILENCE  (50000u * CPU_MHZ) /* a block takes 20 ms at most */

/* ESP32-S3 technical reference manual, version 1.8. */
enum {
    GPIO_ENABLE_W1TC = 0x60004028, RTC_ANA_CONF = 0x60008034, RTCIO_PAD1 = 0x60008488, SENS_MEAS1_CTRL2 = 0x6000880c,
    SENS_MEAS1_MUX = 0x60008810, SENS_POWER = 0x6000883c, SENS_CLOCK = 0x60008904, IO_MUX_GPIO1 = 0x60009008,
    ANA_CONFIG = 0x6000e044, ANA_CONFIG2 = 0x6000e048, USB_FIFO = 0x60038000, USB_CONF = 0x60038004,
    DMA_CONF0 = 0x6003f000, DMA_CONF1 = 0x6003f004, DMA_INT_RAW = 0x6003f008, DMA_INT_CLR = 0x6003f014,
    DMA_LINK = 0x6003f020, DMA_PERI_SEL = 0x6003f048, DMA_MISC = 0x6003f3c8, ADC_CTRL = 0x60040000,
    ADC_CTRL2 = 0x60040004, ADC_FSM_WAIT = 0x6004000c, ADC_PATTERN = 0x60040018, ADC_DMA_CONF = 0x6004006c,
    ADC_CLOCK = 0x60040070, SYS_CLOCK0 = 0x600c0018, SYS_CLOCK1 = 0x600c001c, SYS_RESET0 = 0x600c0020,
    SYS_RESET1 = 0x600c0024
};
#define PULL_UP    EBM_BIT(27)
#define PULL_DOWN  EBM_BIT(28)
#define DMA_ERRORS 0x3dcu
#define DMA_OWNED  EBM_BIT(31)
#define DMA_DONE   (EBM_BIT(30) | 4u * N << 12 | 4u * N) /* descriptor of a buffer that is exactly full */

/* One 32-bit word per sample: the value in bits 0 to 11, channel and ADC number in bits 13 to 17, both 0 here. */
#define TAG   0x3e000u
#define STALE 0xffffffffu /* has the wrong tag, so a word that the DMA skipped is noticed */

static u32 raw[BUFFERS][N] ALIGN16;
static struct { volatile u32 status; u32 buffer, next; } desc[BUFFERS] ALIGN16;

/* Only slot numbers go through the queues, so a slot always belongs to one CPU. */
static i16 slot[SLOTS + 1u][N] ALIGN16; /* the last one takes the blocks that are lost */
static u32 slot_block[SLOTS];           /* number of the block in it */
static u8 filled_store[SLOTS], unused_store[SLOTS];
static ebm_spsc_u8_t filled, unused;    /* CPU0 to CPU1, and back */

/* Why a capture ended. After the first two it is complete unless blocks were lost. */
enum { RUNNING, STOPPED, LIMIT_REACHED, PC_GONE, ADC_FAILED, NO_CPU1 };
static volatile u32 blocks, ended;      /* written by CPU0: measured so far, and why there will be no more */
enum { SENDING, CLOSING, DONE };
static volatile u32 sender;             /* written by CPU1: the close record comes next, it has nothing left to do */
static ebm_capture_t cap;               /* belongs to CPU1 until then */
static u32 codec, complete, dma_flags, fewest_unused, test_signal, start_value;

static void set(u32 address, u32 bits)
{
    WRITE(address, READ(address) | bits);
}

static void clear(u32 address, u32 bits)
{
    WRITE(address, READ(address) & ~bits);
}

/* The next byte from the PC, or 0. */
static u32 key(void)
{
    return (READ(USB_CONF) & 4u) ? READ(USB_FIFO) & 255u : 0u;
}

static void pull(u32 direction)
{
    WRITE(RTCIO_PAD1, EBM_BIT(19) | direction); /* analog input */
}

static void adc_start(void)
{
    set(SYS_CLOCK0, EBM_BIT(28)); /* ADC controller */
    set(SYS_CLOCK1, EBM_BIT(6));  /* DMA */
    set(SYS_RESET0, EBM_BIT(28)); clear(SYS_RESET0, EBM_BIT(28));
    set(SYS_RESET1, EBM_BIT(6));  clear(SYS_RESET1, EBM_BIT(6));
    set(DMA_MISC, EBM_BIT(4));
    set(RTC_ANA_CONF, EBM_BIT(22));
    clear(ANA_CONFIG, EBM_BIT(18));
    set(ANA_CONFIG2, EBM_BIT(16));
    set(SENS_CLOCK, EBM_BIT(30));
    set(SENS_POWER, 3u << 29);
    set(SENS_MEAS1_MUX, EBM_BIT(31)); /* the ADC controller drives ADC1, not the RTC */
    set(SENS_MEAS1_CTRL2, EBM_BIT(31) | EBM_BIT(18));
    clear(ADC_CTRL2, EBM_BIT(24));
    clear(ADC_DMA_CONF, EBM_BIT(31));
    WRITE(ADC_CLOCK, 2u << 21 | EBM_BIT(20) | 1u << 8 | 15u); /* 80 MHz / 16, and half of that is EBM_ADC_TIMER_HZ */
    WRITE(ADC_FSM_WAIT, 100u << 16 | 8u << 8 | 5u);
    WRITE(GPIO_ENABLE_W1TC, EBM_BIT(1)); /* never drive the pin */
    WRITE(IO_MUX_GPIO1, EBM_BIT(12));
    pull(0u);
    delay_us(1500u);

    for (u32 b = 0u; b < BUFFERS; ++b) {
        for (u32 i = 0u; i < N; ++i) raw[b][i] = STALE;
        desc[b].buffer = (u32)(uptr)raw[b];
        desc[b].next = (u32)(uptr)&desc[(b + 1u) % BUFFERS];
        desc[b].status = DMA_OWNED | 4u * N;
    }
    WRITE(DMA_CONF0, 13u); WRITE(DMA_CONF0, 12u); /* reset, then bursts */
    WRITE(DMA_CONF1, EBM_BIT(12)); /* stop with an error rather than overwrite a buffer that CPU0 has not emptied */
    WRITE(DMA_PERI_SEL, 8u);
    WRITE(DMA_INT_CLR, 0x1fffu);
    WRITE(ADC_CTRL, 1u << 30 | 3u << 27 | 1u << 7 | EBM_BIT(6));
    WRITE(ADC_PATTERN, 3u << 18); /* channel 0, 12 dB attenuation */
    set(ADC_CTRL, EBM_BIT(23)); clear(ADC_CTRL, EBM_BIT(23));
    WRITE(ADC_CTRL2, interval << 12 | EBM_BIT(11));
    WRITE(ADC_DMA_CONF, EBM_BIT(30) | N); WRITE(ADC_DMA_CONF, N);
    ebm_memw();
    WRITE(DMA_LINK, ((u32)(uptr)desc & 0xfffffu) | EBM_BIT(22));
    WRITE(ADC_DMA_CONF, EBM_BIT(31) | N);
    set(ADC_CTRL2, EBM_BIT(24));
}

static void adc_stop(void)
{
    clear(ADC_CTRL2, EBM_BIT(24));
    delay_us(30u);
    clear(ADC_DMA_CONF, EBM_BIT(31));
    set(ADC_DMA_CONF, EBM_BIT(30));
    delay_us(10u);
    clear(ADC_DMA_CONF, EBM_BIT(30));
    set(DMA_LINK, EBM_BIT(21));
    clear(ADC_CTRL, 3u << 27);
    clear(SENS_POWER, 3u << 29);
}

/* CPU0: move a full DMA buffer into the ring and give it back to the DMA. Returns 0 if anything in it is not a
 * fresh sample of our channel. */
static int take(u32 b)
{
    u8 k = SLOTS;
    int room = ebm_spsc_u8_pop(&unused, &k); /* counts the failures: unused.underruns */
    u32 left = SLOTS - ebm_spsc_u8_free(&unused), wrong = (desc[b].status & 0xd0ffffffu) ^ DMA_DONE;
    if (left < fewest_unused) fewest_unused = left;
    ebm_memw();
    for (u32 i = 0u; i < N; ++i) {
        u32 w = raw[b][i];
        raw[b][i] = STALE;
        wrong |= w & TAG;
        slot[k][i] = (i16)(w & 0xfffu);
    }
    if (wrong) return 0;
    if (room) {
        slot_block[k] = blocks;
        (void)ebm_spsc_u8_push(&filled, k);
    }
    blocks = blocks + 1u;
    ebm_memw();
    desc[b].status = DMA_OWNED | 4u * N;
    return 1;
}

/* Blocks before number n that have not been sent are lost. */
static void account(u32 n)
{
    u32 lost = n - cap.frames - cap.dropped;
    cap.dropped += lost;
    cap.samples += (u64)lost * N;
}

/* CPU1, once per capture. */
static void send_blocks(void)
{
    u32 end = RUNNING;
    u8 k;
    ebm_capture_start(&cap);
    while (!end) {
        delay_us(5u); /* leaves the memory to the DMA */
        end = ended; /* before the queue: blocks measured before the end are still sent */
        ebm_memw();
        while (ebm_spsc_u8_pop(&filled, &k)) {
            account(slot_block[k]);
            if (!ebm_capture_send(&cap, codec, 1u, slot[k], N)) {
                end = PC_GONE;
                break;
            }
            (void)ebm_spsc_u8_push(&unused, k);
        }
    }
    account(blocks);
    sender = CLOSING;
    ebm_memw();
    complete = (u32)ebm_capture_finish(&cap, end <= LIMIT_REACHED);
    ebm_memw();
    sender = DONE;
}

/* CPU0. Returns the letter that the PC may already have sent after the close record, or 0. */
static u32 capture_live(u32 how)
{
    u32 mux = READ(IO_MUX_GPIO1), pad = READ(RTCIO_PAD1), end = RUNNING, b = 0u, level = PULL_DOWN;
    (void)ebm_spsc_u8_init(&filled, filled_store, SLOTS);
    (void)ebm_spsc_u8_init(&unused, unused_store, SLOTS);
    for (u32 k = 0u; k < SLOTS; ++k) (void)ebm_spsc_u8_push(&unused, (u8)k);
    codec = how;
    fewest_unused = SLOTS;
    dma_flags = blocks = ended = sender = 0u;
    ebm_memw();
    if (ebm_cpu1_start(send_blocks)) adc_start();
    else end = NO_CPU1;

    u32 heard = cycles(), swing = heard;
    while (!end) {
        u32 now = cycles();
        switch (key()) {
        case 'S':
            end = STOPPED;
            break;
        case 'T':
            test_signal ^= 1u;
            swing = now;
            pull(0u);
            break;
        case 'L':
            delay_us(6u * BLOCK / CPU_MHZ);
            break;
        default:
            break;
        }
        if (test_signal && (i32)(now - swing) >= 0) {
            pull(level ^= PULL_UP | PULL_DOWN);
            swing += SWING;
        }
        u32 full = !(desc[b].status & DMA_OWNED);
        dma_flags |= READ(DMA_INT_RAW); /* after the status, so that lost samples in this buffer have shown up */
        if (dma_flags & DMA_ERRORS || now - heard > SILENCE) {
            end = ADC_FAILED;
        } else if (full) {
            heard = now;
            if (!take(b)) end = ADC_FAILED;
            b = (b + 1u) % BUFFERS;
        }
        if (!end && blocks == BLOCK_LIMIT) end = LIMIT_REACHED;
        if (!end && sender != SENDING) end = PC_GONE;
        delay_us(5u); /* leaves the bus to CPU1 */
    }
    if (end != NO_CPU1) {
        adc_stop();
        WRITE(RTCIO_PAD1, pad);
        WRITE(IO_MUX_GPIO1, mux);
    }
    ebm_memw();
    ended = end;
    if (end == NO_CPU1) send_blocks(); /* nothing but a close record that says so */
    u32 next;
    do {
        delay_us(5u);
        next = key(); /* before a look at sender: if CPU1 is still sending, this is no answer to the close record */
    } while (sender == SENDING);
    while (sender != DONE) delay_us(5u);
    ebm_cpu1_stop();
    account(blocks); /* CPU1 may have given up on the PC before the last ones */
    return next;
}

static void describe(void)
{
    send_log(); /* boot messages, the first time */
    ebm_emit_who1(HF ? "ebm-s3-live-scope-flash" : "ebm-s3-live-scope-ram", 8388608u, 0);
    line("adc_start", start_value); /* 0: the factory stored none, and the readings start too high */
    line("timer_hz", EBM_ADC_TIMER_HZ); /* samples per second: timer_hz / timer_div */
    line("timer_div", interval);
    line("samples_per_block", N);
    line("ring_blocks", SLOTS);
    line("test_signal", test_signal);
    line("ended", ended); /* 1 S, 2 limit, 3 PC stopped reading, 4 ADC or DMA error, 5 CPU1 did not start */
    line("complete", complete);
    line("blocks", blocks);
    line("frames", cap.frames);
    line("dropped", cap.dropped);
    line("ring_full", unused.underruns); /* the same number, counted by CPU0 */
    line("fewest_unused", fewest_unused);
    line("dma_flags", dma_flags);
    text("READY");
    newline();
}

/* Two digits, 30 to 99. Anything else changes nothing. */
static void set_interval(void)
{
    u32 value = 0u;
    for (u32 n = 0u; n < 2u; ++n) {
        u32 k;
        while (!(k = key())) {}
        if (k - '0' > 9u) return;
        value = 10u * value + k - '0';
    }
    if (value >= EBM_ADC_MIN_TICKS) interval = value;
}

/* Never stops reading: with bytes left unread, the PC may not get through to the board any more. */
int main(void)
{
    u32 next = 0u;
    start_value = adc_start_value();
    for (;;) {
        u32 letter = next ? next : key();
        next = 0u;
        switch (letter) {
        case 'G':
            next = capture_live(EBM_DELTA_RICE);
            break;
        case 'R':
            next = capture_live(EBM_RAW);
            break;
        case 'I':
            set_interval();
            break;
        case 'T':
            test_signal ^= 1u;
            break;
        case '?':
            describe();
            break;
        default:
            break;
        }
    }
}
