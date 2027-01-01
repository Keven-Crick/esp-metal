/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Runs the whole program apps/live_scope_main.c on a model of the chip. CPU0, CPU1 and the DMA are threads that run at
 * the same time. The model knows which sample belongs where and works out by itself which blocks have to be lost, so
 * a block that is missing, repeated, mixed up or counted wrongly is found. Given file names, it writes a complete
 * capture, one with lost blocks and an uncompressed one for the decoders on the PC.
 * `make check-live-races` runs it under ThreadSanitizer. */
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define main live_scope
#include "../apps/live_scope_main.c"
#undef main

/* The model must not order the threads for the program, or a missing barrier would go unnoticed. */
#define GET(x)    __atomic_load_n(&(x), __ATOMIC_RELAXED)
#define PUT(x, v) __atomic_store_n(&(x), (v), __ATOMIC_RELAXED)

#define NEVER 0xffffffffu
#define IDLE  0xffffffffu
#define AFTER 0xfffffffeu

/* Waiting threads sleep, because a busy machine takes long to get back to one that only yields. */
static void rest(void)
{
    nanosleep(&(struct timespec){ 0, 20000 }, NULL);
}

static u32 noise(u32 n)
{
    n *= 2654435761u;
    n = (n ^ n >> 15) * 0x2c1b3c6du;
    return n ^ n >> 13;
}

#if defined(__SANITIZE_THREAD__)
/* ThreadSanitizer does not know barriers: whatever was done before one is visible after a later one. Volatile words
 * are left out, because the chip reads and writes them in one piece. Now and then a step takes long, so that the other
 * threads get to see what is behind it unfinished. */
void __tsan_acquire(void *);
void __tsan_release(void *);
void __tsan_atomic_thread_fence(int order);
void __tsan_volatile_read4(void *);
void __tsan_volatile_write4(void *);

static void stumble(u32 odds)
{
    static __thread u32 n;
    if (noise(++n) % odds == 0u) rest();
}

void __tsan_atomic_thread_fence(int order)
{
    static char all;
    (void)order;
    __tsan_release(&all);
    __tsan_acquire(&all);
    stumble(32u);
}

void __tsan_volatile_read4(void *p)
{
    (void)p;
    stumble(32u);
}

void __tsan_volatile_write4(void *p)
{
    (void)p;
    stumble(32u);
}
#endif

/* ---- What happens in a run ---- */
typedef struct {
    const char *name;
    struct { u32 when; u8 letter; } send[16]; /* once that many blocks are in, or IDLE: when no capture is running,
                                                 or AFTER: the moment the PC has the close record */
    struct { u32 frame, until, letters; } pause[3]; /* the PC stops reading in this frame until that many blocks are in
                                                       and the board has read that many letters */
    u32 measured; /* the ADC goes quiet after that many blocks */
    int paced;    /* the ADC waits for CPU0's clock. Otherwise it fills buffers while CPU0 is still busy. */
    enum { FINE, WRONG_CHANNEL, SKIPPED_WORD, SHORT_BUFFER, CPU1_DEAD } fault;
    u32 fault_block;
} plan_t;
static const plan_t *plan;

static u32 adc_blocks, adc_may, adc_halt, adc_flags, cpu0_time, cpu0_away, letters, closed; /* only GET and PUT */

/* Noise of changing strength around a changing level, so that no two blocks are alike or equally long. */
static u32 sample(u32 n)
{
    return (n / N * 37u + (noise(n) & 0xfffu >> n / N % 12u)) & 0xfffu;
}

/* ---- DMA ---- */
static pthread_t dma_thread;
static int dma_runs;

static void *dma(void *none)
{
    u32 d = 0u;
    for (u32 n = 0u; n < plan->measured; ++n) {
        while (n >= GET(adc_may) || !(desc[d].status & DMA_OWNED) ||
               (plan->paced && (i32)(GET(cpu0_time) - (n + 1u) * BLOCK) < 0)) {
            if (GET(cpu0_away) && n == plan->fault_block + BUFFERS) {
                PUT(adc_flags, EBM_BIT(3)); /* the next buffer still belongs to CPU0 */
                return none;
            }
            if (GET(adc_halt)) return none;
            rest();
        }
        ebm_memw();
        assert(desc[d].buffer == (u32)(uptr)raw[d]);
        u32 fault = n == plan->fault_block ? plan->fault : FINE, status = DMA_DONE;
        for (u32 i = 0u; i < N; ++i) {
            if (fault == SKIPPED_WORD && i == 511u) continue; /* keeps what was there before */
            raw[d][i] = sample(n * N + i) | (noise(~n * N + i) & 0xfffc1000u);
        }
        if (fault == WRONG_CHANNEL) raw[d][300] |= EBM_BIT(14);
        if (fault == SHORT_BUFFER) status -= 4u << 12;
        ebm_memw();
        desc[d].status = status;
        PUT(adc_blocks, n + 1u);
        u32 next = desc[d].next;
        for (d = 0u; (u32)(uptr)&desc[d] != next; ++d) assert(d < BUFFERS - 1u);
    }
    return none;
}

/* ---- Registers, letters from the PC and the clock of CPU0 ---- */
static struct { u32 at, value; } regs[48];
static u32 busy, swings, last_pull, start_values;

static u32 *reg(u32 at)
{
    u32 i = 0u;
    while (regs[i].at && regs[i].at != at) assert(++i < 48u);
    regs[i].at = at;
    return &regs[i].value;
}

u32 ebm_host_read(u32 at)
{
    if (at == DMA_INT_RAW) return GET(adc_flags) | 3u;
    if (at == USB_CONF) {
        u32 when = plan->send[letters].when;
        if (when == IDLE && !busy && !plan->send[letters].letter) pthread_exit(NULL);
        return (when == IDLE ? !busy : when == AFTER ? GET(closed) : blocks >= when) ? 6u : 2u;
    }
    if (at == USB_FIFO) {
        u8 letter = plan->send[letters].letter;
        busy |= letter == 'G' || letter == 'R';
        PUT(letters, letters + 1u);
        return letter;
    }
    return *reg(at);
}

void ebm_host_write(u32 at, u32 value)
{
    *reg(at) = value;
    if (at == ADC_CTRL2 && value & EBM_BIT(24)) {
        assert(!dma_runs && value == (EBM_BIT(24) | interval << 12 | EBM_BIT(11)) && start_values == 1u);
        assert(*reg(DMA_LINK) == (((u32)(uptr)desc & 0xfffffu) | EBM_BIT(22)) && *reg(DMA_CONF1) & EBM_BIT(12));
        assert(*reg(ADC_DMA_CONF) == (EBM_BIT(31) | N) && *reg(DMA_PERI_SEL) == 8u && *reg(DMA_CONF0) == 12u);
        PUT(adc_halt, 0u);
        PUT(adc_flags, 0u);
        dma_runs = !pthread_create(&dma_thread, NULL, dma, NULL);
        assert(dma_runs);
    } else if (at == ADC_CTRL2 && dma_runs) {
        PUT(adc_halt, 1u);
        dma_runs = pthread_join(dma_thread, NULL);
        assert(!dma_runs);
    } else if (at == RTCIO_PAD1 && value & (PULL_UP | PULL_DOWN)) {
        assert(value == (EBM_BIT(19) | PULL_UP) || value == (EBM_BIT(19) | PULL_DOWN));
        assert(value != last_pull);
        last_pull = value;
        ++swings;
    }
}

/* CPU0's time follows the ADC and only runs on by itself once the ADC has gone quiet. CPU1 has a clock of its own, as
 * on the chip. */
static __thread u32 now;
static __thread int on_cpu1;
static int refusing; /* the PC does not read. Used by the CPU that sends. */
static u32 pauses;

u32 cycles(void)
{
    if (on_cpu1) return now += refusing && plan->pause[pauses].until == NEVER ? 1000000u : 10u;
    u32 done = GET(adc_blocks), at = done * BLOCK;
    if ((i32)(now - at) < 0) now = at;
    if (now - at < BLOCK || done == plan->measured) now += BLOCK / 16u;
    PUT(cpu0_time, now);
    return now;
}

void delay_us(u32 us)
{
    (void)cycles();
    rest();
    if (us < 10000u) return;
    PUT(cpu0_away, 1u); /* the letter L: long enough for the DMA to overflow */
    while (!GET(adc_flags)) rest();
    PUT(cpu0_away, 0u);
}

/* ---- The PC's end of the USB port ---- */
static u8 wire[1u << 21];
static u32 wire_n, frame_at, open_n, gap_from, gap_to;

static void adc_go(u32 until)
{
    if (until > GET(adc_may)) PUT(adc_may, until);
}

u32 ebm_host_ready(void)
{
    if (!refusing) return 1u;
    if (GET(blocks) < plan->pause[pauses].until || GET(letters) < plan->pause[pauses].letters) {
        rest();
        return 0u;
    }
    refusing = 0;
    ++pauses;
    return 1u;
}

void ebm_host_port(u32 offset, u32 value)
{
    u32 h[7], start = frame_at;
    assert(!refusing && wire_n < sizeof wire);
    if (offset == 0u) {
        assert(value < 256u && ++open_n < 64u);
        wire[wire_n++] = (u8)value;
        return;
    }
    assert(offset == 4u && value == 1u && open_n);
    open_n = 0u;
    if (wire_n < start + sizeof h) return;
    memcpy(h, wire + start, sizeof h);
    if (wire_n == start + sizeof h + h[5]) {
        /* The next block may come early enough to nearly fill the ring, but not to overflow it. */
        u32 next = h[2] + 1u == gap_from ? gap_to : h[2] + 1u;
        frame_at = wire_n;
        if (h[1] >> 8 & 1u) {
            PUT(closed, 1u);
            for (u32 i = 0u; i < 20u; ++i) rest(); /* the PC answers before CPU1 gets any further */
        }
        adc_go(next + 1u + noise(h[2]) % (SLOTS - 1u));
    } else if (plan->pause[pauses].until && h[2] == plan->pause[pauses].frame) {
        /* This block and the next 63 fit into the ring. What comes after them until the PC reads again is lost. */
        refusing = 1;
        gap_from = h[2] + SLOTS;
        gap_to = plan->pause[pauses].until;
        adc_go(gap_to == NEVER ? gap_from + 50u : gap_to);
    }
}

/* ---- CPU1 ---- */
static pthread_t cpu1_thread;
static ebm_cpu1_fn_t cpu1_entry;

static void *cpu1(void *none)
{
    on_cpu1 = 1;
    cpu1_entry();
    return none;
}

int ebm_cpu1_start(ebm_cpu1_fn_t fn)
{
    if (plan->fault == CPU1_DEAD) return 0;
    cpu1_entry = fn;
    return !pthread_create(&cpu1_thread, NULL, cpu1, NULL);
}

void ebm_cpu1_stop(void)
{
    if (plan->fault != CPU1_DEAD) assert(!pthread_join(cpu1_thread, NULL));
    busy = 0u;
}

/* ---- Text ---- */
static struct { const char *key; u32 value; } said[16];
static u32 lines;
static int ready;

void flush(void) {}
void send_log(void) {}
void number(u32 x) { (void)x; }
void newline(void) {}
u32 flash_bytes(void) { return 8388608u; }
u32 adc_start_value(void) { return 1960u + start_values++; }

void text(const char *s)
{
    ready |= !strcmp(s, "READY");
}

void line(const char *key, u32 value)
{
    assert(!busy && lines < 16u); /* text would damage a stream */
    said[lines].key = key;
    said[lines++].value = value;
}

static u32 answer(const char *key)
{
    for (u32 i = 0u; i < lines; ++i) if (!strcmp(said[i].key, key)) return said[i].value;
    assert(!"no such line");
    return 0u;
}

/* ---- Runs ---- */
static void *cpu0(void *none)
{
    (void)live_scope();
    return none;
}

/* Returns the number of frames. total is what the board has to report as measured. */
static u32 run(const plan_t *p, u32 total, u32 why)
{
    pthread_t thread;
    plan = p;
    memset(regs, 0, sizeof regs);
    *reg(RTCIO_PAD1) = 0x40000000u; /* what they were before has to come back */
    *reg(IO_MUX_GPIO1) = 0x00000b00u;
    letters = busy = swings = last_pull = start_values = 0u;
    lines = pauses = wire_n = frame_at = open_n = gap_from = gap_to = 0u;
    interval = 30u;
    refusing = ready = 0;
    PUT(adc_blocks, 0u);
    PUT(cpu0_time, 0u);
    PUT(closed, 0u);
    PUT(adc_may, 1u);
    assert(!pthread_create(&thread, NULL, cpu0, NULL) && !pthread_join(thread, NULL));
    assert(!plan->send[letters].letter && ready); /* every letter was read, also after a failure */
    assert(*reg(RTCIO_PAD1) == 0x40000000u && *reg(IO_MUX_GPIO1) == 0x00000b00u && !(*reg(ADC_CTRL2) & EBM_BIT(24)));
    assert(answer("ended") == why && answer("frames") + answer("dropped") == answer("blocks"));
    assert(answer("adc_start") == 1960u && answer("timer_hz") == 2500000u && answer("timer_div") == interval);
    if (why == PC_GONE) return answer("frames");

    /* Every sample at its place, and gaps exactly where the ring had no room. */
    static i16 y[N];
    const u8 *at = wire;
    u32 h[7], block = 0u, frames = 0u, lost = 0u, g = 0u, kind = EBM_DELTA_RICE;
    for (u32 i = 0u; p->send[i].letter; ++i) if (p->send[i].letter == 'R') kind = EBM_RAW;
    for (;; at += sizeof h + h[5], ++block, ++frames) {
        assert(at + sizeof h <= wire + wire_n);
        memcpy(h, at, sizeof h);
        assert(h[0] == 0x314d4245u && h[6] == ~ebm_crc32c_update(ebm_crc32c_update(NEVER, at, 24u), at + 28, h[5]));
        for (; p->pause[g].until; ++g) {
            u32 full = p->pause[g].frame + SLOTS, until = p->pause[g].until;
            if (until > full && block != full) break;
            if (until > full) {
                lost += until - block;
                block = until;
            }
        }
        assert(h[2] == block && !h[3]);
        if (h[1] == (1u | 1u << 8)) break;
        assert(h[1] == (1u | kind << 16) && h[4] == N && ebm_decode(kind, 1u, at + 28, h[5], y, N, N) == N);
        for (u32 i = 0u; i < N; ++i) assert((u32)y[i] == sample(block * N + i));
    }
    u64 close[3];
    int fine = why <= LIMIT_REACHED && !lost;
    memcpy(close, at + 28, sizeof close);
    assert(at + 53 == wire + wire_n && !h[4] && h[5] == 25u && at[52] == fine);
    assert(block == total && close[0] == (u64)total * N && close[1] == frames && close[2] == lost);
    assert(answer("blocks") == total && answer("frames") == frames && answer("complete") == (u32)fine);
    assert(answer("dropped") == lost && answer("ring_full") == lost); /* counted by CPU1 and by CPU0 */
    printf("live_scope: %s: %u blocks, %u frames, %u lost\n", p->name, total, frames, lost);
    fflush(stdout);
    return frames;
}

static void save(int argc, char **argv, int n)
{
    if (n >= argc) return;
    FILE *f = fopen(argv[n], "wb");
    assert(f && fwrite(wire, 1u, wire_n, f) == wire_n && !fclose(f));
}

int main(int argc, char **argv)
{
    alarm(300u); /* a run that hangs is a failure too */

    /* Eleven times around the ring. Letters that mean nothing now are read and ignored, and so are wrong intervals. */
    static const plan_t whole = { .name = "complete", .measured = 720u, .send = {
        { IDLE, 'I' }, { IDLE, '2' }, { IDLE, '9' }, { IDLE, 'I' }, { IDLE, '7' }, { IDLE, 'S' }, { IDLE, 'G' },
        { 5u, 'I' }, { 6u, '?' }, { 7u, 6u }, { 720u, 'S' }, { AFTER, 'S' }, { IDLE, '?' }, { IDLE, 0u } } };
    assert(run(&whole, 720u, STOPPED) == 720u && !swings && interval == 30u);
    save(argc, argv, 1);

    /* The PC pauses until the ring is exactly full, and one block longer. */
    static const plan_t brim = { .name = "ring just full", .measured = 300u, .pause = { { 100u, 164u, 0u } }, .send = {
        { IDLE, 'G' }, { 300u, 'S' }, { AFTER, '?' }, { IDLE, 0u } } };
    static const plan_t over = { .name = "one too many", .measured = 300u, .pause = { { 100u, 165u, 0u } }, .send = {
        { IDLE, 'G' }, { 300u, 'S' }, { AFTER, '?' }, { IDLE, 0u } } };
    assert(run(&brim, 300u, STOPPED) == 300u && answer("fewest_unused") == 0u);
    assert(run(&over, 300u, STOPPED) == 299u);

    static const plan_t stall = { .name = "two long pauses", .measured = 900u,
        .pause = { { 50u, 400u, 0u }, { 600u, 700u, 0u } },
        .send = { { IDLE, 'G' }, { 900u, 'S' }, { AFTER, '?' }, { IDLE, 0u } } };
    assert(run(&stall, 900u, STOPPED) == 900u - 286u - 36u);
    save(argc, argv, 2);

    /* Lost at the very end, where no later frame shows the gap. The PC does not read on before the board has taken two
     * more letters after S. */
    static const plan_t tail = { .name = "stopped during a pause", .measured = 300u, .pause = { { 200u, 300u, 4u } },
        .send = { { IDLE, 'G' }, { 300u, 'S' }, { 300u, 'G' }, { 300u, '?' }, { AFTER, '?' }, { IDLE, 0u } } };
    assert(run(&tail, 300u, STOPPED) == 264u);

    /* The PC goes away. The board gives up after 10 s and still answers. */
    static const plan_t gone = { .name = "PC gone", .measured = NEVER, .pause = { { 30u, NEVER, 0u } }, .send = {
        { IDLE, 'G' }, { IDLE, '?' }, { IDLE, 0u } } };
    assert(run(&gone, 0u, PC_GONE) == 30u && !answer("complete"));

    /* At another rate. 12 swings in 5 blocks, for 490 blocks. */
    static const plan_t raw_limit = { .name = "uncompressed up to the limit", .measured = NEVER, .paced = 1, .send = {
        { IDLE, 'I' }, { IDLE, '4' }, { IDLE, '1' }, { IDLE, 'R' }, { 10u, 'T' }, { 500u, 'T' }, { AFTER, '?' },
        { IDLE, 0u } } };
    assert(run(&raw_limit, BLOCK_LIMIT, LIMIT_REACHED) == BLOCK_LIMIT && swings - 1174u < 6u && interval == 41u);
    save(argc, argv, 3);

    /* Damage of any kind ends the capture before the damaged block and marks it as incomplete. */
    static const char *const names[] = {
        "ADC silent", "wrong channel", "word not written", "buffer not full", "no CPU1" };
    plan_t bad = { .measured = NEVER, .fault_block = 70u, .send = { { IDLE, 'G' }, { AFTER, '?' }, { IDLE, 0u } } };
    for (u32 f = WRONG_CHANNEL; f <= SHORT_BUFFER; ++f) {
        bad.name = names[f];
        bad.fault = f;
        run(&bad, 70u, ADC_FAILED);
    }
    bad.name = names[FINE];
    bad.fault = FINE;
    bad.measured = 70u;
    run(&bad, 70u, ADC_FAILED);
    bad.name = names[CPU1_DEAD];
    bad.fault = CPU1_DEAD;
    run(&bad, 0u, NO_CPU1);

    static const plan_t late = { .name = "CPU0 late", .measured = NEVER, .fault_block = 70u,
        .send = { { IDLE, 'G' }, { 70u, 'L' }, { AFTER, '?' }, { IDLE, 0u } } };
    run(&late, 70u, ADC_FAILED);
    assert(answer("dma_flags") & EBM_BIT(3));

    puts("live_scope: ALL CHECKS PASSED");
    return 0;
}
