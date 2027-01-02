/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "dwc2_otg_s3.h"
#include "usb_packets.h"

#if defined(EBM_HOST)
/* The test plays every register, the clock and the DMA. */
u32 ebm_host_read(u32 address);
void ebm_host_write(u32 address, u32 value);
u32 cycles(void);
void delay_us(u32 us);
#define RD(a) ebm_host_read(a)
#define WR(a, v) ebm_host_write(a, v)
#else
#define RD(a) EBM_REG(a)
#define WR(a, v) (EBM_REG(a) = (v))
#endif
#define B(k) EBM_BIT(k)

/* ---- Registers ---- */

#define SYSTEM_CLK0  0x600c0018u
#define SYSTEM_RST0  0x600c0020u
#define SYSTEM_RST1  0x600c0024u
#define OTG_UNIT     B(23) /* in CLK0 and RST0 */
#define SERIAL_UNIT  B(10) /* in RST1 */

#define RTC_OPTIONS0 0x60008000u
#define RTC_WDT_CONF 0x60008098u
#define RTC_WDT_HOLD 0x6000809cu
#define RTC_WDT_FEED 0x600080acu
#define RTC_WDT_KEY  0x600080b0u
#define RTC_USB_CONF 0x60008120u
#define RTC_OPTION1  0x6000812cu
#define PHY_TO_OTG   (B(20) | B(19)) /* selected by software, OTG */
#define KEEP_ON_RESET (B(18) | B(17)) /* spare the pads and the OTG controller */

#define PAD(n)       (0x60009004u + 4u * (n))
#define SIGNAL_IN(n) (0x60004154u + 4u * (n))
#define EFUSE_WDT    0x60007034u
#define EFUSE_MAC    0x60007044u

#define WRAP_CONF    0x60039000u
#define ATTACHED     (B(20) | B(19) | B(18))            /* clocks and pads on, the controller drives the pull-up */
#define DETACHED     (ATTACHED | B(16) | B(14) | B(12)) /* both lines pulled low instead */

#define OTG(o)       (0x60080000u + (o))
#define GAHBCFG      OTG(0x008u)
#define GUSBCFG      OTG(0x00cu)
#define GRSTCTL      OTG(0x010u)
#define GINTSTS      OTG(0x014u)
#define GRXFSIZ      OTG(0x024u)
#define GNPTXFSIZ    OTG(0x028u)
#define GSNPSID      OTG(0x040u)
#define GDFIFOCFG    OTG(0x05cu)
#define DIEPTXF1     OTG(0x104u)
#define DCFG         OTG(0x800u)
#define DCTL         OTG(0x804u)
#define DSTS         OTG(0x808u)
#define DIEPMSK      OTG(0x810u)
#define DOEPMSK      OTG(0x814u)
#define DAINTMSK     OTG(0x81cu)
#define DIEPCTL(n)   OTG(0x900u + 0x20u * (n))
#define DIEPINT(n)   OTG(0x908u + 0x20u * (n))
#define DIEPTSIZ(n)  OTG(0x910u + 0x20u * (n))
#define DIEPDMA(n)   OTG(0x914u + 0x20u * (n))
#define DTXFSTS(n)   OTG(0x918u + 0x20u * (n))
#define DOEPCTL(n)   OTG(0xb00u + 0x20u * (n))
#define DOEPINT(n)   OTG(0xb08u + 0x20u * (n))
#define DOEPTSIZ(n)  OTG(0xb10u + 0x20u * (n))
#define DOEPDMA(n)   OTG(0xb14u + 0x20u * (n))

/* GAHBCFG */
#define DMA_ON           B(5)
#define BURST_OF_4       (3u << 1)
/* GRSTCTL */
#define AHB_IDLE         B(31)
#define ALL_TX           (16u << 6)
#define FLUSH_TX         B(5)
#define FLUSH_RX         B(4)
#define CORE_RESET       B(0)
/* GINTSTS */
#define OUT_EVENT        B(19) /* the sum of what DOEPINT, DOEPMSK and DAINTMSK let through */
#define IN_EVENT         B(18)
#define ENUM_DONE        B(13)
#define BUS_RESET        B(12)
#define SUSPENDED        B(11)
#define HOST_MODE        B(0)
/* DCFG, DCTL */
#define FULL_SPEED       3u
#define STALL_BAD_STATUS B(2)
#define SOFT_DISCONNECT  B(1)
/* DIEPCTL, DOEPCTL */
#define ENABLE           B(31)
#define DISABLE          B(30)
#define DATA0            B(28)
#define SNAK             B(27)
#define CNAK             B(26)
#define STALL            B(21)
#define EP1_OUT          (2u << 18 | B(15) | 64u) /* bulk, active, 64 bytes */
#define EP1_IN           (EP1_OUT | 1u << 22)     /* from FIFO 1 */
/* DIEPTSIZ, DOEPTSIZ */
#define PACKETS(n)       ((n) << 19)
#define SETUPS           (3u << 29) /* up to three SETUP packets in a row */
/* DIEPINT, DOEPINT */
#define SETUP_STORED     B(15)
#define NAK_SENT         B(13)
#define NAK_ACTIVE       B(6)
#define ASKED_EMPTY      B(4)
#define SETUP_DONE       B(3)
#define DISABLED         B(1)
#define DONE             B(0)

/* The controller has 256 words of FIFO SPRAM. Receiving needs 13 for SETUP packets, 1 for global OUT NAK, 34 for two
 * 64-byte OUT packets with status, and 2 for each of the 7 OUT endpoints (62 words). Each IN TxFIFO tracks at most 7
 * queued packets in a 3-bit hardware counter (7 * 16 = 112 words). Above the FIFOs, the DMA keeps its addresses: one
 * word for each direction of the 7 endpoints. */
#define RX_WORDS     64u
#define TX0_WORDS    16u
#define TX1_WORDS    112u
#define DMA_WORDS    200u /* where its addresses begin */

#define TRANSFER     126u /* packets. Any number up to 127 is as fast, if the next transfer comes in time. If it does not,
                           * 126 cost the least on the PC that we have measured: docs/USB_THROUGHPUT.md */
#define PACKET_US    50u  /* at least, for 64 bytes and everything around them at 12 bits per us */
#define DETACH_US    100000u /* so that every hub reports the change */

/* ---- State ---- */

ebm_otg_stats_t ebm_otg_stats;
ebm_otg_diag_t ebm_otg_diag;

/* The queue. The core of the source writes head and in, the one that polls writes tail and out. */
static u32 own[2048];
static u8 *queue = (u8 *)own;
static u32 size = sizeof own;
static volatile u32 head, tail;  /* bytes queued, bytes that the host has taken */
static u32 in, out;              /* where they are in the queue. A transfer begins at out, always a packet boundary */
static u32 flying;               /* what the running transfer occupies there */
static int running;              /* a transfer that the host has not taken completely */
static int open_end;             /* the last packet was full, so the host waits for more */
static volatile int complete;    /* the caller ended a record at head */
static volatile int broken;
static int configured, gone;
static u32 letter;               /* the last command */
static volatile u32 got[2][16];  /* a packet for endpoint 0 or 1, written by the DMA */
static u32 setup[2], reply[16];
static u32 ms, limit, last;

/* Everything waited for here takes microseconds, or up to 25 ms for the change to device mode. If it takes longer, the
 * controller is dead. */
static int wait(u32 address, u32 mask, u32 want)
{
    u32 t0 = cycles();
    while ((RD(address) & mask) != want) if (cycles() - t0 > 200000u * CPU_MHZ) return 0;
    return 1;
}

static int flush_fifos(u32 what)
{
    if (!wait(GRSTCTL, AHB_IDLE, AHB_IDLE)) return 0; /* the DMA is not writing into one */
    WR(GRSTCTL, what);
    return wait(GRSTCTL, FLUSH_TX | FLUSH_RX, 0u);
}

static void snapshot_diag(void)
{
    ebm_otg_diag.diepctl1  = RD(DIEPCTL(1));
    ebm_otg_diag.dieptsiz1 = RD(DIEPTSIZ(1));
    ebm_otg_diag.diepint1  = RD(DIEPINT(1));
    ebm_otg_diag.dtxfsts1  = RD(DTXFSTS(1));
    ebm_otg_diag.dieptxf1  = RD(DIEPTXF1);
    ebm_otg_diag.grxfsiz   = RD(GRXFSIZ);
    ebm_otg_diag.gnptxfsiz = RD(GNPTXFSIZ);
    ebm_otg_diag.gintsts   = RD(GINTSTS);
    ebm_otg_diag.dsts      = RD(DSTS);
    ebm_otg_diag.gahbcfg   = RD(GAHBCFG);
    ebm_otg_diag.diepdma1  = RD(DIEPDMA(1));
}

static void set_dcfg(u32 address)
{
    WR(DCFG, (RD(DCFG) & ~(0x7fu << 4 | 7u)) | FULL_SPEED | STALL_BAD_STATUS | (address & 127u) << 4);
}

/* ---- Transfers ---- */

/* The DMA reads these bytes until the host has taken the last packet. */
static void send(u32 n, const void *from, u32 bytes, u32 control)
{
    WR(DIEPTSIZ(n), PACKETS(bytes ? (bytes + 63u) / 64u : 1u) | bytes);
    WR(DIEPDMA(n), (u32)(uptr)from);
    ebm_memw(); /* all of them are in memory before it starts */
    WR(DIEPCTL(n), control | ENABLE | CNAK);
}

/* The DMA writes the next packet to got[n]. */
static void listen(u32 n, u32 control)
{
    if (!(RD(DOEPCTL(n)) & ENABLE)) {
        WR(DOEPTSIZ(n), (n ? 0u : SETUPS) | PACKETS(1u) | 64u);
        WR(DOEPDMA(n), (u32)(uptr)got[n]);
    }
    WR(DOEPCTL(n), control | ENABLE);
}

/* Take back what an IN endpoint has not sent yet. */
static void stop_in(u32 n)
{
    u32 ctl = RD(DIEPCTL(n));
    if (ctl & ENABLE) {
        u32 base = ctl & ~(ENABLE | CNAK);
        WR(DIEPINT(n), NAK_ACTIVE);
        WR(DIEPCTL(n), base | SNAK);
        (void)wait(DIEPINT(n), NAK_ACTIVE, NAK_ACTIVE);
        WR(DIEPCTL(n), base | SNAK | DISABLE);
        (void)wait(DIEPINT(n), DISABLED, DISABLED);
    }
    WR(DIEPINT(n), NAK_ACTIVE | DISABLED | DONE);
    (void)flush_fifos(n << 6 | FLUSH_TX);
}

/* ---- EP1: the stream ---- */

/* What is queued now gets lost. ebm_otg_begin() empties the queue, because the other core may be writing into it. */
static void drop(void)
{
    broken = 1;
    stop_in(1u);
    running = 0;
}

static u32 behind(u32 at, u32 n)
{
    return at + n == size ? 0u : at + n;
}

/* The controller does one transfer after the other and refuses the host in between, so make each as long as possible.
 * But it stays in the queue until the host has all of it: with more than half of the queue, nothing could follow at once.
 * Whole packets go first. A short packet ends the host's transfer, so it is sent only if the caller has ended a record
 * and nothing else is queued. */
static void pump(void)
{
    u32 n = head - tail, late = 0u, asked = NAK_SENT | ASKED_EMPTY;
    if (!configured || broken) return;
    if (running) {
        const u32 seen = RD(DIEPINT(1));
        if (!(seen & DONE)) return;
        WR(DIEPINT(1), seen);
        running = 0;
        tail += flying;
        out = behind(out, flying);
        n -= flying;
        late = seen & asked;
        asked = 0u;
    }
    if (n >= 64u) {
        if (n > size - out) n = size - out;
        if (n > size / 2u) n = size / 2u;
        if (n > TRANSFER * 64u) n = TRANSFER * 64u;
        flying = n &= ~63u;
    } else if (complete && (n || open_end)) {
        flying = n ? 64u : 0u; /* the queue is empty then: the next packet begins at a boundary */
        head = tail + flying;
        in = behind(out, flying);
    } else {
        return;
    }
    if (late) ++ebm_otg_stats.starved;
    if (asked) WR(DIEPINT(1), asked); /* there was nothing to send at that time */
    send(1u, queue + out, n, EP1_IN);
    ebm_otg_stats.bytes += n;
    running = 1;
    open_end = n >= 64u;
}

/* ---- EP0 ---- */

static const u8 device_descriptor[18] = {
    18u, 1u, 0x00u, 0x02u, 0u, 0u, 0u, 64u, EBM_OTG_VID & 255u, EBM_OTG_VID >> 8, EBM_OTG_PID & 255u, EBM_OTG_PID >> 8,
    0x00u, 0x01u, 0u, 1u, 2u, 1u /* strings: no maker, product, serial number */
};
static const u8 config_descriptor[32] = {
    9u, 2u, 32u, 0u, 1u, 1u, 0u, 0x80u, 50u, /* powered by the bus, 100 mA */
    9u, 4u, 0u, 0u, 2u, 255u, 0u, 0u, 0u,
    7u, 5u, 0x81u, 2u, 64u, 0u, 0u,
    7u, 5u, 0x01u, 2u, 64u, 0u, 0u
};

_Static_assert(2u * sizeof EBM_OTG_PRODUCT < 64u, "a reply is always shorter than a packet, which ends it");

static u32 answer(const void *from, u32 n)
{
    for (u32 i = 0u; i < n; ++i) ((u8 *)reply)[i] = ((const u8 *)from)[i];
    return n;
}

static u32 string(u32 index)
{
    u8 *r = (u8 *)reply;
    u32 n = 2u;
    if (index == 0u) {
        r[n++] = 0x09u; /* US English */
        r[n++] = 0x04u;
    } else if (index == 1u) {
        for (const char *s = EBM_OTG_PRODUCT; *s; ++s, n += 2u) r[n] = (u8)*s, r[n + 1u] = 0u;
    } else if (index == 2u) {
        for (u32 i = 0u; i < 17u; ++i, n += 2u) {
            u32 byte = RD(EFUSE_MAC + (i < 6u ? 4u : 0u)) >> 8u * ((i < 6u ? 1u : 5u) - i / 3u);
            r[n] = i % 3u == 2u ? ':' : (u8)"0123456789ABCDEF"[byte >> (i % 3u ? 0u : 4u) & 15u];
            r[n + 1u] = 0u;
        }
    } else {
        return 0u;
    }
    r[0] = (u8)n;
    r[1] = 3u;
    return n;
}

/* Fill reply and return its length. */
static u32 descriptor(u32 value)
{
    switch (value >> 8) {
    case 1u: return answer(device_descriptor, sizeof device_descriptor);
    case 2u: return answer(config_descriptor, sizeof config_descriptor);
    case 3u: return string(value & 255u);
    default: return 0u; /* a qualifier, for one, is only for devices that can do high speed */
    }
}

static void configure(u32 on)
{
    drop();
    configured = (int)on;
    WR(DIEPCTL(1), on ? EP1_IN | DATA0 : 0u);
    WR(DOEPCTL(1), on ? EP1_OUT | DATA0 : 0u);
    if (on) listen(1u, EP1_OUT | CNAK);
}

/* Be ready for a SETUP packet on endpoint 0. CNAK lets in the empty packet by which the host confirms an answer. At any
 * other time it can lock up the DMA, if the host sends data after a SETUP packet. */
static void await_setup(u32 flags)
{
    listen(0u, RD(DOEPCTL(0)) | flags);
}

static void request(void)
{
    const u32 value = setup[0] >> 16, index = setup[1] & 0xffffu, room = setup[1] >> 16;
    u32 n = 0u, ok = 1u;
    if (RD(DIEPCTL(0)) & ENABLE) stop_in(0u); /* the host gave up on the request before this one */
    reply[0] = 0u;
    switch (setup[0] & 0xffffu) { /* type, then request in the upper byte */
    case 0x0680u: ok = n = descriptor(value); break;
    case 0x0500u: set_dcfg(value); break; /* used after this request */
    case 0x0900u: if ((ok = value < 2u)) configure(value); break;
    case 0x0880u: reply[0] = (u32)configured; n = 1u; break;
    case 0x0080u: case 0x0081u: case 0x0082u: n = 2u; break; /* status: nothing to report */
    case 0x0a81u: n = 1u; break;                             /* the only setting of the only interface */
    case 0x0b01u: if ((ok = configured && !value && !index)) configure(1u); break;
    case 0x0102u: /* clear halt: both sides start again with DATA0 */
        ok = configured && !value && (index == 0x81u || index == 0x01u);
        if (ok && index == 0x01u) WR(DOEPCTL(1), EP1_OUT | DATA0);
        if (ok && index == 0x81u) {
            drop();
            WR(DIEPCTL(1), EP1_IN | DATA0);
        }
        break;
    case 0x01c0u:
        if (!index && value == 0u) n = answer(&ebm_otg_stats, sizeof ebm_otg_stats);
        else if (!index && value == 1u) { snapshot_diag(); n = answer(&ebm_otg_diag, sizeof ebm_otg_diag); }
        else ok = 0u;
        break;
    default: ok = 0u;
    }
    if (!ok) { /* the next SETUP packet ends the stall */
        WR(DIEPCTL(0), RD(DIEPCTL(0)) | STALL);
        await_setup(STALL);
        return;
    }
    if (n > room) n = room;
    await_setup(n ? CNAK : 0u);
    send(0u, reply, n, RD(DIEPCTL(0)));
}

/* The DMA has stored a packet from the host. */
static void receive(void)
{
    u32 seen = RD(DOEPINT(1));
    if (seen) {
        WR(DOEPINT(1), seen);
        if (seen & DONE) {
            if (got[1][0] & 255u) letter = got[1][0] & 255u;
            got[1][0] = 0u; /* the next one may be empty */
            listen(1u, EP1_OUT | CNAK);
        }
    }
    seen = RD(DOEPINT(0));
    WR(DOEPINT(0), seen); /* the controller reports no further SETUP while one of these is pending */
    if (seen & SETUP_DONE) {
        /* The address is now behind the last SETUP packet, or anywhere after damaged ones: refuse that. */
        const u32 at = (RD(DOEPDMA(0)) - (u32)(uptr)got[0]) / 4u - 2u;
        setup[0] = at < 15u ? got[0][at] : ~0u;
        setup[1] = at < 15u ? got[0][at + 1u] : 0u;
        request();
    } else if (seen & DONE && !(seen & SETUP_STORED)) {
        await_setup(0u);
    }
}

static void bus_reset(void)
{
    WR(DOEPCTL(0), RD(DOEPCTL(0)) | SNAK);
    WR(DOEPCTL(1), RD(DOEPCTL(1)) | SNAK);
    stop_in(0u);
    drop();
    (void)flush_fifos(FLUSH_RX);
    set_dcfg(0u); /* address 0 */
    await_setup(0u);
    configured = 0;
}

static void enum_done(void)
{
    (void)RD(DSTS);
    WR(DIEPCTL(0), RD(DIEPCTL(0)) & ~3u); /* 64-byte packets on EP0 */
    await_setup(0u);
}

/* ---- The link ---- */

/* Reset the chip, RTC domain included, after so many seconds. 0: never. */
static void watchdog(u32 seconds)
{
    WR(RTC_WDT_KEY, 0x50d83aa1u);
    WR(RTC_WDT_CONF, 0u);
    if (seconds) {
        /* It counts the slow clock, about 136 kHz. The first stage shifts its limit by 1 plus an eFuse value. */
        WR(RTC_WDT_HOLD, seconds * 136000u >> (1u + (RD(EFUSE_WDT) >> 16 & 3u)));
        WR(RTC_WDT_FEED, B(31));
        WR(RTC_WDT_CONF, B(31) | 4u << 28 | 7u << 16 | 7u << 13); /* on, system reset, longest reset pulses */
    }
    WR(RTC_WDT_KEY, 0u);
}

int ebm_otg_open(u32 seconds)
{
    if (seconds - 1u > EBM_OTG_LONGEST - 1u) return 0;

    /* The ROM loader has set this controller up for an external transceiver. Begin with a reset. */
    WR(RTC_USB_CONF, RD(RTC_USB_CONF) & ~KEEP_ON_RESET);
    WR(SYSTEM_CLK0, RD(SYSTEM_CLK0) | OTG_UNIT);
    WR(SYSTEM_RST0, RD(SYSTEM_RST0) | OTG_UNIT);
    WR(SYSTEM_RST0, RD(SYSTEM_RST0) & ~OTG_UNIT);
    WR(WRAP_CONF, DETACHED);

    /* No pin says that the other end is a powered host, so tie these inputs: B plug, A session no, B session, power. */
    WR(SIGNAL_IN(58), B(7) | 0x38u);
    WR(SIGNAL_IN(59), B(7) | 0x3cu);
    WR(SIGNAL_IN(60), B(7) | 0x38u);
    WR(SIGNAL_IN(61), B(7) | 0x38u);

    if (!wait(GSNPSID, 0xffff0000u, 0x4f540000u) || !wait(GRSTCTL, AHB_IDLE, AHB_IDLE)) return 0; /* "OT" */
    WR(GRSTCTL, CORE_RESET);
    if (!wait(GRSTCTL, AHB_IDLE | CORE_RESET, AHB_IDLE)) return 0;
    delay_us(100u);
    WR(GUSBCFG, B(30) | 5u << 10 | B(6) | 7u); /* device only, turnaround time, full speed, longest wait for a reply */
    if (!wait(GINTSTS, HOST_MODE, 0u)) return 0;
    WR(DCTL, SOFT_DISCONNECT);
    set_dcfg(0u);
    WR(GRXFSIZ, RX_WORDS);
    WR(GNPTXFSIZ, TX0_WORDS << 16 | RX_WORDS);
    WR(DIEPTXF1, TX1_WORDS << 16 | (RX_WORDS + TX0_WORDS));
    WR(GDFIFOCFG, DMA_WORDS << 16 | DMA_WORDS); /* before the DMA is switched on */
    if (!flush_fifos(ALL_TX | FLUSH_TX | FLUSH_RX)) return 0;
    WR(GAHBCFG, DMA_ON | BURST_OF_4);
    WR(DIEPMSK, DONE);
    WR(DOEPMSK, SETUP_DONE | DONE);
    WR(DAINTMSK, B(1) | B(16) | B(17)); /* EP1 IN, EP0 OUT, EP1 OUT */

    /* Serial/JTAG has not noticed anything so far. From here on the watchdog guarantees the way back. */
    limit = seconds * 1000u;
    watchdog(seconds + 5u);
    WR(PAD(19), RD(PAD(19)) | 3u << 10); /* the transceiver needs the strongest drive on both data pins */
    WR(PAD(20), RD(PAD(20)) | 3u << 10);
    WR(RTC_USB_CONF, RD(RTC_USB_CONF) | PHY_TO_OTG);
    last = cycles();
    delay_us(DETACH_US);
    WR(DCTL, 0u);
    WR(WRAP_CONF, ATTACHED);
    return 1;
}

void ebm_otg_close(void)
{
    snapshot_diag();
    WR(WRAP_CONF, DETACHED);
    WR(DCTL, SOFT_DISCONNECT);
    delay_us(DETACH_US);
    /* Start Serial/JTAG afresh: bytes it had not handed over before a disconnect have left an ESP32-C5 deaf. */
    WR(SYSTEM_RST1, RD(SYSTEM_RST1) | SERIAL_UNIT);
    WR(SYSTEM_RST1, RD(SYSTEM_RST1) & ~SERIAL_UNIT);
    WR(SYSTEM_RST0, RD(SYSTEM_RST0) | OTG_UNIT);
    /* The reset below spares the RTC domain: this switch, the request for the ROM loader and the watchdog, which would
     * otherwise interrupt esptool a few seconds later. */
    WR(RTC_USB_CONF, RD(RTC_USB_CONF) & ~PHY_TO_OTG);
    WR(RTC_OPTION1, 1u);
    watchdog(0u);
    WR(RTC_OPTIONS0, RD(RTC_OPTIONS0) | B(31));
    for (;;) {}
}

static void attend(u32 events)
{
    if (events & BUS_RESET) {
        WR(GINTSTS, BUS_RESET);
        bus_reset();
    }
    if (events & ENUM_DONE) {
        WR(GINTSTS, ENUM_DONE);
        enum_done();
    }
    if (events & SUSPENDED) { /* 3 ms of silence. A host that has no use for the device right now may do that. */
        WR(GINTSTS, SUSPENDED);
        if (running || (!broken && head != tail)) gone = 1;
    }
    if (events & OUT_EVENT) receive();
}

int ebm_otg_poll(void)
{
    const u32 events = RD(GINTSTS);
    for (; cycles() - last >= 1000u * CPU_MHZ; last += 1000u * CPU_MHZ) ++ms;
    if (events & (BUS_RESET | ENUM_DONE | SUSPENDED | OUT_EVENT)) attend(events);
    if (events & IN_EVENT || !running) pump();
    return ms < limit && !gone;
}

u32 ebm_otg_free_us(void)
{
    const u32 left = running ? RD(DIEPTSIZ(1)) >> 19 & 127u : 0u; /* packets. One of them can be on the bus already */
    return left > 1u ? PACKET_US * (left - 1u) : 0u;
}

u32 ebm_otg_command(void)
{
    u32 c = letter;
    letter = 0u;
    return c;
}

u32 ebm_otg_ms(void)
{
    return ms;
}

void ebm_otg_begin(void)
{
    if (broken || (!running && head == tail)) { /* nothing is on its way */
        head = tail = in = out = 0u;
        complete = open_end = 0;
        broken = 0;
    }
    ebm_otg_stats.bytes = ebm_otg_stats.ms = ebm_otg_stats.starved = 0u;
}

/* ---- The queue ---- */

void ebm_otg_queue(void *memory, u32 bytes)
{
    queue = memory;
    size = bytes;
}

u32 ebm_otg_room(void)
{
    return size - (head - tail);
}

void *ebm_otg_claim(u32 n)
{
    return !broken && n <= ebm_otg_room() && n <= size - in ? queue + in : NULL;
}

void ebm_otg_commit(u32 n)
{
    in = behind(in, n);
    complete = 0;
    ebm_memw(); /* the bytes are in memory before the other core hears of them */
    head += n;
}

/* ---- usb_packets.h ---- */

static int usable(void)
{
    return ebm_otg_poll() && configured && !broken;
}

typedef u32 __attribute__((may_alias)) word;

static void copy(u8 *to, const u8 *from, u32 n)
{
    if (!(((uptr)to | (uptr)from) & 3u))
        for (; n >= 4u; n -= 4u, to += 4, from += 4) *(word *)(void *)to = *(const word *)(const void *)from;
    for (; n; --n) *to++ = *from++;
}

int ebm_usb_write(const u8 *p, u32 n, int end)
{
    while (n) {
        u32 k = ebm_otg_room();
        if (k > size - in) k = size - in;
        if (k > n) k = n;
        copy(queue + in, p, k);
        ebm_otg_commit(k);
        p += k;
        n -= k;
        if (n && !usable()) return 0;
    }
    complete = end;
    return usable();
}

int ebm_usb_drain(void)
{
    while (usable()) if (!running && head == tail && !(complete && open_end)) return 1;
    return 0;
}
