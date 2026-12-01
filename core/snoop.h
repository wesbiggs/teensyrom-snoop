/* teensyrom-snoop: capture C64 bus writes to chosen addresses and stream them.
 *
 * Portable C99, also compiled as C++ by the TeensyROM firmware (keep it C++-clean).
 *
 * Two halves:
 *   - the ISR side (snoop_hot_t, snoop_isr_match / snoop_isr_store): a two-level address filter and
 *     a single-producer ring of {stamp, address, data}.  This is all the phi2 interrupt touches;
 *     keep it small and in fast RAM (DTCM on the Teensy).
 *   - the main-loop side (snoop_t, snoop_poll): drains the ring, converts CPU-clock stamps to C64
 *     cycles, groups writes to consecutive addresses into blocks {dt, addr, len, bytes} and frames
 *     them (COBS + CRC-16) into an output FIFO that the glue sends without blocking.
 *
 * Wire format: docs/PROTOCOL.md.
 */
#ifndef SNOOP_H
#define SNOOP_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SNOOP_PROTO_VERSION 9
#define SNOOP_AUDIO_NONE    0xFFFF   /* STATUS audio_low: no packet of the emulator's samples since the last STATUS */

#ifndef SNOOP_MAX_RANGES
#define SNOOP_MAX_RANGES   16     /* address ranges per start command */
#endif
#ifndef SNOOP_POOL_PAGES
#define SNOOP_POOL_PAGES   16     /* distinct 256-byte pages that may hold watched addresses */
#endif
#ifndef SNOOP_RING
#define SNOOP_RING         512    /* ISR ring entries, power of two (8 bytes each) */
#endif
#ifndef SNOOP_SIDE
#define SNOOP_SIDE         256    /* writes the main loop queues itself (the TeensyROM's own DMA) per poll */
#endif
#ifndef SNOOP_FRAME_MAX
#define SNOOP_FRAME_MAX    512    /* largest frame payload before COBS/CRC */
#endif
#ifndef SNOOP_OUT_SIZE
#define SNOOP_OUT_SIZE     8192   /* output FIFO (framed bytes waiting for the channel), power of two */
#endif

#ifndef SNOOP_PROBE_STALL
#define SNOOP_PROBE_STALL  40     /* CPU cycles: a gap between two counter reads longer than this is an interrupt */
#endif

#if (SNOOP_RING & (SNOOP_RING - 1)) != 0 || (SNOOP_OUT_SIZE & (SNOOP_OUT_SIZE - 1)) != 0
#error "SNOOP_RING and SNOOP_OUT_SIZE must be powers of two"
#endif

/* frame types (first payload byte) */
enum {
   SNOOP_F_HELLO  = 0x01,
   SNOOP_F_WRITES = 0x02,
   SNOOP_F_STATUS = 0x03,
   SNOOP_F_BYE    = 0x04
};

/* BYE reasons */
enum {
   SNOOP_BYE_STOPPED  = 0,   /* stop command */
   SNOOP_BYE_REPLACED = 1,   /* a new start command took over */
   SNOOP_BYE_CHANNEL  = 2    /* the channel went away (glue decides) */
};

typedef struct {
   uint32_t stamp;   /* CPU cycle counter at phi2 rise */
   uint16_t addr;
   uint8_t  data;
   uint8_t  pad;
} snoop_ev_t;

typedef struct {
   uint16_t first, last;   /* inclusive */
} snoop_range_t;

/* Everything the phi2 ISR touches. */
typedef struct {
   uint8_t           page[256];                      /* 0: page not watched, else 1 + pool index */
   uint32_t          bits[SNOOP_POOL_PAGES][8];      /* one bit per address in the page */
   volatile uint32_t head;                           /* written by the ISR only */
   volatile uint32_t tail;                           /* written by the main loop only */
   volatile uint32_t dropped;                        /* ISR: ring full */
   volatile uint32_t late[3];                        /* late phi2 interrupts: any, > ~250 ns, > ~1 us (an edge missed) */
   uint32_t          late_cyc[2];                    /* CPU cycles between two interrupts above which late[1] / late[2] count */
   snoop_ev_t        ring[SNOOP_RING];
} snoop_hot_t;

/* Compiler barrier.  The ISR and the main loop share one core, so no CPU fence is needed, but the
 * compiler may move the plain ring accesses across the volatile head/tail ones (GCC 13 did put the
 * entry's stores after the head store in WriteSnoopTap). */
#if defined(__GNUC__) || defined(__clang__)
#define SNOOP_BARRIER() __asm__ __volatile__("" ::: "memory")
#else
#define SNOOP_BARRIER() do {} while (0)
#endif

/* ---- ISR side ------------------------------------------------------------------------------- */

/* Second-level test, after the caller saw hot->page[addr >> 8] != 0. */
static inline int snoop_isr_match(const snoop_hot_t *hot, uint16_t addr)
{
   const uint8_t p = hot->page[addr >> 8];
   if (!p) return 0;
   return (hot->bits[p - 1][(addr & 0xff) >> 5] >> (addr & 31)) & 1u;
}

/* isrPHI2's "late" branch (an interrupt more than nS_MaxAdj after the previous one) calls this with
 * the CPU cycles since the previous interrupt: a diagnostic of what else holds the bus interrupt up
 * (interrupts switched off by a USB transfer, a long ISR, ...).  Counts from the start command. */
static inline void snoop_isr_late(snoop_hot_t *hot, uint32_t cyc_since_last)
{
   hot->late[0]++;
   if (cyc_since_last > hot->late_cyc[0])
   {
      hot->late[1]++;
      if (cyc_since_last > hot->late_cyc[1]) hot->late[2]++;
   }
}

static inline void snoop_isr_store(snoop_hot_t *hot, uint16_t addr, uint8_t data, uint32_t stamp)
{
   const uint32_t h = hot->head;
   const uint32_t next = (h + 1) & (SNOOP_RING - 1);
   if (next == hot->tail) { hot->dropped++; return; }
   snoop_ev_t *e = &hot->ring[h];
   e->stamp = stamp;
   e->addr = addr;
   e->data = data;
   SNOOP_BARRIER();          /* the entry is complete before head says so */
   hot->head = next;
}

/* ---- main-loop side ------------------------------------------------------------------------- */

typedef struct {
   snoop_hot_t   *hot;
   int            running;

   /* configuration of the current run */
   snoop_range_t  ranges[SNOOP_MAX_RANGES];
   uint8_t        nranges;
   uint8_t        max_gap;        /* C64 cycles: a write joins the open block when within this of the previous one */
   uint32_t       phi2_hz;        /* C64 clock used for stamp conversion */
   uint32_t       cpu_hz;         /* stamp clock */
   uint16_t       flush_us;       /* send a non-empty WRITES frame after this long */
   uint16_t       status_ms;      /* STATUS frame period, 0 = only on request/stop */

   /* time conversion */
   uint32_t       last_stamp;
   uint64_t       c64_time;       /* C64 cycles since the start */
   uint64_t       rem;            /* remainder of the stamp -> cycle division, in cpu_hz units */
   int            have_stamp;

   /* WRITES frame being built (payload only) */
   uint8_t        frame[SNOOP_FRAME_MAX];
   uint16_t       flen;
   uint16_t       seq;
   uint64_t       block_time;     /* time of the open block's first write */
   uint64_t       last_write;     /* time of the open block's last write */
   uint64_t       prev_block;     /* time of the previous block in this frame (dt base) */
   uint16_t       block_addr;
   uint16_t       len_at;         /* frame offset of the open block's length byte, 0 = no open block */
   uint32_t       frame_born_us;

   /* statistics */
   uint32_t       dropped_seen;   /* hot->dropped at the last STATUS */
   uint32_t       out_dropped;    /* frames lost because the output FIFO was full */
   uint32_t       ring_hiwater;
   uint32_t       last_status_us;
   uint32_t       writes;

   /* CPU probe (snoop_cpu_probe), since the last STATUS */
   uint32_t       probe_cyc;      /* CPU cycles spent probing */
   uint32_t       probe_free;     /* ...of which the main loop had (no interrupt running) */
   uint16_t       probe_worst;    /* lowest free share of a single probe, per mille (1000 = no probe yet) */
   uint32_t       probe_stall;    /* longest single interruption, CPU cycles */

   /* A consumer of the writes (phase 2: an emulator on the Teensy).  snoop_poll calls on_write for every
    * captured write, in order, with its exact C64 time; snoop_init clears it, snoop_start leaves it.  The glue
    * adds what the consumer cost to emu_cyc / emu_c64, which the next STATUS reports and clears (version 5). */
   void         (*on_write)(void *ctx, uint64_t time, uint16_t addr, uint8_t data);
   void          *on_write_ctx;
   uint32_t       emu_cyc;        /* CPU cycles the consumer took (wall time: interrupts included) */
   uint32_t       emu_c64;        /* C64 cycles it emulated */
   /* The USB audio dongle playing the emulator (version 8), from the glue, since the last STATUS: the fewest
    * samples buffered when a packet was taken (SNOOP_AUDIO_NONE: none taken), packets short of samples
    * (underruns), samples skipped to get back to the buffer's target after a stall (trimmed). */
   uint16_t       audio_low;
   uint32_t       audio_under;
   uint32_t       audio_trim;

   /* Writes the main loop reports itself: the TeensyROM's own DMA, which isrPHI2 never sees (it hands the
    * transfer to DMATransferISR and returns).  snoop_side_write queues them; snoop_poll merges them into the
    * ring's order by stamp.  Not in the ISR: the ring has one producer, and any work inside the DMA transfer
    * loop corrupted DMA on hardware (sn17, sn18).  Main loop only.  Lost ones count in STATUS dropped. */
   snoop_ev_t     side[SNOOP_SIDE];
   uint16_t       nside;
   uint32_t       side_dropped;

   /* output FIFO */
   uint8_t        out[SNOOP_OUT_SIZE];
   uint32_t       out_head, out_tail;
} snoop_t;

/* Clear everything; hot is the ISR's block (may live elsewhere in memory). */
void snoop_init(snoop_t *s, snoop_hot_t *hot);

/* Start a run.  Returns 0, or a negative error:
 *   -1 bad range count, -2 a range with first > last, -3 more than SNOOP_POOL_PAGES pages.
 * The ISR sees nothing until the page map is written, which is done last; a run already going
 * is stopped first (BYE REPLACED).  now_us is the glue's microsecond clock. */
int  snoop_start(snoop_t *s, const snoop_range_t *ranges, uint8_t nranges, uint8_t max_gap,
                 uint32_t phi2_hz, uint32_t cpu_hz, uint32_t now_us, uint32_t now_stamp);

/* The checks snoop_start makes on the ranges, without touching anything: 0 or its error code. */
int  snoop_check(const snoop_range_t *ranges, uint8_t nranges);

/* Stop capturing (page map cleared first), drain what the ring holds, send STATUS and BYE. */
void snoop_stop(snoop_t *s, uint8_t reason, uint32_t now_us, uint32_t now_stamp);

/* Main loop: drain the ring, close frames that are full or older than flush_us, STATUS on its
 * period.  now_stamp is the stamp clock read BEFORE the call (so every event already in the ring
 * is no later than it, give or take the ISR's late-entry adjustment, which is clamped); the time
 * base moves up to it even with no writes, so a long quiet spell cannot wrap the 32-bit stamp.
 * The glue must call it at least every 2^31 stamp ticks (3.5 s at 600 MHz).
 * Returns the number of events taken. */
uint32_t snoop_poll(snoop_t *s, uint32_t now_us, uint32_t now_stamp);

/* Main loop: writes it made itself to C64 addresses (a DMA transfer that has just completed): `len` bytes from
 * `data`, to `addr` onwards, or all to `addr` when `fixed`, all stamped `stamp`.  Queues the watched ones for
 * the next snoop_poll, which puts them in order among the ISR's by stamp.  Returns how many were queued. */
uint32_t snoop_side_write(snoop_t *s, uint16_t addr, const uint8_t *data, uint32_t len, int fixed, uint32_t stamp);

/* CPU probe, for phase 2 (an emulator in the main loop): how much of the CPU the interrupts leave.
 * Spins for window_cyc CPU cycles reading the cycle counter through cyc(); every gap between two reads
 * longer than SNOOP_PROBE_STALL is time an interrupt took (isrPHI2 above all).  Interrupts shorter than
 * that count as free, so the result is an upper bound.  Adds to the next STATUS; returns the free cycles.
 * Blocks the caller for the window: the glue runs it briefly and seldom (1 ms every 100 ms). */
uint32_t snoop_cpu_probe(snoop_t *s, uint32_t (*cyc)(void), uint32_t window_cyc);

/* Queue a STATUS frame now (closes the open WRITES frame first). */
void snoop_status(snoop_t *s);

/* Output FIFO: bytes ready, and taking them. */
uint32_t snoop_out_avail(const snoop_t *s);
uint32_t snoop_out_take(snoop_t *s, uint8_t *dst, uint32_t max);

/* Helpers, exposed for tests and the host side. */
uint16_t snoop_crc16(const uint8_t *p, size_t n);          /* CRC-16/CCITT-FALSE */
size_t   snoop_cobs_encode(const uint8_t *in, size_t n, uint8_t *out);  /* out >= n + n/254 + 1 */

#ifdef __cplusplus
}
#endif
#endif
