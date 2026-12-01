// teensyrom-snoop: the phi2-ISR half.  Included by Teensy.ino just before MinimalBoot/Common/ISRs.c
// (main image only: FeatWriteSnoop is defined in TeensyROM.h).
//
// isrPHI2 calls WriteSnoopTap() on a C64 write whose page is in the map:
//    if (!R_Wn && WriteSnoopHot.page[Address >> 8]) WriteSnoopTap(Address);
// That test is the whole cost on every other cycle (one byte load from DTCM on a write, nothing on a
// read).  WriteSnoopTap waits for the data bus (nS_DataSetup after phi2 rise, as every IO1/IO2 write
// handler does), so only watched writes pay that wait.
#ifdef FeatWriteSnoop

#define WriteSnoopToken 0x6453   // 'd' 'S': start / stop / status, see docs/PROTOCOL.md

#define SNOOP_COLD FLASHMEM
#include "snoop/snoop.h"

snoop_hot_t WriteSnoopHot;             // plain global: DTCM, the ISR's fast RAM (~4.9 KB)
DMAMEM snoop_t WriteSnoopState;        // the main loop's half: RAM2 (~9 KB)
Stream *WriteSnoopOut = NULL;          // the channel that started the run

FASTRUN __attribute__((noinline)) void WriteSnoopTap(uint16_t Address)
{
   if (!snoop_isr_match(&WriteSnoopHot, Address)) return;
   snoop_isr_store(&WriteSnoopHot, Address, DataPortWaitRead(), StartCycCnt);
}

// The TeensyROM's own DMA writes (WriteC64Mem, WriteC64Spans: c64cast sets the SID up this way) never reach
// the test above: isrPHI2 hands a running transfer to DMATransferISR and returns.  DMATransferISR (DMAControl.c,
// included above this file, so it declares this) calls it in the same interrupt for each byte it wrote, with the
// byte it drove and DMAByte's StartCycCnt from that cycle (`Stamp`).  It calls it one cycle late, just after phi2
// falls, in the nS_DMABAWait (200 ns) DMAByte waits anyway: after DMAByte returns only ~100 ns are left before
// phi2 falls, and sn17 called it there, made the next byte's falling-edge latch late and corrupted DMA writes.
FASTRUN __attribute__((noinline)) void WriteSnoopDmaTap(uint16_t Address, uint8_t Data, uint32_t Stamp)
{
   if (!snoop_isr_match(&WriteSnoopHot, Address)) return;
   snoop_isr_store(&WriteSnoopHot, Address, Data, Stamp);
}

#endif
