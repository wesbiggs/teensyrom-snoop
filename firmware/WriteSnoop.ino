// teensyrom-snoop: the main-loop half.  Command 0x6453 from the USB serial or TCP channel, and
// WriteSnoopService() from loop().  Protocol: docs/PROTOCOL.md in teensyrom-snoop.

#ifdef FeatWriteSnoop

#include "snoop/snoop.c"

// The TeensyROM's own DMA writes (WriteC64Mem, WriteC64Spans: c64cast sets the SID up this way) never reach
// WriteSnoopTap: isrPHI2 hands a running transfer to DMATransferISR and returns.  DMAControl.c calls this from
// the main loop once a write transfer (or a locked slice) has completed; the watched bytes go into the stream,
// stamped now, merged with the ISR's by snoop_poll.  Nothing is added inside the transfer: sn17 and sn18 called
// a tap from DMATransferISR's byte loop, and even a call that matched nothing corrupted DMA on hardware (sn18d,
// the same image with the call switched off, was fine).
FLASHMEM void WriteSnoopDmaWrote(uint16_t Address, const uint8_t *Data, uint32_t Length, bool Fixed)
{
   if (!WriteSnoopState.running) return;
   snoop_side_write(&WriteSnoopState, Address, Data, Length, Fixed, ARM_DWT_CYCCNT);
}

bool WriteSnoopReady = false;
bool WriteSnoopDtrAtStart = false;   // a USB serial run whose host had DTR up: stop when it drops (port closed)
// The running capture is the dongle's own, started by WriteSnoopAutoService: no channel, its frames dropped.
// (No "(FunctionName)" on a declaration's line: the sketch preprocessor takes that for a function pointer and
// puts every prototype above it, ahead of the types they use.)
bool WriteSnoopLocal = false;

// Sending in batches.  Every USB transfer the Teensy core starts (schedule_transfer in usb.c) runs with
// all interrupts off, the phi2 ISR included, and a small write starts one of its own.  Streaming in small
// pieces (~500 transfers/s) made cartridge games glitch or crash (Ms. Pac-Man) while TCP was fine.  So the
// output goes out at most every WriteSnoopSendEveryMs (20 on USB serial unless the start command asks for
// another value; 0 = at once, TCP's default), or when WriteSnoopBatchBytes are waiting, in as few writes as
// the channel takes.
//
// On TCP (from 0.9-sn3) the default is Nagle's rule, as upstream's SwiftLink Tx (PR #80): send at once while
// nothing sent earlier is unacknowledged (availableForWrite() back at the full socket size), otherwise collect
// until 1 KB or WriteSnoopTcpMaxMs.  A fast LAN keeps near-zero latency; a slow link (multi-hop WiFi) gets fewer,
// larger segments instead of one small one every ~2 ms.  A send interval in the start command replaces the rule.
#define WriteSnoopUsbDefaultMs  20
#define WriteSnoopTcpMaxMs      20
#define WriteSnoopBatchBytes    1024
bool WriteSnoopNagle = false;
uint32_t WriteSnoopSendEveryMs = 0;
uint32_t WriteSnoopLastSendMs = 0;
DMAMEM uint8_t WriteSnoopTxBuf[2048];   // one USB serial transmit buffer (TX_SIZE) per write

// CPU probe (0.9-sn6), for phase 2 (docs/USB-AUDIO.md): while a capture runs, every WriteSnoopProbeEveryMs the loop
// spins for WriteSnoopProbeUs on the cycle counter, and snoop_cpu_probe counts the gaps the interrupts took.  The share
// left goes out in STATUS (protocol 4).  It holds up loop() for that 1 ms, 1% of the time.
#define WriteSnoopProbeEveryMs  100
#define WriteSnoopProbeUs       1000
#ifndef WriteSnoopCycles
#define WriteSnoopCycles() ARM_DWT_CYCCNT
#endif
uint32_t WriteSnoopLastProbeMs = 0;
FLASHMEM uint32_t WriteSnoopReadCycles() { return WriteSnoopCycles(); }

#ifdef FeatTCPListen
// The data port (0.9-sn4).  A client connects to WriteSnoopDataPort and sends the same commands there; the stream
// goes back on that connection, so the TeensyROM's own port (2112) stays free for other tools (trls, trvdrive,
// file transfers) during a capture.  A start on 2112 or USB serial still works as before.
// NativeEthernet's EthernetServer::available() listens on first call, and hands over a client only once it has
// sent something, waiting up to 10 s for that: a client must send its command right after connecting.
#define WriteSnoopDataPort 6581
EthernetServer WriteSnoopServer(WriteSnoopDataPort);
EthernetClient WriteSnoopClient;
#endif

FLASHMEM void WriteSnoopSetup()
{
   if (WriteSnoopReady) return;
   snoop_init(&WriteSnoopState, &WriteSnoopHot);
   WriteSnoopReady = true;
}

FLASHMEM uint32_t WriteSnoopPhi2Hz()
{
   return (IO1[wRegVid_TOD_Clks] & rvtcNTSC) ? 1022727 : 985248;
}

// The SID emulator (0.9-sn7, phase 2 step 2, docs/USB-AUDIO.md): only in a tree that has reSID in src/reSID/
// (tools/fetch_resid.py; GPL-2.0-or-later, so such an image is GPL as a whole).  One 6581 at 48 kHz, fast
// sampling, clocked to each captured write to $D400-$D41F on its exact C64 cycle and then to "now" on every
// loop pass.  STATUS (protocol 5) reports its cost as emu_cyc (CPU cycles taken, interrupts included) for
// emu_c64 (C64 cycles emulated).  From 0.9-sn11 (phase 2 step 4) its samples can go to the USB audio dongle:
// audio mode 3 puts them in WriteSnoopSidRing, which the USB interrupt empties 48 a frame (below).
// WriteSnoopNoAudio (not defined in a normal build): leave out the dongle driver, the audio command and reSID,
// so a build can measure the write tap and its streaming on their own (.github/workflows/size.yml).
#if !defined(SNOOP_RESID_H) && !defined(WriteSnoopNoAudio) && defined(__has_include)
#if __has_include("src/reSID/sid.h")
#define SNOOP_RESID_H "src/reSID/sid.h"
#endif
#endif
#if defined(SNOOP_RESID_H) && defined(WriteSnoopNoAudio)
#error "WriteSnoopNoAudio leaves out the audio path reSID feeds"
#endif
#ifdef SNOOP_RESID_H
#include SNOOP_RESID_H
#define WriteSnoopSidBase    0xD400
#define WriteSnoopSidRate    48000
reSID::SID *WriteSnoopSid = NULL;               // on the heap (RAM2): its filter tables are 16 KB
uint64_t WriteSnoopSidAt = 0;                   // C64 cycles emulated this run
DMAMEM short WriteSnoopSidBuf[256];
void (*WriteSnoopSidSink)(const short *Samples, int n) = NULL;   // a copy of the samples (the host test)

// The samples for the dongle.  reSID renders up to "now" on each loop pass, in bursts; the USB interrupt takes
// 48 every 1 ms frame once WriteSnoopSidMs are buffered (the latency, settable in the audio command).  The snoop
// timeline counts C64 cycles from the Teensy's cycle counter and the USB frames run on the same crystal, so the
// two rates are the same and nothing is resampled.  After a stall the ring trims back to the target (isoaudio.h).
#include "MinimalBoot/Common/USBHost_t36/isoaudio.h"
#define WriteSnoopSidRingSize 8192                // samples: 170 ms, 16 KB in RAM2
DMAMEM int16_t WriteSnoopSidRingBuf[WriteSnoopSidRingSize];
isoaudio_ring_t WriteSnoopSidRing;
bool WriteSnoopSidFeed = false;                   // audio mode 3: the samples go to the ring
// The ring's counts for this capture (0.9-sn12): underruns while a capture runs (the drain after it is not
// one), counted by the USB interrupt; the lowest fill since the last audio report; what STATUS already has.
volatile uint32_t WriteSnoopSidUnderruns = 0;
uint32_t WriteSnoopSidLowReport = 0xFFFFFFFFu;
uint32_t WriteSnoopSidSeenUnder = 0, WriteSnoopSidSeenTrim = 0;
// The dongle plays the SID on its own (0.9-sn14r): while a USB audio device is attached and no host capture runs,
// WriteSnoopAutoService runs a capture of $D400-$D41C with no channel, so the dongle plays whatever the C64's SID does
// with no computer involved.  A host's start takes over from it; when that run ends, the next check starts it again.
// Audio mode 0 or 1 switches it off (until mode 3 or a restart), mode 3 back on.
bool WriteSnoopAuto = true;

FLASHMEM void WriteSnoopSidCountsReset()
{
   WriteSnoopSidUnderruns = 0;
   WriteSnoopSidRing.trimmed = WriteSnoopSidRing.dropped = 0;
   WriteSnoopSidRing.low = WriteSnoopSidLowReport = 0xFFFFFFFFu;
   WriteSnoopSidSeenUnder = WriteSnoopSidSeenTrim = 0;
}

FLASHMEM void WriteSnoopSidClockTo(uint64_t Time)
{
   if (WriteSnoopSid == NULL || Time <= WriteSnoopSidAt) return;
   const uint64_t Span = Time - WriteSnoopSidAt;
   const uint32_t Start = WriteSnoopCycles();
   uint64_t Left = Span;
   while (Left)
   {
      reSID::cycle_count d = Left > 0x40000000u ? 0x40000000 : (reSID::cycle_count)Left;
      Left -= (uint64_t)d;
      while (d > 0)
      {
         const int n = WriteSnoopSid->clock(d, WriteSnoopSidBuf, (int)(sizeof WriteSnoopSidBuf / sizeof WriteSnoopSidBuf[0]));
         if (WriteSnoopSidSink && n > 0) WriteSnoopSidSink(WriteSnoopSidBuf, n);
         if (WriteSnoopSidFeed && n > 0) isoaudio_ring_put(&WriteSnoopSidRing, WriteSnoopSidBuf, (uint32_t)n);
      }
   }
   WriteSnoopState.emu_cyc += WriteSnoopCycles() - Start;
   WriteSnoopState.emu_c64 += (uint32_t)Span;
   WriteSnoopSidAt = Time;
}

FLASHMEM void WriteSnoopSidWrite(void *, uint64_t Time, uint16_t Address, uint8_t Data)
{
   if ((uint16_t)(Address - WriteSnoopSidBase) >= 0x20) return;
   WriteSnoopSidClockTo(Time);
   WriteSnoopSid->write(Address & 0x1F, Data);
}

FLASHMEM void WriteSnoopSidStart()
{
   if (WriteSnoopSid == NULL) WriteSnoopSid = new reSID::SID();
   WriteSnoopSid->set_chip_model(reSID::MOS6581);
   WriteSnoopSid->set_sampling_parameters(WriteSnoopPhi2Hz(), reSID::SAMPLE_FAST, WriteSnoopSidRate);
   WriteSnoopSid->reset();
   WriteSnoopSidAt = 0;
   WriteSnoopSidCountsReset();   // the dongle's counts are per capture
   WriteSnoopState.on_write = WriteSnoopSidWrite;
   WriteSnoopState.on_write_ctx = NULL;
}
#endif

// Send what the FIFO holds, never more than the channel takes without blocking
// (EthernetClient::write busy-waits for buffer space; USB serial waits for the host).
FLASHMEM void WriteSnoopSend(Stream *Out)
{
   while (snoop_out_avail(&WriteSnoopState))
   {
      int Room = Out->availableForWrite();
      if (Room <= 0) return;
      uint32_t n = snoop_out_take(&WriteSnoopState, WriteSnoopTxBuf, Room < (int)sizeof WriteSnoopTxBuf ? (uint32_t)Room : sizeof WriteSnoopTxBuf);
      Out->write(WriteSnoopTxBuf, n);
   }
}

// Give a stopped run's last frames (STATUS, BYE) to their channel, for up to TimeoutmS
FLASHMEM void WriteSnoopFlushTo(Stream *Out, uint32_t TimeoutmS)
{
   const uint32_t Start = millis();
   while (Out != NULL && snoop_out_avail(&WriteSnoopState) && millis() - Start < TimeoutmS) WriteSnoopSend(Out);
   WriteSnoopState.out_tail = WriteSnoopState.out_head;   // whatever is left (channel gone or too slow) is dropped
}

FLASHMEM bool WriteSnoopGetByte(uint8_t *b)
{
   uint32_t v;
   if (!GetUInt(&v, 1)) return false;   // GetUInt sends FailToken + "Timeout!" itself
   *b = (uint8_t)v;
   return true;
}

#ifndef WriteSnoopNoAudio
// The USB audio dongle on the host port (0.9-sn8, phase 2 step 3, docs/USB-AUDIO.md).  USBAudioOut (in
// MinimalBoot/Common/USBHost_t36, with isochronous OUT added to ehci.cpp) claims a USB Audio Class 1 device that takes 16-bit
// stereo at 48 kHz, and streams whatever WriteSnoopAudioFill gives it: 48 stereo frames (192 bytes) every 1 ms frame,
// asked for in the USBHS interrupt (below phi2's priority) a few frames ahead.  The source is silence, or the
// 1 kHz test tone, or (0.9-sn11, phase 2 step 4, an image with reSID) the SID emulator through WriteSnoopSidRing,
// switched by command 64 53 03.
#ifndef SNOOP_AUDIO_STUB   // tests/fw_host brings a stand-in
#include "MinimalBoot/Common/USBHost_t36/USBAudioOut.h"
#else
#include "MinimalBoot/Common/USBHost_t36/isoaudio.h"
#endif
#define WriteSnoopAudioRate  48000
#define WriteSnoopToneHz     1000
#define WriteSnoopToneAmp    8192     // -12 dBFS
isoaudio_tone_t WriteSnoopTone;
// The sample source: Frames stereo frames, 16-bit little endian, to Packet.  NULL: silence.  Runs in the USBHS
// interrupt, so it must not block; swap it by storing a new pointer (one aligned word).
typedef void (*WriteSnoopAudioSourceFn)(uint8_t *Packet, uint32_t Frames);
volatile WriteSnoopAudioSourceFn WriteSnoopAudioSource = NULL;

FLASHMEM void WriteSnoopToneSource(uint8_t *Packet, uint32_t Frames)
{
   isoaudio_tone_packet(&WriteSnoopTone, Packet, Frames);
}

#ifdef SNOOP_RESID_H
#define WriteSnoopSidDefaultMs 10
#define WriteSnoopSidMinMs     2
#define WriteSnoopSidMaxMs     60
uint8_t WriteSnoopSidMs = WriteSnoopSidDefaultMs;
FLASHMEM void WriteSnoopSidSource(uint8_t *Packet, uint32_t Frames)
{
   if (isoaudio_ring_packet(&WriteSnoopSidRing, Packet, Frames) && WriteSnoopState.running) WriteSnoopSidUnderruns++;
}

// From WriteSnoopService, before snoop_poll (which may send STATUS): what the dongle's buffer did since the last pass,
// into the STATUS fields (version 8).  Taking the lowest fill and starting it afresh can lose one packet's value
// if the interrupt comes in between: harmless for a minimum taken every pass.
FLASHMEM void WriteSnoopSidFold()
{
   if (WriteSnoopAudioSource != WriteSnoopSidSource) return;
   const uint32_t Low = WriteSnoopSidRing.low;
   WriteSnoopSidRing.low = 0xFFFFFFFFu;
   if (Low < WriteSnoopSidLowReport) WriteSnoopSidLowReport = Low;
   if (Low < WriteSnoopState.audio_low) WriteSnoopState.audio_low = (uint16_t)Low;
   const uint32_t U = WriteSnoopSidUnderruns, T = WriteSnoopSidRing.trimmed;
   WriteSnoopState.audio_under += U - WriteSnoopSidSeenUnder;
   WriteSnoopState.audio_trim += T - WriteSnoopSidSeenTrim;
   WriteSnoopSidSeenUnder = U;
   WriteSnoopSidSeenTrim = T;
}
#endif

FLASHMEM void WriteSnoopAudioFill(void *, uint8_t *Packet, uint32_t Len)
{
   const WriteSnoopAudioSourceFn Source = WriteSnoopAudioSource;
   if (Source) Source(Packet, Len / 4);
   else memset(Packet, 0, Len);
}

USBAudioOut WriteSnoopDongle(myusbHost, WriteSnoopAudioFill);   // a USBHost_t36 driver: waits for a device on the host port

// One line: the source, and what the dongle is doing.  The strings stay in flash (PSTR): RAM1 is scarce.
FLASHMEM const char *WriteSnoopAudioStep(uint8_t Step)
{
   switch (Step)
   {
   case 1: return PSTR("SET_INTERFACE");
   case 2: return PSTR("SET_CUR rate");
   case 3: return PSTR("GET_MIN volume");
   case 4: return PSTR("GET_MAX volume");
   case 5: return PSTR("SET_CUR volume");
   case 6: return PSTR("SET_CUR mute");
   default: return PSTR("?");
   }
}

// A USB Audio volume (1/256 dB) as dB with one decimal, to Out
FLASHMEM void WriteSnoopAudioDb(Stream *Out, int16_t V)
{
   const int32_t Tenths = ((int32_t)V * 10 + (V < 0 ? -128 : 128)) / 256;   // rounded half away from zero
   const int32_t A = Tenths < 0 ? -Tenths : Tenths;
   Out->printf(PSTR("%s%ld.%ld"), Tenths < 0 ? PSTR("-") : PSTR(""), (long)(A / 10), (long)(A % 10));
}

// samples at 48 kHz as ms with one decimal, to Out
FLASHMEM void WriteSnoopAudioMs(Stream *Out, uint32_t Samples)
{
   const uint32_t Tenths = (Samples * 10 + 24) / 48;
   Out->printf(PSTR("%lu.%lu"), (unsigned long)(Tenths / 10), (unsigned long)(Tenths % 10));
}

FLASHMEM void WriteSnoopAudioReport(Stream *Out)
{
   USBAudioOut::Info i;
   WriteSnoopDongle.info(&i);
#ifdef SNOOP_RESID_H
   if (WriteSnoopAudioSource == WriteSnoopSidSource)
      Out->printf(PSTR("Snoop audio: SID (reSID 6581), %u ms buffer%s; "), WriteSnoopSidMs,
                  WriteSnoopLocal ? PSTR(", playing on its own") : WriteSnoopState.running ? PSTR("") : PSTR(", no capture running"));
   else
#endif
   Out->printf(PSTR("Snoop audio: %s; "), WriteSnoopAudioSource == WriteSnoopToneSource ? PSTR("tone 1000 Hz") : PSTR("silence"));
   if (!i.attached)
   {
      Out->printf(PSTR("no USB audio device%s\n"),
                  i.last_reject == ISOAUDIO_NO_FORMAT ? PSTR(" (one was offered: no 16-bit stereo 48 kHz)") :
                  i.last_reject == ISOAUDIO_ASYNC ? PSTR(" (one was offered: asynchronous, not supported)") :
                  i.last_reject == ISOAUDIO_SMALL ? PSTR(" (one was offered: packets too small)") : PSTR(""));
      return;
   }
   Out->printf(PSTR("%04X:%04X interface %u alt %u ep %02X, %s; frames %lu, errors %lu, missed %lu"),
               i.vid, i.pid, i.iface, i.alt, i.ep,
               i.streaming ? PSTR("streaming") : i.step < 0 ? PSTR("failed") : PSTR("starting"),
               (unsigned long)i.iso.frames, (unsigned long)i.iso.errors, (unsigned long)i.iso.missed);
   if (i.streaming) Out->printf(PSTR(", uframe %lu, %lu bytes%s"), (unsigned long)i.iso.shift, (unsigned long)i.iso.len,
                                i.iso.running ? PSTR("") : PSTR(", stopped"));
   if (i.iso.errors) Out->printf(PSTR(" (last siTD status %02lX)"), (unsigned long)i.iso.status);
   if (i.fu)
   {
      Out->printf(PSTR("; volume "));
      WriteSnoopAudioDb(Out, i.volume);
      Out->printf(PSTR(" dB ("));
      WriteSnoopAudioDb(Out, i.vol_min);
      Out->printf(PSTR(".."));
      WriteSnoopAudioDb(Out, i.vol_max);
      Out->printf(PSTR(")%s"), i.unmuted ? PSTR(", unmuted") : PSTR(""));
   }
   else Out->printf(PSTR("; no feature unit"));
   if (i.failed_step) Out->printf(PSTR("; %s failed"), WriteSnoopAudioStep(i.failed_step));
#ifdef SNOOP_RESID_H
   if (WriteSnoopAudioSource == WriteSnoopSidSource)
   {  // the ring: buffered now, the lowest since the last report (at a packet); this capture's underruns, trimmed, dropped
      const uint32_t RingLow = WriteSnoopSidRing.low;
      const uint32_t Low = RingLow < WriteSnoopSidLowReport ? RingLow : WriteSnoopSidLowReport;
      WriteSnoopSidRing.low = WriteSnoopSidLowReport = 0xFFFFFFFFu;
      Out->printf(PSTR("; SID buffered "));
      WriteSnoopAudioMs(Out, isoaudio_ring_fill(&WriteSnoopSidRing));
      Out->printf(PSTR(" ms, lowest "));
      if (Low == 0xFFFFFFFFu) Out->printf(PSTR("-"));
      else WriteSnoopAudioMs(Out, Low);
      Out->printf(PSTR(" ms, underruns %lu, trimmed "), (unsigned long)WriteSnoopSidUnderruns);
      WriteSnoopAudioMs(Out, WriteSnoopSidRing.trimmed);
      Out->printf(PSTR(" ms, dropped "));
      WriteSnoopAudioMs(Out, WriteSnoopSidRing.dropped);
      Out->printf(PSTR(" ms"));
   }
#endif
   Out->printf(PSTR("\n"));
}

#ifdef SNOOP_RESID_H
// The dongle's source to the SID emulator with Ms of buffer (clamped).  The ring starts again on a change.
FLASHMEM void WriteSnoopAudioSid(uint8_t Ms)
{
   if (Ms == 0) Ms = WriteSnoopSidDefaultMs;
   if (Ms < WriteSnoopSidMinMs) Ms = WriteSnoopSidMinMs;
   if (Ms > WriteSnoopSidMaxMs) Ms = WriteSnoopSidMaxMs;
   if (WriteSnoopAudioSource == WriteSnoopSidSource && Ms == WriteSnoopSidMs) return;
   WriteSnoopAudioSource = NULL;
   const uint32_t Target = (uint32_t)Ms * (WriteSnoopAudioRate / 1000);
   isoaudio_ring_init(&WriteSnoopSidRing, WriteSnoopSidRingBuf, WriteSnoopSidRingSize, Target,
                      Target + (Target > 960 ? Target : 960));   // trim above target + max(target, 20 ms)
   WriteSnoopSidCountsReset();
   WriteSnoopSidMs = Ms;
   WriteSnoopSidFeed = true;
   SNOOP_BARRIER();
   WriteSnoopAudioSource = WriteSnoopSidSource;
}
#endif

// 64 53 03 mode: 0 silence, 1 the test tone, 2 only report, 3 ms: the SID emulator with ms of buffer (0 = 10),
// 4 uframe frames: the USB timing test (below).
// The USB interrupt cannot be inside a source while this runs (it preempts the loop, not the other way round),
// so each source is set up while the pointer is elsewhere and switched in with one store.
FLASHMEM void WriteSnoopAudioCommand()
{
   uint8_t Mode, Ms = 0, Frames = 0;
   if (!WriteSnoopGetByte(&Mode)) return;
   if (Mode == 3 && !WriteSnoopGetByte(&Ms)) return;
   if (Mode == 4 && (!WriteSnoopGetByte(&Ms) || !WriteSnoopGetByte(&Frames))) return;
   if (Mode > 4)
   {
      SendU16(FailToken);
      CmdChannel->printf(PSTR("Snoop audio: mode 0 silence, 1 tone, 2 report, 3 SID, 4 USB timing\n"));
      return;
   }
   if (Mode == 4)
   {  // 64 53 03 04 uframe frames: the hub test (0.9-sn15): start-splits from microframe uframe (FF: the default),
      // packets of `frames` stereo frames (0: 48); the stream restarts with them, and keeps them until changed or a restart
      if (!usbhost_iso_out_tune(Ms == 0xFF ? -1 : (int32_t)Ms, (uint32_t)Frames * 4))
      {
         SendU16(FailToken);
         CmdChannel->printf(PSTR("Snoop audio: USB timing refused (uframe 0-5 or FF, frames 0-64, both splits before uframe 6)\n"));
         return;
      }
      SendU16(AckToken);
      WriteSnoopAudioReport(CmdChannel);
      return;
   }
#ifndef SNOOP_RESID_H
   if (Mode == 3)
   {
      SendU16(FailToken);
      CmdChannel->printf(PSTR("Snoop audio: no SID emulator in this build (an -snNr image has reSID)\n"));
      return;
   }
#else
   if (Mode == 3)
   {
      WriteSnoopAudioSid(Ms);
      WriteSnoopAuto = true;
   }
   if (Mode == 0 || Mode == 1) WriteSnoopSidFeed = WriteSnoopAuto = false;   // the dongle's own capture stops on the next check
#endif
   if (Mode == 0) WriteSnoopAudioSource = NULL;
   if (Mode == 1 && WriteSnoopAudioSource != WriteSnoopToneSource)
   {
      WriteSnoopAudioSource = NULL;
      isoaudio_tone_init(&WriteSnoopTone, WriteSnoopToneHz, WriteSnoopAudioRate, WriteSnoopToneAmp);
      SNOOP_BARRIER();   // the tone is ready before the interrupt can see the pointer
      WriteSnoopAudioSource = WriteSnoopToneSource;
   }
   SendU16(AckToken);
   WriteSnoopAudioReport(CmdChannel);
}
#endif // WriteSnoopNoAudio

// 0x64 0x53, then: 0 stop | 1 start n {first lo,hi, last lo,hi}*n gap flags | 2 status | 3 audio mode
FLASHMEM void WriteSnoopCommand()
{
   WriteSnoopSetup();
   uint8_t Op;
   if (!WriteSnoopGetByte(&Op)) return;

   if (Op == 0)
   {
      SendU16(AckToken);
      if (WriteSnoopState.running)
      {
         snoop_stop(&WriteSnoopState, SNOOP_BYE_STOPPED, micros(), ARM_DWT_CYCCNT);
         WriteSnoopFlushTo(WriteSnoopOut, 200);
      }
      WriteSnoopOut = NULL;
      WriteSnoopLocal = false;
      return;
   }
   if (Op == 2)
   {
      SendU16(AckToken);
      if (WriteSnoopState.running) snoop_status(&WriteSnoopState);
      return;
   }
#ifndef WriteSnoopNoAudio
   if (Op == 3)
   {
      WriteSnoopAudioCommand();
      return;
   }
#endif
   if (Op != 1)
   {
      SendU16(FailToken);
      CmdChannel->println("Snoop: unknown op");
      return;
   }

   uint8_t N, Gap, Flags, b[4];
   if (!WriteSnoopGetByte(&N)) return;
   if (N == 0 || N > SNOOP_MAX_RANGES)
   {
      SendU16(FailToken);
      CmdChannel->printf("Snoop: 1-%d ranges\n", SNOOP_MAX_RANGES);
      return;
   }
   snoop_range_t Ranges[SNOOP_MAX_RANGES];
   for (uint8_t i = 0; i < N; i++)
   {
      for (uint8_t k = 0; k < 4; k++) if (!WriteSnoopGetByte(&b[k])) return;
      Ranges[i].first = (uint16_t)(b[0] | b[1] << 8);
      Ranges[i].last  = (uint16_t)(b[2] | b[3] << 8);
   }
   if (!WriteSnoopGetByte(&Gap) || !WriteSnoopGetByte(&Flags)) return;   // Flags: send interval in ms, 0 = the channel's default

   int Res = snoop_check(Ranges, N);   // before anything stops: a refused start leaves a running capture alone
   if (Res == 0)
   {
      if (WriteSnoopState.running && WriteSnoopOut != CmdChannel)
      {  // a start from another channel: the old one gets its BYE first
         snoop_stop(&WriteSnoopState, SNOOP_BYE_REPLACED, micros(), ARM_DWT_CYCCNT);
         WriteSnoopFlushTo(WriteSnoopOut, 200);
      }
      Res = snoop_start(&WriteSnoopState, Ranges, N, Gap, WriteSnoopPhi2Hz(), F_CPU_ACTUAL, micros(), ARM_DWT_CYCCNT);
   }
   if (Res != 0)
   {
      SendU16(FailToken);
      if (Res == -2) CmdChannel->println("Snoop: range first > last");
      else if (Res == -3) CmdChannel->printf("Snoop: more than %d pages (256-byte) watched\n", SNOOP_POOL_PAGES);
      else CmdChannel->println("Snoop: bad ranges");
      return;
   }
   SendU16(AckToken);     // before HELLO, which the next WriteSnoopService() sends
   WriteSnoopOut = CmdChannel;
   WriteSnoopLocal = false;    // a host's run replaces the dongle's own
   // Only a host that raised DTR can be seen closing the port (pyserial raises it; some
   // serial libraries leave it down by default, and then the run goes on until stopped).
   WriteSnoopDtrAtStart = (WriteSnoopOut == (Stream *)&Serial) && Serial.dtr();
   WriteSnoopSendEveryMs = Flags ? Flags : (WriteSnoopOut == (Stream *)&Serial ? WriteSnoopUsbDefaultMs : WriteSnoopTcpMaxMs);
#ifdef FeatTCPListen
   WriteSnoopNagle = !Flags && (WriteSnoopOut == (Stream *)&tcpClient || WriteSnoopOut == (Stream *)&WriteSnoopClient);
#endif
   WriteSnoopLastSendMs = millis();
   WriteSnoopLastProbeMs = WriteSnoopLastSendMs - WriteSnoopProbeEveryMs;   // the first probe on the next pass
#ifdef SNOOP_RESID_H
   WriteSnoopSidStart();
#endif
}

#ifdef SNOOP_RESID_H
// The dongle's own capture (see WriteSnoopAuto): every WriteSnoopAutoEveryMs, start it when a USB audio device is attached
// and nothing else captures, stop it when the device goes (or WriteSnoopAuto is switched off).  Restarted when the
// video standard changes under it (PAL/NTSC, rechecked by loop()), so reSID runs on the right clock.
#define WriteSnoopAutoEveryMs 250
uint32_t WriteSnoopAutoLastMs = 0;
FLASHMEM void WriteSnoopAutoService()
{
   const uint32_t Now = millis();
   if (Now - WriteSnoopAutoLastMs < WriteSnoopAutoEveryMs) return;
   WriteSnoopAutoLastMs = Now;
   USBAudioOut::Info i;
   WriteSnoopDongle.info(&i);
   const bool Want = WriteSnoopAuto && i.attached;
   if (WriteSnoopLocal && (!Want || WriteSnoopState.phi2_hz != WriteSnoopPhi2Hz()))
   {
      snoop_stop(&WriteSnoopState, SNOOP_BYE_CHANNEL, micros(), ARM_DWT_CYCCNT);
      WriteSnoopFlushTo(NULL, 0);
      WriteSnoopLocal = false;
      if (!Want && WriteSnoopAudioSource == WriteSnoopSidSource)
      {  // unplugged: silence until the next start, which sets the ring up afresh (mode 0/1 chose their own source)
         WriteSnoopAudioSource = NULL;
         WriteSnoopSidFeed = false;
      }
   }
   if (!Want || WriteSnoopState.running) return;
   WriteSnoopSetup();
   const snoop_range_t Sid = {WriteSnoopSidBase, WriteSnoopSidBase + 0x1C};   // as trsid.py asks
   if (snoop_start(&WriteSnoopState, &Sid, 1, 0, WriteSnoopPhi2Hz(), F_CPU_ACTUAL, micros(), ARM_DWT_CYCCNT) != 0) return;
   WriteSnoopLocal = true;
   WriteSnoopSidStart();
   WriteSnoopAudioSid(WriteSnoopSidMs);
}
#endif

#ifdef FeatTCPListen
// The data port: accept a client, run the commands it sends (the same 0x64 0x53 ... as on 2112), drop it when
// it goes.  CmdChannel points at it while a command runs, so WriteSnoopCommand() reads and answers there.
FLASHMEM void WriteSnoopDataPortService()
{
   if (!NetListenEnable) return;   // Ethernet not up (the TeensyROM's own port is not listening either)
   if (!WriteSnoopClient) WriteSnoopClient = WriteSnoopServer.available();
   if (!WriteSnoopClient) return;
   if (!WriteSnoopClient.connected())
   {
      if (WriteSnoopOut == (Stream *)&WriteSnoopClient)
      {
         snoop_stop(&WriteSnoopState, SNOOP_BYE_CHANNEL, micros(), ARM_DWT_CYCCNT);
         WriteSnoopFlushTo(NULL, 0);
         WriteSnoopOut = NULL;
      }
      WriteSnoopClient.stop();
      return;
   }
   while (WriteSnoopClient.available())
   {
      if (WriteSnoopClient.peek() != 0x64) { WriteSnoopClient.read(); continue; }   // anything but a command lead is ignored
      if (WriteSnoopClient.available() < 2) break;            // the token byte on a later pass (GetUInt waits for the rest)
      WriteSnoopClient.read();
      Stream *Was = CmdChannel;
      CmdChannel = &WriteSnoopClient;
      if (WriteSnoopClient.read() == (WriteSnoopToken & 0xFF)) WriteSnoopCommand();
      else
      {
         SendU16(FailToken);
         CmdChannel->println("Snoop data port: only the snoop command (0x64 0x53)");
      }
      CmdChannel = Was;
   }
}
#endif

// From loop(), every pass.
FLASHMEM void WriteSnoopService()
{
#ifdef FeatTCPListen
   WriteSnoopDataPortService();
#endif
#ifdef SNOOP_RESID_H
   WriteSnoopAutoService();
#endif
   if (!WriteSnoopReady || (WriteSnoopOut == NULL && !WriteSnoopLocal)) return;
#ifdef FeatTCPListen
   if ((WriteSnoopOut == (Stream *)&tcpClient && !tcpClient.connected()) ||
       (WriteSnoopOut == (Stream *)&WriteSnoopClient && !WriteSnoopClient.connected()))
   {
      snoop_stop(&WriteSnoopState, SNOOP_BYE_CHANNEL, micros(), ARM_DWT_CYCCNT);
      WriteSnoopFlushTo(NULL, 0);
      WriteSnoopOut = NULL;
      return;
   }
#endif
   if (WriteSnoopOut == (Stream *)&Serial && WriteSnoopDtrAtStart && !Serial.dtr())
   {  // the host closed the port: nobody is reading
      snoop_stop(&WriteSnoopState, SNOOP_BYE_CHANNEL, micros(), ARM_DWT_CYCCNT);
      WriteSnoopFlushTo(NULL, 0);
      WriteSnoopOut = NULL;
      return;
   }
#ifdef SNOOP_RESID_H
   WriteSnoopSidFold();
#endif
   snoop_poll(&WriteSnoopState, micros(), ARM_DWT_CYCCNT);
#ifdef SNOOP_RESID_H
   WriteSnoopSidClockTo(WriteSnoopState.c64_time);
#endif
   if (WriteSnoopLocal)
   {  // nobody reads the dongle's own run: its frames are dropped, and the CPU probe would only stall the loop
      WriteSnoopState.out_tail = WriteSnoopState.out_head;
      return;
   }
   const uint32_t Now = millis();
   if (Now - WriteSnoopLastProbeMs >= WriteSnoopProbeEveryMs)
   {
      WriteSnoopLastProbeMs = Now;
      snoop_cpu_probe(&WriteSnoopState, WriteSnoopReadCycles, (uint32_t)((uint64_t)F_CPU_ACTUAL * WriteSnoopProbeUs / 1000000u));
   }
   const uint32_t Avail = snoop_out_avail(&WriteSnoopState);
   bool Due = Avail && (Avail >= WriteSnoopBatchBytes || Now - WriteSnoopLastSendMs >= WriteSnoopSendEveryMs);
#ifdef FeatTCPListen
   if (Avail && !Due && WriteSnoopNagle) Due = WriteSnoopOut->availableForWrite() >= FNET_SOCKET_DEFAULT_SIZE;   // nothing in flight
#endif
   if (Due)
   {
      WriteSnoopSend(WriteSnoopOut);
      WriteSnoopLastSendMs = Now;
   }
}

#endif
