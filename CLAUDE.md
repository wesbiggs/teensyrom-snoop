# CLAUDE.md — teensyrom-snoop

Capture C64 bus writes to chosen addresses in the TeensyROM+ phi2 ISR and stream them (COBS + CRC-16
frames, exact cycle times) over USB serial / TCP; `host/trsid.py` plays SID writes through reSIDfp.
Read `README.md` (status table, decisions) and `docs/PROTOCOL.md` first; `docs/USB-AUDIO.md` is phase 2 (emulator on the Teensy, USB audio dongle on the host port).

## Rules
* `core/` is C99 and must stay C++-clean (the firmware compiles it as C++). Every function is `SNOOP_COLD`
  (FLASHMEM on the Teensy: code defaults to RAM1 there, which is scarce). Only `snoop_isr_match` /
  `snoop_isr_store` (inline) and `WriteSnoopTap` run in the ISR (never add anything to upstream's `DMATransferISR`: sn17/18); `snoop_hot_t` must stay in DTCM.
  Keep `SNOOP_BARRIER()` around the ring's head/tail updates (GCC moved the entry stores past head without it).
* Keep the ISR hook a single byte-load test. After any change near it, check the `isrPHI2` prologue:
  `tools/armcheck/build.sh` prints the saved registers (stock: `{r4-r9, sl, fp, lr}`), CI prints the
  Teensyduino build's disassembly. In teensyrom-vdrive one extra test in the snoop path made GCC save six
  registers on every cycle and corrupted bus reads.
* After changing `core/` or `firmware/`, run `tools/make_tr_patch.py <TeensyROM checkout at firmware/UPSTREAM>`
  and commit the patch; CI fails when it is stale. Keep the hunks off the lines teensyrom-vdrive's patch edits
  (now `wesbiggs/teensyrom-tdrive`, pinned to its own TeensyROM commit: both must apply in either order there; check with `git apply` on a `git archive` tree).
* In `.ino` files never write `(SomeFunction)` or `&SomeFunction` on a line that declares something, comments
  included: Arduino's prototype generator takes it for a function pointer and inserts every prototype above that line,
  ahead of the includes (sn14r: "variable or field 'SetMenu' declared void" in Teensy.ino; host tests don't see it).
* **Version stamp:** `tools/stamp_version.py <tree>` (after the patches) makes TRVersion `<base>-sn<firmware/SNREV>`,
  shown at the top of the TR menu. **Bump `firmware/SNREV` on any commit that changes firmware behaviour** (`core/`,
  `firmware/`, the patch edits). Keep the stamp out of the patch: teensyrom-vdrive's patch edits the same line.
* The USB audio driver (phase 2 step 3) lives in `firmware/usbhost/`: `make_tr_patch.py` copies `USBAudioOut.{h,cpp}`,
  `isochronous.h`, `isoaudio.{h,c}` to the tree's `MinimalBoot/Common/USBHost_t36/` (wrappers for the .cpp/.c in `src/USBHost_t36/`) and appends `ehci_iso.inc` to `ehci.cpp` (plus the
  include, the refill call in `isr()` and the siTD skip in `add_qh_to_periodic_schedule`). The USBHS interrupt keeps its
  default priority (below phi2); mask only `IRQ_USBHS`, never all interrupts. siTDs stay in DTCM (the QH code writes
  their link word); packet buffers are RAM2 and must be flushed. `isoaudio.c` is portable C (host-tested via ctypes).
* Protocol changes: bump `SNOOP_PROTO_VERSION` and `PROTO_VERSION` in `host/snoopproto.py`, update docs/PROTOCOL.md
  and both the C encoder and the Python encoder (tests use the Python one to build streams).
* No Commodore ROM bytes and no SID tunes in the repo: tests read the TeensyROM checkout's bundled tunes (`TEENSYROM=`).
* **No reSID in the repo** (GPL-2.0+; owner's decision): `tools/fetch_resid.py` fetches 0.16 at a pinned commit into a
  tree's `Source/Teensy/src/reSID/` (or `build/resid` for tests); the glue builds the emulator in only when it finds it
  (`__has_include`), and the stamp becomes `-snNr`. The plain patch and image stay MIT and reSID-free.

## Commands
* `make test` — core via ctypes, C++ syntax check, firmware glue against host stubs, the player, real tunes end to end
  (the last two skip without `pip install pyresidfp numpy py65` / a TeensyROM checkout, default `../3p/TeensyROM`).
* `make resid` then `make test-sid` (part of `make test` once fetched) — the glue's SID emulator against reSID driven
  directly; equality needs the same `clock()` split points (reSID's filter integrates in steps of up to 8 cycles).
* `make demo` — WAVs of bundled tunes in `build/demo/` (capture -> wire -> reSIDfp, no hardware).
* `make build/libsnoop.so` before running `tests/test_core.py` alone (ctypes loads it); `make test-audio` for `tests/test_usbaudio.py`.
* `tools/armcheck/build.sh <3p> <TeensyROM> <name> [patches]` — ARM compile + isrPHI2 saved registers.
* `tools/resid_dac_calibration.py [--model 6581] [--key KEY]` — c64cast's `$D418` DAC table computed from reSID
  (`build/resid`), written to c64cast's calibration dir; `make test-dac` (`C64CAST=<checkout>` compares the fold with
  c64cast's). The owner's C64 has no real SID, so a reSID table is the right one there; host only, no SNREV change.

## Status
Builds with Teensyduino 1.61 in CI (the `firmware` job uploads the `.hex`; pjrc.com is not reachable from the cloud
container, so build there or with `tools/armcheck`). Upstream base `6ea54544` (0.9.1, main on 2026-12-17; from sn21, was `3f55a87b` from sn13, `6518b966` before). Upstream's own debug
tap (`DbgSnoopTap`, off by default) uses `SnoopHot`/`SnoopTap`/`Snoop*`: ours are `WriteSnoop*` (from sn16) so both build together.
0.9.0.1-sn13r: the rebase onto `3f55a87b` (USBHost_t36 moved to `MinimalBoot/Common/`), built locally, not yet on hardware.
**0.9-sn1 works on hardware** (owner, TCP and USB serial), but USB serial glitched cartridge games: every USB
transfer in the Teensy core runs with all interrupts off. 0.9-sn2 batches USB sends (20 ms): Ms. Pac-Man still
misbehaves on USB (owner), cause not settled. 0.9-sn3: Nagle batching on TCP, late phi2 interrupts counted (STATUS v3,
`trsid.py --isr`) to find out. sn3 on hardware: TCP much improved (Nagle stays); Ms. Pac-Man on USB still crashes, with
no missed cycles and only 12 >250 ns late interrupts in 16 s (8 in the crash second): the USB data path is not clearly
the cause. **Settled (owner): any USB write from the TeensyROM does it, stock firmware too** (pings over USB crash
Ms. Pac-Man; a merely open port does not): `schedule_transfer()` in the Teensy core's `usb.c` runs with all interrupts
off. `tools/teensy_core_usb_basepri.py` (BASEPRI 32 there, the phi2 interrupt at 16 keeps running) **on hardware (owner,
2026-11-03): no interrupt >250 ns late on USB any more** (only more small lateness: ~800/s against TCP's 300-400), and
Ms. Pac-Man lasts a minute to several minutes instead of crashing at once, **but still crashes**: not explained by late
interrupts. `--send-ms 5` and `200` changed neither the counts nor clearly the crash time. Next: ~10-minute runs with no
capture and over TCP (TCP runs so far were ~16 s); if only USB crashes, suspect ground/power from the Mac (powered hub or
USB isolator). Keep USB writes few and large.
Host only (no SNREV change): `trsid.py` live latency is automatic by default (`LivePlayer`: 99th percentile of frame
arrival delay over 6 s + 10 ms, 15-500 ms, slewed), FIFO 30 ms, `sounddevice` low latency. The old fixed 250 ms on TCP
was the lag the owner heard. Not yet on hardware.
0.9-sn4: snoop's own TCP data port 2113 (`WriteSnoopDataPortService`; the clients try it first, then 2112); host-tested, not
on hardware. 0.9-sn5: that port is 6581 instead of 2113 (sn4 firmware: the clients fall back to 2112). NativeEthernet's `EthernetServer::available()` blocks up to 10 s for a new client's first bytes.
0.9-sn6 (phase 2 step 1): the main-loop CPU probe (`snoop_cpu_probe`, 1 ms every 100 ms while a capture runs, STATUS v4,
`trsid.py --isr` prints `CPU free`). It touches no ISR code. On hardware (owner, menu idle, TCP): 60.9% free, longest
interruption 41 us with no late phi2 (a lower-priority interrupt); Ms. Pac-Man running: 43.3% free. At 816 MHz that is
~497 / ~353 M cycles/s. Step 1 done.
Host only: the live player's drift correction drops/repeats up to 4 samples per callback (was 1): at 1 it removed
3.9 ms/s while the automatic latency came down at 10 ms/s, and the excess sat in the FIFO as unreported delay (the
owner's run dropped on nearly every callback for 50 s). Rerun (owner): latency steady at 60 ms, yet dropped 20888 / repeated 1974 /
8 underruns in 58 s. Not a clock: `trsid.py` now prints both at the end, and they were fine (TeensyROM +117 ppm,
sound card 47946/s; HELLO says cpu 816 MHz, phi2 NTSC). The cause: HELLO's emulator reset (1.2 s warm-up, ~0.36 s
on the Mac) ran before C64 time 0 was marked, and that backlog was rendered into the 30 ms FIFO at once: ~360 ms of
unreported delay, dropped over the next ~25 s. That fix was not enough on hardware (15562 drops in 33 s): trsid.py
also built the renderer (the same warm-up) after the start command, so HELLO waited in `rest`. Now trsid.py builds
the player and starts the sound card before the start command, and a forward jump of "now" by more than 4 FIFOs while
playing is skipped, not queued. `--isr` lines show the FIFO and the drops/repeats of each second. On hardware (owner,
menu idle, 23 s): dropped 966, repeated 777, 1 underrun, FIFO 34 ms at the end: fixed; what is left is the "now"
estimate's jitter with one STATUS a second. The "sound card took N samples/s" line is too coarse (47881/s would have
meant ~2700 net drops; there were ~190): it counts from the first callback, during PortAudio's start-up fill. With Ms. Pac-Man (TCP, 42 s): 113 underruns, latency raised to
103 ms: the automatic latency rose at 50 ms/s and repeats add only 15.6 ms/s, so the FIFO ran dry (reproduced in a
simulation: 16 underruns, 0 at 12 ms/s). AUTO_UP is now 12 ms/s. Not yet on hardware.
0.9-sn7 (phase 2 step 2): `snoop_t.on_write` hands each captured write with its exact C64 time to a consumer; with
reSID in the tree (0.9-sn7r) the glue runs one 6581 (48 kHz, SAMPLE_FAST, output discarded) and STATUS v5 reports
its cost (`emu_cyc` for `emu_c64`; `trsid.py --isr` prints "reSID N% of the time"). On hardware (owner, 2026-11-08,
Ms. Pac-Man, TCP): reSID 26.0% of the time, CPU free 48.7%, no late phi2; the player had 0 underruns (AUTO_UP 12 ms/s
confirmed). Step 2 done; next is step 3, the USB audio host driver.
0.9-sn8 (phase 2 step 3): isochronous OUT (siTDs) in the bundled USBHost_t36, the `USBAudioOut` UAC1 driver (16-bit stereo
48 kHz, the owner's AB13X dongle `0020:0b21`), and command `64 53 03 mode` (protocol 6; 0 silence, 1 a 1 kHz tone,
2 report; answered with Ack and a text line; `trsnoop.py --tone on|off|status`). The source is `WriteSnoopAudioSource`
(192 bytes a frame from the USBHS interrupt): step 4 points it at reSID. Host-tested, compiles for the M7 (also with
vdrive, both orders; `isrPHI2`/`WriteSnoopTap` identical to sn7) and builds in CI with Teensyduino 1.61: main image RAM1 free for
locals 73276 (sn7: 74876). **Not yet on hardware**: the owner's
checklist is in docs/USB-AUDIO.md ("Trying it on hardware"). Open risks: the embedded TT running siTDs, UPI for siTD IOC.
sn8 on hardware (owner, 2026-11-09): the dongle was claimed and streamed (frames ~1000/s, errors 0, missed 0, 0 dB,
unmuted) but was silent. 0.9-sn9: `SET_CUR` of the rate always (sn8 skipped it with one rate listed; a refusal is only
noted), volumes reported in dB. **sn9 on hardware (owner): the tone plays** with the dongle on the host port; with Ms. Pac-Man (179 s, TCP): no
phi2 >250 ns late, no crash, audio errors/missed 0, CPU free 42.1% (sn6 43.3%); player latency 299 ms was the WiFi; through a
USB 2.0 hub (FE1.1s, single TT) streaming, no errors, silent: parked (suspect the 188+4 split or the start microframe).
**The TR menu's firmware update faults with the dongle plugged in** (`FXUtil.cpp` leaves `IRQ_USBHS` on; the fill code
is in flash): sn8 to sn9 left only MinimalBoot (Teensy Loader recovered it). Unplug and replug passes: step 3 done.
0.9-sn10: the patch masks `IRQ_USBHS` in `Flash/FXUtil.cpp` before `flash_move` (the running image does the copy, so it
protects updates made from sn10 on). On hardware (owner): sn10 updated to itself with the tone on: works.
0.9-sn11r (phase 2 step 4, protocol 7): audio mode `64 53 03 03 ms` puts reSID's samples in `WriteSnoopSidRing` (isoaudio ring,
8192 samples in RAM2, target `ms` (10), trim above target + max(target, 20 ms), hold the last sample on underrun); the
USB interrupt takes 48 a frame. Plays only while a capture runs (`trsid.py --dongle`). Host-tested (packets equal reSID's
output); the r image built locally with Teensyduino 1.61 (RAM1 free 69116, isrPHI2 saves unchanged). **On hardware
(owner, 2026-11-10, Ms. Pac-Man, 159 s): sounds great**, no late phi2, no crash, reSID 28%, USB errors/missed 0;
`underruns 3, trimmed 138 ms` cumulative since mode 3 (several runs; ~50 ms loop stalls, not audible). Step 4 done.
0.9-sn12r (protocol 8): the ring's counts per capture (the drain after a stop is not an underrun:
`isoaudio_ring_packet` returns 1 on underrun, the glue counts it while `WriteSnoopState.running`), folded into STATUS
`audio_low/under/trim` each loop pass (`WriteSnoopSidFold`); `trsid.py --isr` prints them each second. On hardware (owner):
the stalls come with the .crt starting or during play, not the status queries; accepted as they are.
0.9.0.1-sn14r: the dongle plays on its own (`WriteSnoopAutoService`, `WriteSnoopLocal`): while a USB audio device is attached and no
host capture runs, a channel-less capture of `$D400-$D41C` feeds reSID to it; a host's start takes over, unplugging stops it,
audio mode 0/1 switches it off until mode 3 (owner's request: no computer needed). **On hardware (owner, 2026-11-30): works.**
0.9.0.1-sn15r (protocol 9): through the owner's FE1.1s hub, a 192-byte packet (two start-splits) starting in microframe 0
is lost; microframes 1-4 play (owner, with the new test command `64 53 03 04 uframe frames`, `trsnoop.py --usb-timing`).
The driver now starts at microframe 1. **On hardware (owner, 2026-11-30): works through the hub and directly.**
0.9.0.1-sn17r: the capture includes the TeensyROM's own DMA writes (`WriteC64Mem`/`WriteC64Spans`): upstream's
`isrPHI2` hands a running transfer to `DMATransferISR` and returns before the tap, so c64cast's Mahoney SID setup
(written by DMA) never reached reSID and `tools/resid_dac_calibration.py`'s table played worse than c64cast's
default (owner, 2026-12-01). The patch now has `DMATransferISR` call `WriteSnoopDmaTap` after each byte it wrote
(the stamp is `DMAByte`'s `StartCycCnt`). Protocol unchanged. Not covered: the REU's own DMA.
**sn17r on hardware (owner): crashed/corrupted the C64 side.** The call came right after `DMAByte`, which returns
only ~100 ns before phi2 falls (NTSC: re-latch at 430 ns + data hold 424 ns); running past the edge made the next
byte's falling-edge latch, and so its R/W, address and data drive, late. It also ran on every DMA write, captured
or not. 0.9.0.1-sn18r: the byte is passed one cycle late, after phi2 falls and before `DMAByte`, inside its
`nS_DMABAWait` (200 ns); after `DMAByte` only `SnoopAt = StartCycCnt` (a DTCM load) and a register move remain
(11 instructions to the falling-edge poll, upstream 9); the last byte goes after the loop. **sn18r on hardware (owner):
still crashed, even c64cast's `example:hello` (no SID writes at all).** Bisected with two test images: `sn16x` (sn16's
code built the same way) and `sn18d` (sn18 exactly, hook compiled in, never called: same RAM1 addresses) both fine,
so the calls themselves broke DMA, though each matched nothing and fit in the 200 ns on paper. **Put nothing in
`DMATransferISR`.** 0.9.0.1-sn19r: the main loop reports each completed write transfer (`FinishDMA`, and
`WriteC64Spans`' locked slices) to `WriteSnoopDmaWrote` (flash); `snoop_side_write` queues the watched bytes (256)
and `snoop_poll` merges them by stamp. `isrPHI2`, `DMAByte`, `DMATransferISR` and `WriteSnoopTap` are
instruction-for-instruction sn16's (GCC reorders RAM1 functions on any change; sn18d shows that is harmless).
**sn19r on hardware (owner): no crash, but c64cast's bitmap+DAC video audio went "robot" (modem-like) for stretches,
while c64cast's tempo follow retuned (s 1.0 -> 0.984: its NMI sample drain slowed).** Suspected: the report after each
locked slice of `WriteC64Spans` (flash code) delayed the main loop's re-arm past the next NMI sample store (~125 us at
8 kHz), so slices started unlocked and halted the NMI. 0.9.0.1-sn20r reports a locked `WriteC64Spans` once, after its
last slice (one stamp for all of it). **Keep thread-mode work out of the locked slice loop too.** **sn20r on hardware
(owner, 2026-12-01): no robot audio, no retunes**; c64cast engaged the Mahoney 8-bit setup with the reSID table, and it
sounds little different from the 4-bit DAC: reSID 0.16's 6581 ladder gives only 58 distinct levels (4.58 effective bits).
`tools/armcheck` unpacks under this repo's `build/`: the tree needs a repository of its own or `git apply` skips every
file silently (fixed in sn3; it now fails when the patches change nothing). Its results before that were for stock trees.
0.9.1-sn21r: the rebase onto `6ea54544` (0.9.1). Every anchor of `make_tr_patch.py` still matched; only hunk offsets moved.
Upstream reworked `isrPHI2`: `nS_RWnReady` 143 -> 135 so the code between the address read and the select read (GPIO6 ->
GPIO9, ~34 ns, now a precomputed `PLApropCyc` loop) has 43 ns before `nS_PLAprop`. Our tap's test sits in that stretch (as
before): armcheck (GCC 13) shows +3 instructions on a read cycle, ~+8 on an unwatched write, the prologue unchanged
(stock and snoop both `{r4-r9, sl, fp, lr}`). Upstream also added `fBusSnoopLate` (after the handlers; c64cast's
`SampleStoreWatch` moved there from `fBusSnoop`) and bulk USB reads for DMA writes; `FinishDMA`/`WriteC64Spans` are
still the only completed-write paths. Host-tested, armcheck-compiled; not yet on hardware.
