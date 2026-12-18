# teensyrom-snoop

Capture C64 bus writes to chosen addresses with a TeensyROM+ and stream them to a computer over USB
serial or TCP, each with its exact C64 cycle.

The first use is the SID: watch `$D400-$D41C`, and `host/trsid.py` plays the register writes
through reSIDfp. You hear what the C64 is playing on a C64 with no SID chip at all, or record it to WAV.
Nothing in the firmware is SID-specific: any 1-16 address ranges (up to 16 distinct 256-byte
pages) can be watched, for example a second SID at `$D500`, the VIC, or a cartridge's IO1 registers.

## What you need

- A TeensyROM+, flashed with this patch on top of the pinned upstream TeensyROM (`firmware/UPSTREAM`)
- To build that firmware: a TeensyROM checkout, Node, and arduino-cli with `teensy:avr@1.61.0` and `CRC32@2.0.1` (see "Building the firmware")
- A computer with Python 3 that reaches the TeensyROM over Ethernet or USB serial
- To listen: `pip install pyresidfp numpy sounddevice`. Add `pyserial` for USB serial. `trsnoop.py` alone needs nothing more than that.

## Quick start

```
host/trsid.py --tcp 192.168.1.50                       # hear the SID, live
host/trsnoop.py --tcp 192.168.1.50 --range D400-D41C   # or just watch the writes go by
```

No TeensyROM to hand? `make demo` renders a few of the TeensyROM's bundled tunes through the whole path to `build/demo/*.wav`; it reads them from a TeensyROM checkout (`TEENSYROM=...`).

## How it works

```
 C64 write ──> isrPHI2 (every phi2 cycle)
                 if (!R_Wn && WriteSnoopHot.page[addr>>8]) WriteSnoopTap(addr)     <- one byte load on a write
                     bit test, wait for the data bus, ring <- {CPU stamp, addr, data}
 loop()  ──> WriteSnoopService()
                 ring -> C64-cycle times -> blocks {dt, addr, len, bytes} -> frames (COBS + CRC-16)
                 -> the channel that started the capture, never more than availableForWrite()
```

* `core/`: portable C99, which the firmware also compiles as C++. It holds the two-level address filter
  (a 256-byte page map plus one 256-bit map per watched page), the ISR ring, the stamp-to-cycle
  conversion and the framing. `docs/PROTOCOL.md` has the wire format.
* `firmware/`: the TeensyROM glue and `teensyrom-snoop.patch`, which adds it to a TeensyROM tree.
  * `WriteSnoop.h` is the ISR half, in DTCM.
  * `WriteSnoop.ino` holds the command and the loop service.
* `host/`:
  * `snoopproto.py`: the decoder and encoder, with no dependencies.
  * `trsnoop.py`: prints or records a stream.
  * `sidplay.py` + `trsid.py`: the reSIDfp player.
* `tools/`:
  * `make_tr_patch.py` regenerates the patch.
  * `sidtrace.py` turns a PSID into the write stream the TeensyROM would capture, with no hardware.
  * `armcheck/` is the ARM compile check.
  * `resid_dac_calibration.py` writes a [c64cast](https://github.com/kfox/c64cast) `$D418` DAC calibration
    computed from reSID (`resid_dac/levels.cpp`, built against `build/resid`), with no audio capture. It is for
    a C64 whose only SID is the firmware's reSID: the table is wrong for a real chip. The default key is
    `profile-resid6581` (`c64cast --dac-calibration-profile resid6581`); `--key tr-tcp-<host>-<port>` names
    the file c64cast's `dac_curve = "auto"` picks for a TeensyROM on TCP. It needs firmware whose capture sees
    the TeensyROM's DMA writes (c64cast writes its SID setup that way); up to sn16 it does not, and the table
    sounds worse than c64cast's default. sn20 captures them (sn17 and sn18 corrupted DMA writes; sn19 slowed c64cast's
    locked-slice audio).

Cost on the bus: every write cycle loads one byte from the page map, and with nothing watched that is
all it costs. A watched write waits until the data bus is valid (`nS_DataSetup`, 220 ns), as every IO1/IO2 write
handler already does, then stores 8 bytes. The tap runs after the existing snoops, so Kernal Replace's
timing is unchanged. Memory: `WriteSnoopHot` 4.9 KB DTCM, `WriteSnoopTap` 180 bytes RAM1 code, `WriteSnoopState`
8.9 KB RAM2, the rest in flash (from the ARM object's sections).

## Using it

Build and flash the firmware with the patch (see below), then on the computer:

```
pip install pyserial pyresidfp numpy sounddevice   # serial, emulation, sound card

host/trsid.py --tcp 192.168.1.50                   # hear the SID live
host/trsid.py --port /dev/ttyACM0 --wav out.wav    # hear it and record it
host/trsid.py --tcp 192.168.1.50 --sid D400 --sid D500 --stereo --model 8580

host/trsnoop.py --port /dev/ttyACM0 --range D400-D41C          # print the writes
host/trsnoop.py --tcp 192.168.1.50 --range D020-D021 --raw x.snoop
host/trsid.py --replay x.snoop --wav x.wav                      # a recording to WAV
```

`trsnoop.py` prints one line per block (C64 cycles, seconds, address, bytes) plus HELLO/STATUS/BYE lines.

**A USB audio dongle on the TeensyROM's host port** (0.9-sn8, phase 2). A USB Audio Class 1 "USB sound card" stick
that takes 16-bit stereo at 48 kHz (synchronous or adaptive, full speed), plugged into the host port, directly or (from 0.9.0.1-sn15r) through a USB 2.0 hub.
An image with reSID (`-snNr`) plays the C64's SID on it, emulated on the TeensyROM: from 0.9-sn14r **on its own**,
whenever the dongle is in (no computer needed); before that while `trsid.py --dongle` runs. The test tone and a status:

```
host/trsnoop.py --tcp 192.168.1.50 --tone on       # 1 kHz, -12 dBFS, from the dongle's 3.5 mm output
host/trsnoop.py --tcp 192.168.1.50 --tone status   # what the dongle does: streaming, frames, errors, missed
host/trsnoop.py --tcp 192.168.1.50 --tone off
```

While `trsid.py` or `trsnoop.py` holds the data port (6581), add `--tcp-port 2112`. docs/USB-AUDIO.md has the design and
the checks to run on hardware.

**`--gap`** (trsnoop; default 0): writes to consecutive addresses within N cycles of each other share
one block and its time. Measured on real tunes (`tests/test_e2e.py`, numbers from three tunes):

| gap | wire bytes/s | audio vs exact (SNR) |
|---|---|---|
| 0 | 2.6-6.7 K | equal (reSIDfp's own dither, >55 dB) |
| 8 | 1.9-5.0 K | 36-65 dB |
| 32 | 1.6-3.6 K | 14-44 dB |

A SID player's register writes are 4-10 cycles apart, so grouping moves them by up to ~30 cycles,
and the waveforms show it. Bandwidth is negligible either way, so gap 0 is the default, and `trsid.py`
always uses it. A non-zero gap suits memory or screen writes, where only the order matters.

While a capture streams on the USB serial port, other TeensyROM commands on that port still work, but
their answers are mixed into the stream (the decoder skips them). Send them over TCP, or stop the capture first.

Live play stays a little behind the C64, so that writes arriving over the link are in hand before their time is
played. **By default the delay is automatic:** the player measures how late each frame arrives (its oldest write
against the estimated C64 "now"), and keeps the delay at the 99th percentile of the last 6 s plus 10 ms. It never
goes below 15 ms or above 500 ms, rises by at most 50 ms a second and falls by at most 10 ms a second. A fast link
settles near 15 ms; simulated 20 ms jitter settles near 30 ms. `--latency S` fixes it instead. After the delay comes a
30 ms sound-card FIFO (`--buffer`), and the sound card's own buffer (`sounddevice` asked for its low-latency
setting; `trsid.py` prints what it got). Drift between the C64 crystal and the sound card is corrected by dropping or
repeating single samples. A write that arrives after its time was played is applied at once, a few ms late, and
counted ("writes late" at the end). `--isr` lines also show the current delay.

**USB serial and cartridge games.** Every USB write from the TeensyROM, snoop or not, briefly holds off the
bus interrupt inside the Teensy core, and that can make cartridge games glitch or crash (Ms. Pac-Man). On USB serial
the TeensyROM sends at most every 20 ms to keep that rare (`--send-ms N` changes it). TCP doesn't have the problem, so
prefer it. The investigation so far is under "Status and hardware notes".

**Port 6581 (0.9-sn5; 2113 in sn4).** Over TCP the clients connect to snoop's own data port, 6581, and the stream
stays on that connection. The TeensyROM's port 2112 stays free for other tools during a capture (`trls`, `trvdrive`, file
transfers), within the TeensyROM's own limits: most commands answer "Busy!" while a program runs. With firmware
before sn4 the clients fall back to 2112 by themselves (`--tcp-port` picks one).

On TCP (0.9-sn3) the default is Nagle's rule, as in upstream's SwiftLink Tx (PR #80): send at once while
everything sent earlier has been acknowledged, otherwise collect until 1 KB or 20 ms. A fast LAN keeps
near-zero latency, and a slow link gets fewer, larger segments instead of one small one every ~2 ms.
`--send-ms N` replaces the rule with a fixed interval.

`tools/fake_tr.py RECORDING` serves a recording on TCP like a TeensyROM, at the C64's pace, so the
clients can be tried without hardware: `make demo`, then `tools/fake_tr.py build/demo/Popcorn.snoop`
and `host/trsid.py --tcp 127.0.0.1`.

## Building the firmware

```
git clone https://github.com/SensoriumEmbedded/TeensyROM && cd TeensyROM
git checkout $(cat ../teensyrom-snoop/firmware/UPSTREAM)
git apply ../teensyrom-snoop/firmware/teensyrom-snoop.patch
python3 ../teensyrom-snoop/tools/stamp_version.py .   # TRVersion 0.9.1 -> 0.9.1-sn21
node tools/build-firmware.mjs --target tr-plus      # arduino-cli, teensy:avr@1.61.0, CRC32@2.0.1
```

The stamp makes the build obvious: the TR menu's top line reads `TeensyROM+ v0.9.1-sn21`, and the hex is
`TeensyROM+_0.9.1-sn21_full.hex`. The number is `firmware/SNREV`. The stamp is a separate step because
teensyrom-tdrive's (formerly teensyrom-vdrive) patch rewrites the same `TRVersion` line. To add it as well, apply its patch
too (either order), then stamp: its version replaces upstream's and gets the same suffix. Its patch is pinned to a commit of its own
(`e165089`, not on upstream main) and does not apply to this base; the two patches apply together, in either order, on that commit.

From sn8 the patch also adds a USB audio output driver to the vendored USBHost_t36 (`MinimalBoot/Common/USBHost_t36/` from sn13, upstream moved it there) (isochronous OUT in `ehci.cpp`,
`USBAudioOut`, `isoaudio`); its sources are `firmware/usbhost/` here (docs/USB-AUDIO.md).

The TeensyROM's host tools read the version with `v[\d.]+` (`tools/lib/trserial.mjs`), so they show the
part before `-sn21` (`v0.9.1`). The menu, the serial banner and the file name show all of it.

`tools/make_tr_patch.py /path/to/TeensyROM` regenerates the patch after a change to `core/` or
`firmware/`. It works from `git archive HEAD` of that checkout and asserts on the upstream text it edits.

**With the SID emulator (phase 2, GPL).** After applying the patch and before stamping, run
`python3 ../teensyrom-snoop/tools/fetch_resid.py --tree .`. It downloads reSID 0.16 (Dag Lem, GPL-2.0-or-later)
at a pinned commit into `Source/Teensy/src/reSID/` and moves its wave tables to flash. The glue sees it there and
builds the emulator in; the stamp then reads `0.9-sn8r`. That image is GPL-2.0-or-later as a whole: whoever
distributes it must offer its source. reSID is never committed to this repository, and the plain build has none
of it.

## Tests

`make test`:

* `tests/test_core.py`: the core through ctypes. Covers filtering, block grouping, cycle-exact times with
  stamp jitter and 32-bit wrap, ring and output overflow, and a 20000-write fuzz with text mixed into the stream.
* `tests/fw_host` + `tests/test_fw.py`: the firmware glue against host stubs. Covers serial and TCP runs,
  replacing a running capture, TCP disconnect, DTR drop, refusals, NTSC and the TeensyROM's own DMA writes.
* `make test-sid` (in `make test` once `make resid` has fetched reSID into `build/resid`): the glue with the SID
  emulator, its samples compared with reSID driven directly with the same writes and split points.
* `tests/test_usbaudio.py` (`make test-audio`): the USB audio driver's portable half. The owner's dongle's descriptors and
  variants, the siTD words, the frame plan against a model of the host controller, the test tone, `trsnoop.py --tone`.
  `tests/fw_host` also runs command `64 53 03` through the glue (packets of exactly 192 bytes, one continuous tone).
* `tests/test_sidplay.py`: the renderer (pitch, sub-sample timing, stereo, 8580/NTSC) and the live
  player under late, jittery frames and 0.5 % sound-card drift.
* `tests/test_resid_dac.py` (`make test-dac`): the c64cast table: the fold, the file, and reSID's levels
  (with `build/resid`). `C64CAST=<c64cast checkout>` also compares the fold with c64cast's own.
* `tests/test_e2e.py`: real tunes end to end (needs `pip install py65 pyresidfp numpy` and a TeensyROM checkout, `TEENSYROM=`).

`make demo` writes WAVs of four bundled tunes to `build/demo/` through the whole host path.
`make test-live` plays one in real time through `fake_tr.py` and `trsid.py --tcp` and compares the result.

`tools/armcheck/build.sh` compiles the main sketch for the Cortex-M7 from GitHub sources and prints
the registers `isrPHI2` saves (see the script for the repositories it needs). It also compiles the library sources under
`src/` that the patches add or change (from sn8: `ehci.cpp`, `USBAudioOut.cpp`, `isoaudio.c`).

## Status and hardware notes

### Status

| What | State |
|---|---|
| Capture core, wire format, decoder | host-tested (`make test`) |
| Firmware glue (`WriteSnoop.h/.ino`) | host-tested against stubs; **compiles for the Teensy 4.1** (ARM GCC 13 from GitHub sources, `tools/armcheck`) on its own and together with teensyrom-vdrive |
| `isrPHI2` cost | same registers saved as stock (checked in the ARM disassembly); a read cycle pays a compare and branch, an unwatched write ~7 instructions |
| Patch | applies to upstream `6518b966` alone and with teensyrom-vdrive 0.9.0.45 (its HEAD), either order; stock, snoop, vdrive and vdrive + snoop compile for the M7 (`tools/armcheck`) with the same `isrPHI2` saves, and the on-time path is as long as stock's. (Before sn3, `tools/armcheck` silently built the unpatched tree: its earlier results for patched trees were wrong; the CI builds were real.) |
| Player (`trsid.py`) | renders to WAV; the live path (TCP, real time, `tools/fake_tr.py` as the TeensyROM) matches the offline render (62 dB, no underruns, `make test-live`); not tried on a sound card (the container has none) |
| End to end with real tunes | three of the TeensyROM's bundled SIDs, played in a 6502 emulator, through the core, the wire and reSIDfp: every write at its exact cycle, audio equal to a direct render |
| Teensyduino build (GCC 11.3, link, size) | **builds** in CI (`TeensyROM+_0.9_full.hex`; main image RAM1 free for locals 75004, padding 26888). `isrPHI2` saves `{r3-r9, sl, fp, lr}` (already every callee-saved register, so the hook cannot add saves); write cycles branch out to the page-map test; `WriteSnoopTap` stores the entry before `head` |
| USB audio dongle on the host port (0.9-sn8, phase 2 step 3) | host-tested (`make test`: the owner's dongle's descriptors, siTD words, the frame plan, the 1 kHz tone, command `64 53 03`); compiles for the M7 alone and with teensyrom-vdrive in either order, `isrPHI2` and `WriteSnoopTap` the same code as sn7; builds in CI (Teensyduino 1.61), main image RAM1 free for locals 73276 (sn7 74876). On hardware (owner, sn8): claimed and streaming with no errors, but silent; 0.9-sn9 always sends `SET_CUR` of the rate (sn8 skipped it with one rate listed). **sn9 on hardware (owner): the 1 kHz tone plays** with the dongle on the host port, and with Ms. Pac-Man running (179 s, TCP) no phi2 interrupt >250 ns late, no crash, no missed or failed audio frames, CPU free 42.1% (sn6 43.3%); through a USB 2.0 hub (FE1.1s) it streams silently (parked). Unplug and replug: passes. Step 3 done on hardware. sn8/sn9: unplug the dongle before a firmware update from the TR menu (it faults the update; Teensy Loader recovers); 0.9-sn10 masks the USB host interrupt there (on hardware: works) |
| reSID on the dongle (0.9-sn11r, phase 2 step 4, protocol 7) | host-tested (`make test`, `make resid test-sid`: the dongle's packets equal reSID's output sample for sample); the sn11r image builds with Teensyduino 1.61 (RAM1 free for locals 69116, `isrPHI2` saves unchanged). **On hardware (owner, sn11r, Ms. Pac-Man, 159 s): sounds great**, no phi2 >250 ns late, no crash, reSID 28% of the time; a few ~50 ms main-loop stalls (not audible). 0.9-sn12r: the dongle's buffer per capture and in STATUS (protocol 8, `trsid.py --isr`), not yet on hardware |
| The dongle plays on its own (0.9-sn14r) | while a USB audio device is attached and no host captures, a capture of `$D400-$D41C` with no channel feeds reSID to the dongle: no computer needed; a host's run takes over, unplugging stops it, audio mode 0/1 switches it off (docs/USB-AUDIO.md, step 5). Host-tested (`make test-sid`). **On hardware (owner, 2026-11-30): works** |
| The dongle through a USB 2.0 hub (0.9.0.1-sn15r) | the FE1.1s hub dropped two-split packets (192 bytes) whose start-splits began in microframe 0; the driver now starts them in microframe 1 or later. `trsnoop.py --usb-timing` (audio mode 4, protocol 9) tests other microframes and packet sizes. **On hardware (owner, 2026-11-30): microframes 1-4 play through the hub, 0 is silent** (with the test command); with the new default, **works through the hub and directly** |
| Hardware (owner, 2026-11-03, 0.9-sn1) | **works** over TCP and USB serial. TCP over a multi-hop WiFi link gave many late writes at the old 30 ms latency (now 250 ms by default on TCP). USB serial gave ~0 late writes but glitched or crashed cartridge games (Ms. Pac-Man): every USB transfer runs with interrupts off. 0.9-sn2 batches USB sends (20 ms): **Ms. Pac-Man still misbehaves on USB** (owner). 0.9-sn3 on hardware (owner, 2026-11-03): **TCP much better** (late writes in a 30-45 s clip down from thousands, 8000 on one run, to 538, no audible drops). Ms. Pac-Man on USB still crashes; `--isr` over 16 s showed no missed cycles (`>1us` 0), 12 interrupts >250 ns late (8 of them in the second it crashed) and ~265/s small (<250 ns) lateness, ~1500/s during the launch. Next: the same over TCP, the USB cable with no capture, and a capture of an unwritten address |

### USB serial and cartridge games

**USB serial and cartridge games.** Every USB transfer the Teensy core starts (`schedule_transfer` in its
`usb.c`) runs with all interrupts off, the bus interrupt included, and each small write starts one. At
~500 transfers a second, 0.9-sn1 made cartridge games glitch or crash (Ms. Pac-Man) on USB serial, while TCP
was fine. From 0.9-sn2 the TeensyROM sends at most every 20 ms on USB serial (or once 1 KB is waiting): about
50 transfers a second. `--send-ms N` changes the interval. Longer is safer for the games, and adds latency.
**That did not fix Ms. Pac-Man (owner, sn2)**, so the cause is not settled. From 0.9-sn3 the firmware counts
late phi2 interrupts (any, >250 ns, >1 us), reported in every STATUS and shown live by `trsid.py --isr`. Compare
USB and TCP while the game runs; if USB's `>250ns` count climbs, the USB path is holding the bus interrupt up.

**Found (owner, 2026-11-03): it is any USB write, not snoop.** Stock firmware answering pings over USB 20 times a
second gives late `>250ns` interrupts at once and crashes Ms. Pac-Man. A port that is only held open (`cat`) does
neither, and nor does TCP. Every USB transmit goes through `schedule_transfer()` in the Teensy core's `usb.c`, which
runs with all interrupts off while it polls USB registers. `tools/teensy_core_usb_basepri.py <cores/teensy4>`
(experimental; `--revert` undoes it) masks only priority 32 and lower there (`BASEPRI`), so the phi2 interrupt
(priority 16) keeps running. Patch the installed Teensyduino core, rebuild, rerun the ping test.
**On hardware (owner, 2026-11-03):** with the patch, no interrupt over USB is late by more than 250 ns, and Ms. Pac-Man
lasts a minute to several minutes instead of crashing at once. It still crashes eventually, without any late interrupt to
show for it, so that cause is open. Long runs with no capture and over TCP come next; if only USB crashes, the Mac's
ground or 5 V through USB is the suspect (try a powered hub or a USB isolator).

### TCP latency

Before the automatic delay (see "Using it"), the default was a fixed 250 ms on TCP (chosen in sn2 for the owner's multi-hop WiFi, where 30 ms
was far too little). That, not the firmware's Nagle batching (at most one round trip, ~10-20 ms there), made TCP
play noticeably late. On TCP the TeensyROM's Nagle wait can be replaced by a fixed interval with `--send-ms 4`
(about 250 small packets a second), which trades some of that round trip for more packets.

## Design decisions

1. **Default gap 0** (exact times), per the table above. The block grouping stays in the format.
2. **Token `0x6453`** (`'d' 'S'`) for the command. It is unused upstream (checked at `136baa83` and `6518b966`) and in teensyrom-vdrive
   (`0x64E3/E4`). It sits in `ProcessCommand`'s first switch, so it works while a program runs.
3. **The stream goes to the channel that started it.** Serial or TCP, one capture at a time. A start
   from another channel takes over, and the old one gets BYE "replaced".
4. **Stops by itself** when its TCP client disconnects, or when a USB serial host that had DTR up drops
   it (closes the port). If the host never raised DTR, the capture runs until stopped.
5. **Times use the nominal clock:** 985248 Hz PAL or 1022727 Hz NTSC, from the TeensyROM's own detection
   (`wRegVid_TOD_Clks`), counted from the start command. The stamps come from the Teensy's cycle
   counter, so each write lands on its exact cycle (tested with ±150-tick ISR-entry jitter).
   The real crystal's ppm offset is not tracked.
6. **Limits:** a 512-entry ring, about 0.5 s of a busy tune if `loop()` stalls (a long file transfer
   command); losses are counted in STATUS. Up to 16 ranges / 16 pages, and an 8 KB output FIFO.
7. **A capture ends when the TeensyROM leaves its main image** (a reboot, a firmware update, or a launch that
   switches to the minimal image): the USB or TCP connection drops with it, and the client reports a closed
   connection. It survives the C64's resets and program launches from the menu.
8. **What is not seen:** the TeensyROM's own DMA writes (an REU into `$D400`, the remote memory
   writes), a C128's `$00/$01` writes during the DMA HIRAM sense, and the REU's `$FF00` trigger.
   These are the cycles where the earlier snoops end the ISR.
9. **The player uses reSIDfp through pyresidfp (GPL-2.0+)** as a run-time dependency, not shipped.
   The model defaults to 6581 because the stream does not say which chip (the C64 has none).
10. **Licence:** MIT, like the TeensyROM the patch adds files to. reSID and reSIDfp are GPL; see "Licence".
11. **reSID on the Teensy is fetched at build time, never committed** (owner, 2026-11-07): `tools/fetch_resid.py`.
    reSID 0.16, not 1.0: 1.0 builds large tables in RAM at run time; 0.16's wave tables are constants that can sit
    in flash. Only an image built with it (`-snNr`) is GPL.
12. **The USB audio dongle (sn8)** streams from the moment it is plugged in until it is unplugged, silence unless the
    tone is on, with 8 ms queued (`ISO_DEPTH`). The tone setting lives until switched off or the TeensyROM restarts.
    Command `64 53 03` reports in a text line, not a frame, so it works with no capture running. One dongle at a time,
    full speed, straight on the host port or behind a high-speed hub; asynchronous sinks (feedback endpoints) are
    not supported.

## Next

* On hardware: `trsnoop.py --range D400-D41C` while the TeensyROM's SID player runs a tune, then `trsid.py`.
* Phase 2, the SID emulated on the Teensy, out through a USB audio dongle on the host port: `docs/USB-AUDIO.md`.
  Step 1, the CPU left over, is in 0.9-sn6 (not yet on hardware): `trsid.py --isr` prints each second the share of
  the CPU the interrupts leave to the main loop (`CPU free`), the worst 1 ms and the longest interrupt, and the
  average at the end. Run it with the menu showing and with a busy game (STATUS v4, docs/PROTOCOL.md).
  **Menu idle, on hardware (owner, 2026-11-07, TCP, 50 s): 60.9% free** on average; the longest interruption 41 us,
  with no phi2 interrupt >250 ns late, so it was a lower-priority interrupt (Ethernet, USB host) with phi2 running
  inside it. **Ms. Pac-Man running (joystick in use), TCP, 42 s: 43.3% free**, no interrupt >250 ns late. The
  TeensyROM runs at 816 MHz (HELLO's cpu_hz), so that leaves ~497 M cycles/s idle and **~353 M cycles/s** in the game.
  Step 2, reSID on the TeensyROM with its output going nowhere, is in 0.9-sn7r (a build with `fetch_resid.py`; not
  yet on hardware): one 6581 at 48 kHz in fast sampling, clocked to each captured `$D4xx` write on its cycle and to
  "now" on every loop pass. `trsid.py --isr` prints its share of the time each second and on average (STATUS v5).
  On the host its output equals reSID driven directly with the same writes, sample for sample (`make resid test`).
  **On hardware (owner, 2026-11-08, Ms. Pac-Man running, TCP, 39 s): reSID takes 26.0% of the time** (interrupts
  included), no phi2 interrupt >250 ns late, and the live player had no underruns (latency 107 ms, 38 late writes).
  Step 3, the USB audio dongle on the host port with a 1 kHz test tone, is in 0.9-sn8, with the rate always set from
  0.9-sn9 (on hardware: the tone plays with the dongle on the host port, not through a hub): `trsnoop.py --tone on|off|status`. Step 4, reSID's output on the dongle (`trsid.py --dongle`, `trsnoop.py --audio sid`), is in 0.9-sn11r: **on hardware
  it sounds great** with Ms. Pac-Man. 0.9-sn12r reports the dongle's buffer each second (`trsid.py --isr`) to find
  the few main-loop stalls left.

## Licence

MIT; see [LICENSE](LICENSE). The patch adds files to the TeensyROM, which is MIT as well.

The player uses reSIDfp through pyresidfp, which is GPL-2.0-or-later. It is a run-time dependency that this
repository does not ship, so the source here stays MIT. Anything built that includes reSID or reSIDfp, such as a
packaged player that bundles pyresidfp or a phase 2 firmware with reSID on the Teensy, is GPL.
