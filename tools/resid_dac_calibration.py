#!/usr/bin/env python3
"""Write a c64cast DAC calibration (its `$D418` table) for reSID, computed rather than captured.

  tools/resid_dac_calibration.py [--model 6581|8580] [--key KEY | --out PATH] [--resid DIR]

c64cast (github.com/kfox/c64cast) plays 8-bit samples through `$D418` with a 256-entry table from
amplitude to `$D418` byte, which `c64cast --calibrate-dac` measures from the SID's audio output.
On a C64 whose only SID is the snoop firmware's reSID, the levels can be computed instead:
tools/resid_dac/levels.cpp drives reSID 0.16 (build/resid, `make resid`) through c64cast's setup and
prints each code's level; this script folds them into the table the way c64cast does
(`build_sidtable_from_levels` in its dac_slot_ring.py, MIT) and writes c64cast's schema-2 file.

The file goes to c64cast's calibration directory (`$C64CAST_DATA_DIR`, else `$XDG_DATA_HOME/c64cast`,
else ~/.local/share/c64cast; then calibration/dac/) as KEY.json. The default key is
`profile-resid<model>` (select it with `c64cast --dac-calibration-profile resid6581`); the key c64cast
derives for a TeensyROM on TCP is `tr-tcp-<host>-<port>` (`--list-dac-calibrations` lists them), which
`dac_curve = "auto"` then uses without a flag. Other entries already in the file are kept.

The firmware runs a 6581. The table is wrong for a real SID: use it only where reSID is the one playing.

It also needs reSID to receive c64cast's setup, which c64cast writes by TeensyROM DMA. Up to 0.9.0.1-sn16 the
capture does not see DMA writes (upstream's isrPHI2 returns in its DMA branch before the tap), so reSID gets
only the `$D418` writes and the table plays a mismatched ladder, worse than c64cast's default (heard on hardware,
2026-12-01). Use it with sn20 or later, which captures them (sn17 and sn18 corrupted DMA writes; sn19 slowed c64cast's
locked-slice audio).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HARNESS = ROOT / "tools" / "resid_dac" / "levels.cpp"
SCHEMA = 2
ANCHOR_CODE = 0x0F          # c64cast's positive full scale
SELFTEST_TOLERANCE = 0.10   # c64cast's: codes $x0 (volume 0) must be silent


def build_harness(resid: Path, out: Path) -> Path:
    """Compile levels.cpp against reSID in `resid`, unless the binary is newer than every source."""
    sources = sorted(resid.glob("*.cpp"))
    if not sources:
        sys.exit(f"no reSID sources in {resid}: run `make resid` (tools/fetch_resid.py --dest {resid})")
    newest = max(p.stat().st_mtime for p in [HARNESS, *sources, *resid.glob("*.h")])
    if not out.exists() or out.stat().st_mtime < newest:
        out.parent.mkdir(parents=True, exist_ok=True)
        cxx = os.environ.get("CXX", "c++")
        subprocess.run([cxx, "-std=gnu++17", "-O2", "-w", f"-I{resid}", str(HARNESS),
                        *map(str, sources), "-o", str(out)], check=True)
    return out


def measure(binary: Path, model: str) -> list[tuple[int, float]]:
    text = subprocess.run([str(binary), model], check=True, capture_output=True, text=True).stdout
    raw = [(int(c), float(v)) for c, v in (line.split() for line in text.splitlines())]
    if [c for c, _ in raw] != list(range(256)):
        raise RuntimeError("the harness did not print 256 codes")
    return raw


def ladder_metrics(achieved: list[float], targets: list[float], span: float) -> dict:
    """c64cast's _ladder_metrics, without numpy."""
    if span <= 0:
        return dict.fromkeys(("ladder_bits", "ladder_rms_err_frac", "ladder_max_err_frac",
                              "worst_gap_frac", "worst_gap_from_zero_frac", "crossover_gap_frac"), 0.0)
    resid = [a - t for a, t in zip(achieved, targets)]
    rms = math.sqrt(sum(r * r for r in resid) / len(resid))
    srt = sorted(set(achieved))
    gaps = [b - a for a, b in zip(srt, srt[1:])]
    wi = max(range(len(gaps)), key=gaps.__getitem__) if gaps else 0
    mid = (srt[wi] + srt[wi + 1]) / 2 if gaps else 0.0
    below = max((s for s in srt if s <= 0), default=0.0)
    above = min((s for s in srt if s >= 0), default=0.0)
    return {
        "ladder_bits": round(math.log2(span / (rms * math.sqrt(12))), 2) if rms else 8.0,
        "ladder_rms_err_frac": round(rms / span, 5),
        "ladder_max_err_frac": round(max(abs(r) for r in resid) / span, 5),
        "worst_gap_frac": round(gaps[wi] / span, 4) if gaps else 0.0,
        "worst_gap_from_zero_frac": round(mid / span, 3) if gaps else 0.0,
        "crossover_gap_frac": round((above - below) / span, 4),
    }


def build_sidtable(raw: list[tuple[int, float]]) -> tuple[list[int] | None, dict]:
    """c64cast's build_sidtable_from_levels: entry i is the code whose level is nearest the i-th of 256
    uniform levels over [min, max]; None (with the metrics) when a volume-0 code is not silent."""
    levels = dict(raw)
    lmax = levels.get(ANCHOR_CODE, max(levels.values()))
    scale = abs(lmax) or max(abs(v) for v in levels.values()) or 1.0
    selftest = [levels[c] / scale for c in sorted(levels) if c & 0x0F == 0]
    worst = max((abs(e) for e in selftest), default=0.0)
    codes = [c for c, _ in raw]
    lo, hi = min(levels.values()), max(levels.values())
    targets = [lo + (hi - lo) * i / 255 for i in range(256)]
    table = [min(codes, key=lambda c, t=t: abs(levels[c] - t)) for t in targets]
    metrics = {
        "signed_span": [round(lo, 6), round(hi, 6)],
        "lmax": round(lmax, 6),
        "volume0_selftest_worst": round(worst, 4),
        "volume0_selftest": [round(e, 4) for e in selftest],
        **ladder_metrics([levels[c] for c in table], targets, hi - lo),
    }
    return (None if worst > SELFTEST_TOLERANCE else table), metrics


def calibration_dir() -> Path:
    """c64cast's paths.calibration_dir()."""
    root = os.environ.get("C64CAST_DATA_DIR")
    if root:
        return Path(root).expanduser() / "calibration" / "dac"
    base = os.environ.get("XDG_DATA_HOME")
    base_path = Path(base).expanduser() if base else Path.home() / ".local" / "share"
    return base_path / "c64cast" / "calibration" / "dac"


def calibration_doc(raw, table, metrics, model: str, key: str, previous: dict | None) -> dict:
    sids = dict(previous.get("sids", {})) if previous and previous.get("schema") == SCHEMA else {}
    sids["default"] = {"detected": None, "sidtable": table, "metrics": metrics,
                       "raw_signed_levels": [[c, round(v, 8)] for c, v in raw]}
    return {
        "schema": SCHEMA,
        "key": key,
        "backend": "teensyrom",
        "device": {"source": f"reSID 0.16 MOS{model} (teensyrom-snoop tools/resid_dac_calibration.py), "
                             "computed, no capture"},
        "created": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "sids": sids,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--model", choices=("6581", "8580"), default="6581")
    dest = ap.add_mutually_exclusive_group()
    dest.add_argument("--key", help="file key in c64cast's calibration dir (default profile-resid<model>)")
    dest.add_argument("--out", type=Path, help="write this file instead")
    ap.add_argument("--resid", type=Path, default=ROOT / "build" / "resid", help="reSID 0.16 sources")
    ap.add_argument("--binary", type=Path, default=ROOT / "build" / "resid_dac_levels")
    args = ap.parse_args(argv)

    raw = measure(build_harness(args.resid, args.binary), args.model)
    table, metrics = build_sidtable(raw)
    if table is None:
        print(f"volume-0 self-test failed ({metrics['volume0_selftest_worst']}): no file written",
              file=sys.stderr)
        return 1
    key = args.key or (args.out.stem if args.out else f"profile-resid{args.model}")
    path = args.out or calibration_dir() / f"{key}.json"
    try:
        previous = json.loads(path.read_text())
    except (OSError, ValueError):
        previous = None
    doc = calibration_doc(raw, table, metrics, args.model, key, previous)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(doc, indent=2) + "\n")
    tmp.replace(path)
    print(f"{path}: reSID {args.model}, span {metrics['signed_span']}, ladder {metrics['ladder_bits']} bits, "
          f"worst gap {metrics['worst_gap_frac']:.1%}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
