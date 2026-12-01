"""tools/resid_dac_calibration.py: the c64cast `$D418` table for reSID (the reSID part is skipped without
build/resid: `make resid`). With C64CAST=<c64cast checkout> and numpy, the fold is compared with c64cast's own."""
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import resid_dac_calibration as rdc  # noqa: E402

RESID = ROOT / "build" / "resid"
C64CAST = os.environ.get("C64CAST")


def linear_levels(gain=lambda hi: 1.0):
    """A synthetic Mahoney ladder: volume nibble times a per-upper-nibble DC level."""
    return [(c, (c & 0x0F) / 15 * gain(c >> 4)) for c in range(256)]


class Fold(unittest.TestCase):
    def test_uniform_targets_pick_nearest_code(self):
        raw = linear_levels(lambda hi: (hi - 5) / 10)
        table, m = rdc.build_sidtable(raw)
        levels = dict(raw)
        self.assertEqual(len(table), 256)
        achieved = [levels[c] for c in table]
        self.assertEqual(achieved, sorted(achieved))
        self.assertEqual(achieved[0], min(levels.values()))
        self.assertEqual(achieved[-1], max(levels.values()))
        self.assertEqual(m["volume0_selftest_worst"], 0.0)
        self.assertEqual(len(m["volume0_selftest"]), 16)

    def test_volume0_not_silent_is_refused(self):
        raw = [(c, v + (0.2 if c == 0x30 else 0.0)) for c, v in linear_levels()]
        table, m = rdc.build_sidtable(raw)
        self.assertIsNone(table)
        self.assertGreater(m["volume0_selftest_worst"], rdc.SELFTEST_TOLERANCE)

    def test_merge_keeps_other_entries(self):
        raw = linear_levels()
        table, m = rdc.build_sidtable(raw)
        prev = {"schema": 2, "sids": {"1": {"sidtable": [0] * 256}, "default": {"sidtable": [1] * 256}}}
        doc = rdc.calibration_doc(raw, table, m, "6581", "k", prev)
        self.assertEqual(doc["sids"]["1"], prev["sids"]["1"])
        self.assertEqual(doc["sids"]["default"]["sidtable"], table)
        self.assertIsNone(doc["sids"]["default"]["detected"])
        self.assertEqual(set(rdc.calibration_doc(raw, table, m, "6581", "k", {"schema": 1, "sids": {"x": 1}})
                             ["sids"]), {"default"})

    @unittest.skipUnless(C64CAST, "C64CAST=<c64cast checkout> not set")
    def test_matches_c64cast(self):
        sys.path.insert(0, C64CAST)
        from c64cast.audio.dac_slot_ring import build_sidtable_from_levels
        for raw in (linear_levels(lambda hi: (hi - 5) / 10),
                    [(c, v * (1 + 0.01 * (c % 7))) for c, v in linear_levels(lambda hi: hi / 3 - 1)]):
            theirs = build_sidtable_from_levels(raw)
            ours = rdc.build_sidtable(raw)
            self.assertEqual(ours[0], theirs[0])
            self.assertEqual(ours[1], theirs[1])


@unittest.skipUnless(list(RESID.glob("*.cpp")), "no build/resid (make resid)")
class ReSID(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.binary = rdc.build_harness(RESID, ROOT / "build" / "resid_dac_levels")

    def test_6581_levels(self):
        levels = dict(rdc.measure(self.binary, "6581"))
        for c in range(0, 256, 16):
            self.assertEqual(levels[c], 0.0, hex(c))
        self.assertGreater(levels[0x0F], 0)
        # reSID 0.16's mixer is linear: the volume nibble scales each routing's level, up to a clip
        # (the codes with the most negative routing reach it from volume 8).
        lo, hi = min(levels.values()), max(levels.values())
        for c in range(256):
            step = levels[(c & 0xF0) | 1]
            self.assertAlmostEqual(levels[c], min(max((c & 0x0F) * step, lo), hi), delta=5e-4, msg=hex(c))

    def test_writes_a_file_c64cast_reads(self):
        with tempfile.TemporaryDirectory() as d, mock.patch.dict(os.environ, C64CAST_DATA_DIR=d):
            self.assertEqual(rdc.main(["--key", "tr-tcp-c64-2112", "--binary", str(self.binary)]), 0)
            doc = json.loads((Path(d) / "calibration" / "dac" / "tr-tcp-c64-2112.json").read_text())
        self.assertEqual(doc["schema"], 2)
        self.assertEqual(doc["key"], "tr-tcp-c64-2112")
        table = doc["sids"]["default"]["sidtable"]
        self.assertEqual(len(table), 256)
        self.assertTrue(all(isinstance(v, int) and 0 <= v <= 255 for v in table))


if __name__ == "__main__":
    unittest.main()
