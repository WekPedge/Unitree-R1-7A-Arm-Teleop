"""Synthetic episode checks. No hardware, ROS or external data files."""
import csv
import json
import sys
from pathlib import Path
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from alignment import align


BASE = 1_797_400_598_000_000_000
MS = 1_000_000


class AlignmentTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir=Path(__file__).parent)
        self.addCleanup(tmp.cleanup)
        self.raw = Path(tmp.name)
        self.views([0, 16, 33, 50, 66, 83, 100], [5, 21, 38, 55, 71, 88, 105])
        self.feedback()
        self.save("leader", ["stamp_ns"] + [f"q{i}" for i in range(7)],
                  ([BASE+t*MS] + [i+t/1000 for i in range(7)] for t in range(0, 120, 5)))
        self.save("intent", ["stamp_ns", "intent"],
                  [(BASE, 0), (BASE+33*MS, -1), (BASE+66*MS+1, 1)])

    def save(self, name, fields, rows):
        with (self.raw/f"{name}.csv").open("w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(fields)
            writer.writerows(rows)

    def views(self, top, wrist):
        for name, stamps in (("top", top), ("wrist", wrist)):
            self.save(name, ["stamp_ns", "sequence", "offset", "size", "note"],
                      ([BASE+t*MS, i+20, 100*i, 100, "extra, column"]
                       for i, t in enumerate(stamps)))

    def feedback(self, gap=False):
        axes = range(8)
        fields = ["stamp_ns", "state"] + [f"{k}{i}" for k in ("rx", "q", "fresh") for i in axes]
        rows = []
        for t in range(0, 130, 2):
            mode = "FEEDBACK_HOLD" if gap and t == 28 else "CONTROL"
            rx = [t-i for i in axes]
            sample = ([BASE+t*MS, mode] + [BASE+j*MS for j in rx] +
                      [float(j+i) for i, j in enumerate(rx)] +
                      [not (gap and i == 0 and 4 <= t <= 58) for i in axes])
            sample[-8:] = map(int, sample[-8:])
            rows.append(sample)
            rows.append(sample.copy())  # carried-forward RXs must be deduplicated
        self.save("feedback", fields, rows)

    def run_alignment(self, stop=120):
        return align(self.raw, BASE, BASE+stop*MS)

    def test_time_alignment_and_causal_intent(self):
        x, report = self.run_alignment()
        json.dumps(report, allow_nan=False)
        self.assertEqual(report["frames"], 3)
        self.assertEqual(report["warnings"], [])
        self.assertEqual(report["sync_ms"]["max"], 5)
        self.assertEqual(x["state"].dtype, np.float32)
        self.assertEqual(x["action"].shape, (3, 8))
        np.testing.assert_array_equal(x["top_idx"], [0, 2, 4])
        np.testing.assert_array_equal(x["wrist_idx"], [0, 2, 4])
        np.testing.assert_array_equal(x["state"][1], 33 + np.arange(8))
        np.testing.assert_allclose(x["action"][1, :7], .035 + np.arange(7))
        # An event at exactly the frame is visible, but 1 ns in the future isn't.
        np.testing.assert_array_equal(x["action"][:, 7], [0, -1, -1])
        np.testing.assert_allclose(x["timestamp"], np.arange(3)/30)

    def test_motion_pause_and_gap_do_not_look_like_clean_interpolation(self):
        self.feedback(gap=True)
        x, report = self.run_alignment()
        self.assertFalse(x["valid"][1])
        self.assertEqual(x["state"][1, 0], 60)
        self.assertEqual(x["state"][1, 1], 34)
        self.assertIn("FEEDBACK_HOLD", str(report["warnings"]))
        self.assertIn("缺口", str(report["warnings"]))

    def test_taps_between_images_are_not_lost(self):
        self.save("intent", ["stamp_ns", "intent"],
                  [(BASE, 0), (BASE+8*MS, -1), (BASE+20*MS, 0),
                   (BASE+45*MS, 1), (BASE+60*MS, 0)])
        x, report = self.run_alignment()
        np.testing.assert_array_equal(x["action"][:, 7], [-1, 1, 0])
        self.assertEqual(report["subframe_gripper_pulses"], 2)

    def test_one_pair_and_interval_boundaries(self):
        self.views([-3, 12, 30], [3, 30])
        x, report = self.run_alignment(stop=30)
        self.assertEqual(report["frames"], 1)
        self.assertEqual(x["top_idx"].tolist(), [1])
        self.assertEqual(x["wrist_idx"].tolist(), [0])
        self.assertEqual(x["top_ns"].tolist(), [BASE+12*MS])

    def test_camera_reordering_and_long_dropout(self):
        self.views([100, 0, 16, 33, 50, 66, 83], [0, 100])
        x, report = self.run_alignment()
        self.assertEqual(x["top_idx"].tolist(), [1, 3, 5, 0])
        self.assertLess(report["valid_frames"], report["frames"])
        self.assertIn("倒退", str(report["warnings"]))
        self.assertGreater(report["sync_ms"]["max"], 30)

    def test_missing_stream(self):
        self.views([0], [])
        with self.assertRaisesRegex(ValueError, "wrist"):
            self.run_alignment()


if __name__ == "__main__":
    unittest.main()
