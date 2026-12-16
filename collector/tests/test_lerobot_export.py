"""Offline package selection, frame indexing, and LeRobot round-trip."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lerobot_export import episodes, export, frames


class ExportTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(dir=ROOT / "tests")
        self.addCleanup(temp.cleanup)
        self.session = Path(temp.name)
        self.path = self.session / "episode_000001"
        self.make_episode(self.path, bad=False)

    @staticmethod
    def make_episode(path, bad):
        raw = path / "raw"
        raw.mkdir(parents=True)
        (path / "info.json").write_text(json.dumps({"task": "Pick up the green block.", "fps": 30}))
        for role, channel in [("top", 2), ("wrist", 0)]:
            with (raw / f"{role}.csv").open("w") as index, (raw / f"{role}.mjpeg").open("wb") as file:
                index.write("stamp_ns,sequence,offset,size\n")
                for i in range(9):
                    image = np.zeros((180, 320, 3), np.uint8)
                    image[..., channel] = 70 + 20*i
                    ok, jpeg = cv2.imencode(".jpg", image)
                    assert ok
                    index.write(f"{i*17500000},{i},{file.tell()},{jpeg.size}\n")
                    file.write(jpeg.tobytes())
        np.savez(path / "aligned.npz", timestamp=np.arange(4)/30,
                 state=np.ones((4, 8), np.float32), action=np.zeros((4, 8), np.float32),
                 top_idx=np.arange(0, 8, 2), wrist_idx=np.arange(1, 9, 2),
                 valid=[True, True, not bad, True])

    def test_pairs_and_selection(self):
        self.make_episode(self.session / "episode_000002", bad=True)
        (self.session / "episode_000003").mkdir()
        kept = list(episodes([self.session], clean_only=True))
        self.assertEqual([x[0] for x in kept], [self.path])
        batch = list(frames(self.path, "pick", 30))
        self.assertEqual(len(batch), 4)
        for i, item in enumerate(batch):
            a, b = item["observation.images.top"], item["observation.images.wrist"]
            self.assertEqual(a.shape, (360, 640, 3))
            np.testing.assert_allclose(a[0, 0], [70+40*i, 0, 0], atol=3)
            np.testing.assert_allclose(b[0, 0], [0, 0, 90+40*i], atol=3)
        with self.assertRaises(ValueError):
            export([self.session], self.session)

    def test_truncated_source(self):
        (self.path / "raw/top.mjpeg").write_bytes(b"short")
        with self.assertRaisesRegex(ValueError, "不完整"):
            list(frames(self.path, "pick", 30))

    @unittest.skipUnless((ROOT / ".venv/bin/python").exists(), "run collector/setup_export.sh first")
    def test_dataset_round_trip(self):
        self.make_episode(self.session / "episode_000004", bad=False)
        target = self.session / "lerobot"
        subprocess.run([ROOT / "export.sh", self.session, "--output", target], check=True)
        meta = json.loads((target / "meta/info.json").read_text())
        self.assertEqual(meta["total_episodes"], 2)
        self.assertEqual(meta["total_frames"], 8)
        self.assertEqual(meta["codebase_version"], "v3.0")
        self.assertEqual(meta["features"]["observation.images.top"]["shape"], [360, 640, 3])
        self.assertTrue(all(any((target / "videos" / f"observation.images.{role}").rglob("*.mp4"))
                            for role in ("top", "wrist")))


if __name__ == "__main__":
    unittest.main()
