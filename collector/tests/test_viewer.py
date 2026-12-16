"""Headless preview and keyboard ownership smoke test."""

import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from camera import _test_frame
from viewer import QApplication, Preview, Qt


class ViewerTest(unittest.TestCase):
    def test_display_and_dismiss(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as work, patch.dict(
                os.environ, QT_QPA_PLATFORM='offscreen', XDG_RUNTIME_DIR=work, XDG_CACHE_HOME=work):
            app = QApplication.instance() or QApplication([])
            done = threading.Event()
            stats = dict(frames={}, fps={}, intent=0, positions=(), notice='', sim=True,
                         state='WAITING', number=0, elapsed=0., saved=0)
            w = Preview(lambda: stats, done)
            w.show()
            app.processEvents()
            w.refresh()
            self.assertIn('等待', w.cameras['top'].image.text())
            self.assertTrue(w.windowFlags() & Qt.WindowDoesNotAcceptFocus)
            frame = _test_frame('top', 5)
            stats.update(state='RECORDING', positions=(0.,) * 7 + (.021,), intent=-1,
                         frames={'top': (time.time_ns(), 5, frame), 'wrist': (1, 0, frame)})
            w.refresh()
            self.assertTrue(w.cameras['top'].image.pixmap())
            self.assertIn('中断', w.cameras['wrist'].image.text())
            self.assertEqual(w.values[7].text(), '21.0 mm')
            self.assertIn('夹持', w.values[8].text())
            w.close()
            self.assertTrue(w.isHidden())
            self.assertFalse(done.is_set())
            done.set()
            w.refresh()
            self.assertFalse(w.timer.isActive())


if __name__ == '__main__':
    unittest.main()
