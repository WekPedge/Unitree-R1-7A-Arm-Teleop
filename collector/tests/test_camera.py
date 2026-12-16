"""No camera, ROS node or motor required."""

import os
from pathlib import Path
import struct
import sys
import threading
import unittest
from unittest.mock import patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import camera


class CameraTest(unittest.TestCase):
    def test_two_simulated_cameras(self):
        frames = {'top': [], 'wrist': []}
        ready = threading.Event()
        errors = []

        def emit(role, stamp, seq, jpeg):
            frames[role].append((stamp, seq, jpeg))
            if all(len(v) >= 4 for v in frames.values()):
                ready.set()

        with patch.object(camera, '_stream') as real:
            pair = camera.Cameras('', '', True, emit, lambda *args: errors.append(args))
            pair.start()
            try:
                self.assertTrue(ready.wait(5), errors)
            finally:
                pair.close()
            real.assert_not_called()
        self.assertFalse(errors)
        self.assertFalse(any(t.is_alive() for t in pair.threads))
        for role, samples in frames.items():
            previous = -1
            for stamp, seq, jpeg in samples:
                self.assertGreater(seq, previous)
                previous = seq
                expected = pair.offset_ns + pair.origin + seq * 17_500_000
                self.assertEqual(stamp, expected + (2_000_000 if role == 'wrist' else 0))
                img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                self.assertEqual(img.shape, (720, 1280, 3))
            self.assertNotEqual(samples[0][2], samples[-1][2])
        self.assertNotEqual(frames['top'][0][2], frames['wrist'][0][2])

    def test_v4l2_frame_bytes_sequence_and_time(self):
        # Real mmap against anonymous RAM. Emulate a corrupt frame followed by
        # a valid one and verify that both buffers are returned to the driver.
        fd = os.memfd_create('collector-test')
        payload = camera._test_frame('top', 0)
        os.write(fd, payload + b'padding')
        calls = []
        stop = threading.Event()
        frames, errors = [], []

        def ioctl(actual_fd, request, arg):
            self.assertEqual(actual_fd, fd)
            calls.append(request)
            if request == 0xC0D05605:  # S_FMT
                self.assertEqual(struct.unpack_from('=II4s', arg.fmt), (1280, 720, b'MJPG'))
            elif request == 0xC0145608:  # REQBUFS
                arg[0] = 1
            elif request == 0xC0585609:  # QUERYBUF
                arg.length = len(payload) + 7
            elif request == 0xC0585611:  # DQBUF
                arg.flags = 0x12001 | (0x40 if not errors else 0)
                arg.used = len(payload)
                arg.sec, arg.usec, arg.sequence = 450, 231, 75 + len(errors)
                if calls.count(request) >= 2:
                    stop.set()

        with patch.object(camera.os, 'open', return_value=fd), patch.object(camera.fcntl, 'ioctl', ioctl):
            camera._stream('in-memory', stop, lambda *args: frames.append(args), errors.append, 123)
        self.assertEqual(len(errors), 1)
        self.assertEqual(frames, [(450_000_231_123, 76, payload)])
        self.assertEqual(calls.count(0xC058560F), 3)  # QBUF
        self.assertEqual(calls[-1], 0x40045613)  # STREAMOFF
        with self.assertRaises(OSError):
            os.fstat(fd)


if __name__ == '__main__':
    unittest.main()
