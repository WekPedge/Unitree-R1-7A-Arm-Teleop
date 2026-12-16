"""Two independent UVC streams. Pass compressed bytes straight to the writer."""

from contextlib import ExitStack, suppress
import ctypes as ct
import fcntl
import math
import mmap
import os
import select
import struct
import threading
import time

WIDTH, HEIGHT = 1280, 720
CAPTURE = 1  # V4L2_BUF_TYPE_VIDEO_CAPTURE
MMAP = 1     # V4L2_MEMORY_MMAP
MONOTONIC = 0x2000
TIMESTAMP_MASK = 0xE000
FRAME_ERROR = 0x40


# Single-plane Linux V4L2 ABI (linux/videodev2.h). An unsigned long represents
# the full mmap-offset / user-pointer union, including its native alignment.
class _Buffer(ct.Structure):
    _fields_ = [
        ('index', ct.c_uint32), ('type', ct.c_uint32), ('used', ct.c_uint32),
        ('flags', ct.c_uint32), ('field', ct.c_uint32), ('sec', ct.c_long),
        ('usec', ct.c_long), ('timecode', ct.c_ubyte * 16), ('sequence', ct.c_uint32),
        ('memory', ct.c_uint32), ('offset', ct.c_ulong), ('length', ct.c_uint32),
        ('reserved2', ct.c_uint32), ('request_fd', ct.c_int32),
    ]


class _Format(ct.Structure):
    _fields_ = [('type', ct.c_uint32), ('fmt', ct.c_ulong * (200 // ct.sizeof(ct.c_ulong)))]


def _ioctl(fd, nr, arg):
    # VIDIOC_STREAMON/OFF are _IOW; the other requests here are _IOWR.
    direction = 1 if nr in (18, 19) else 3
    cmd = (direction << 30) | (ct.sizeof(arg) << 16) | (ord('V') << 8) | nr
    fcntl.ioctl(fd, cmd, arg)


def _stream_off(fd):
    with suppress(OSError):  # disconnected while stopping
        _ioctl(fd, 19, ct.c_int(CAPTURE))


def _offset_ns():
    # Minimise skew from a context switch between the two clock readings.
    samples = []
    for _ in range(8):
        a = time.monotonic_ns()
        wall = time.time_ns()
        b = time.monotonic_ns()
        samples.append((b - a, wall - (a + b) // 2))
    return min(samples)[1]


def _stream(path, stop, emit, error, offset_ns):
    with ExitStack() as stack:
        fd = os.open(path, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)
        stack.callback(os.close, fd)
        fmt = _Format(type=CAPTURE)
        mode = (WIDTH, HEIGHT, b'MJPG')
        struct.pack_into('=II4s', fmt.fmt, 0, *mode)
        _ioctl(fd, 5, fmt)  # VIDIOC_S_FMT
        actual = struct.unpack_from('=II4s', fmt.fmt)
        if actual != mode:
            raise OSError(f'预期 1280×720 MJPG，设备返回 {actual}')

        req = (ct.c_uint32 * 5)(6, CAPTURE, MMAP, 0, 0)
        _ioctl(fd, 8, req)  # VIDIOC_REQBUFS
        buffers = []
        for i in range(req[0]):
            buf = _Buffer(index=i, type=CAPTURE, memory=MMAP)
            _ioctl(fd, 9, buf)  # VIDIOC_QUERYBUF
            buffers.append(stack.enter_context(mmap.mmap(fd, buf.length, offset=buf.offset)))
            _ioctl(fd, 15, buf)  # VIDIOC_QBUF

        _ioctl(fd, 18, ct.c_int(CAPTURE))
        stack.callback(_stream_off, fd)
        poller = select.poll()
        poller.register(fd, select.POLLIN)
        last = time.monotonic()
        while not stop.is_set():
            events = poller.poll(200)
            if not events:
                if time.monotonic() - last > 2:
                    raise OSError('相机没有返回画面')
                continue
            if events[0][1] & (select.POLLHUP | select.POLLERR | select.POLLNVAL):
                raise OSError('相机连接中断')
            buf = _Buffer(type=CAPTURE, memory=MMAP)
            try:
                _ioctl(fd, 17, buf)  # VIDIOC_DQBUF
            except BlockingIOError:
                continue
            last = time.monotonic()
            if buf.flags & TIMESTAMP_MASK != MONOTONIC:
                raise OSError('相机没有提供 CLOCK_MONOTONIC 帧时间戳')
            stamp = buf.sec * 1_000_000_000 + buf.usec * 1_000 + offset_ns
            seq, flags = buf.sequence, buf.flags
            jpeg = buffers[buf.index][:buf.used]
            # Requeue before calling user code. The bytes slice owns its copy.
            _ioctl(fd, 15, buf)
            if flags & FRAME_ERROR or not jpeg.startswith(b'\xff\xd8') or jpeg.rfind(b'\xff\xd9') < 2:
                error(f'跳过损坏的 MJPEG 帧 {seq}')
                continue
            emit(stamp, seq, jpeg)


def _test_frame(role, seq):
    """Synthetic moving test card for checking camera identity and playback."""
    import cv2
    import numpy as np

    frame = np.full((HEIGHT, WIDTH, 3), 224, np.uint8)
    x = int(620 + 260 * math.sin(seq * .025))
    if role == 'top':
        cv2.rectangle(frame, (825, 210), (1130, 510), (210, 110, 34), -1)
        cv2.rectangle(frame, (847, 232), (1108, 488), (252, 250, 246), -1)
        cv2.rectangle(frame, (x, 321), (x + 78, 399), (40, 162, 32), -1)
    else:
        cv2.rectangle(frame, (x - 80, 280), (x + 80, 440), (40, 162, 32), -1)
        for y in (106, 492):
            cv2.rectangle(frame, (612, y), (WIDTH, y + 122), (34, 32, 30), -1)
    cv2.putText(frame, f'SIM  {role.upper()}   {seq}', (30, 68),
                cv2.FONT_HERSHEY_SIMPLEX, 1.35, (48, 48, 48), 3, cv2.LINE_AA)
    ok, data = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 88])
    if not ok:
        raise OSError('模拟图像编码失败')
    return data.tobytes()


class Cameras:
    """emit(role, epoch_ns, sequence, jpeg) and error(role, message) run on workers."""

    def __init__(self, top, wrist, simulate, emit, error):
        self.paths = {'top': top, 'wrist': wrist}
        self.simulate = simulate
        self.emit, self.error = emit, error
        self.stop = threading.Event()
        self.threads = []

    def start(self):
        self.offset_ns = _offset_ns()
        self.origin = time.monotonic_ns()
        for role, path in self.paths.items():
            worker = threading.Thread(target=self._worker, args=(role, path),
                                      name=f'camera-{role}', daemon=True)
            worker.start()
            self.threads.append(worker)

    def close(self):
        self.stop.set()
        for worker in self.threads:
            worker.join(timeout=2)

    def _worker(self, role, path):
        def emit(stamp, seq, jpeg):
            self.emit(role, stamp, seq, jpeg)

        def report(message):
            self.error(role, message)

        while not self.stop.is_set():
            try:
                if self.simulate:
                    self._simulate(role, emit)
                else:
                    _stream(path, self.stop, emit, report, self.offset_ns)
            except Exception as exc:
                if not self.stop.is_set():
                    report(f'{path} {exc}，正在重连')
                    self.stop.wait(1)

    def _simulate(self, role, emit):
        period = 17_500_000  # approximate 57 Hz, with 2 ms between the cameras
        start = self.origin + (2_000_000 if role == 'wrist' else 0)
        seq = 0
        while not self.stop.is_set():
            seq = max(seq, (time.monotonic_ns() - start) // period)
            stamp = start + seq * period
            if self.stop.wait(max(0, stamp - time.monotonic_ns()) / 1e9):
                return
            emit(stamp + self.offset_ns, seq, _test_frame(role, seq))
            seq += 1
