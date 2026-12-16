"""Extend the project's foreground terminal parser, retaining Q/W and key-up semantics."""
from contextlib import contextmanager
import os
import select
import sys
import termios
import time
import tty

from gripper_keys import TerminalKeys


class CollectionKeys(TerminalKeys):
    def __init__(self, gripper, mark):
        super().__init__(gripper)
        self.mark = mark
        self.last_plain = {}

    def key_event(self, event):
        code, mod, kind = int(event[1]), int(event[2] or 1), int(event[3] or 1)
        if code in (32, 100, 68) and (mod - 1) & ~(64 | 128) in (0, 1):
            if kind == 1:
                self.mark(chr(code).lower())
            return False
        return super().key_event(event)

    def input(self, data, now):
        # Leave the escape sequences, bracketed paste, focus and gripper timeout
        # to the original parser. Only intercept standalone plain characters.
        if super().input(b'', now):
            return True
        for byte in data:
            if not self.pasting and not self.buffer and byte in (32, 100, 68):
                key = chr(byte).lower()
                previous = self.last_plain.get(key, -1.)
                self.last_plain[key] = now
                if now - previous > .14:
                    self.mark(key)
            elif super().input(bytes([byte]), now):
                return True
        return False


@contextmanager
def terminal(gripper, mark, send):
    fd = sys.stdin.fileno()
    keys = CollectionKeys(gripper, mark)
    previous = termios.tcgetattr(fd) if os.isatty(fd) else None
    last = None

    def poll():
        nonlocal last
        data = b''
        if select.select([fd], [], [], 0)[0]:
            data = os.read(fd, 4096)
            if not data:
                raise RuntimeError('控制终端已关闭')
        finish = keys.input(data, time.monotonic())
        # Same sign convention as JogGrasp.command. A pressed but blocked jog
        # must not become a continued command in the training data.
        value = int('w' in gripper.held) - int('q' in gripper.held)
        if gripper.blocked and gripper.direction == value:
            value = 0
        if value != last:
            send('intent', value)
            last = value
        return finish

    try:
        if previous is not None:
            tty.setcbreak(fd, termios.TCSANOW)
            os.write(fd, b'\x1b[>11u\x1b[?1004h\x1b[?2004h')
        yield poll
    finally:
        keys.release()
        if previous is not None:
            try:
                os.write(fd, b'\x1b[?2004l\x1b[?1004l\x1b[<u')
            finally:
                termios.tcsetattr(fd, termios.TCSAFLUSH, previous)
