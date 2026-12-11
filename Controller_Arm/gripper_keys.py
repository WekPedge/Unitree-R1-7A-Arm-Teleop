"""Read gripper keys and Enter from the foreground teleop terminal."""
from contextlib import contextmanager
import os
import re
import select
import sys
import termios
import time
import tty


# A plain terminal reports characters, not key-up. Each character permits a
# short jog; holding the key refreshes it with the terminal's repeat events.
JOG_TIMEOUT_S = .080
CSI_PREFIX = re.compile(rb'\x1b\[[0-?]*[ -/]*')
KEY_EVENT = re.compile(rb'\x1b\[(\d{1,5})(?:;(\d{1,3})(?::([123]))?)?u')
PASTE_END = b'\x1b[201~'


class TerminalKeys:
    def __init__(self, gripper):
        self.gripper = gripper
        self.expires = {}
        self.buffer = b''
        self.pasting = False

    def release(self):
        self.expires.clear()
        self.gripper.held.clear()

    def input(self, data, now):
        self.buffer += data
        while self.buffer:
            if self.pasting:
                end = self.buffer.find(PASTE_END)
                if end < 0:
                    self.buffer = self.buffer[-(len(PASTE_END) - 1):]
                    break
                self.buffer = self.buffer[end + len(PASTE_END):]
                self.pasting = False
                continue

            if self.buffer.startswith(b'\x1b['):
                end = CSI_PREFIX.match(self.buffer).end()
                if end == len(self.buffer):
                    # A terminal report can span reads. Discard oversized input.
                    if len(self.buffer) > 64:
                        self.buffer = b''
                    break
                if not 0x40 <= self.buffer[end] <= 0x7e:
                    # A control byte can interrupt a partial report (including Enter).
                    self.buffer = self.buffer[end:]
                    continue
                seq, self.buffer = self.buffer[:end + 1], self.buffer[end + 1:]
                if seq == b'\x1b[O':  # terminal lost focus
                    self.release()
                elif seq == b'\x1b[200~':
                    self.release()
                    self.pasting = True
                else:
                    key = KEY_EVENT.fullmatch(seq)
                    if key and self.key_event(key):
                        return True
                continue

            if self.buffer in (b'\x1b', b'\x1bO'):
                break
            if self.buffer.startswith(b'\x1b'):
                # Skip Alt+key and single-shift (SS3) function keys as a unit.
                if self.buffer.startswith(b'\x1bOM'):
                    self.buffer = self.buffer[3:]
                    return True  # application-keypad Enter
                if self.buffer[1] in b'\r\n\x03\x1b':
                    self.buffer = self.buffer[1:]
                    continue
                self.buffer = self.buffer[3 if self.buffer.startswith(b'\x1bO') else 2:]
                continue
            ch, self.buffer = self.buffer[:1], self.buffer[1:]
            if ch in (b'\r', b'\n', b'\x03'):
                return True
            if ch.lower() in (b'q', b'w'):
                name = ch.lower().decode('ascii')
                self.gripper.key(name, True)
                self.expires[name] = now + JOG_TIMEOUT_S

        for name, deadline in list(self.expires.items()):
            if now >= deadline:
                self.gripper.key(name, False)
                del self.expires[name]
        return False

    def key_event(self, event):
        # Kitty keyboard protocol, flags 1+2+8. Press, repeat and release
        # are distinguishable even for printable letters and keypad Enter.
        code = int(event[1])
        modifiers = (int(event[2] or 1) - 1) & ~(64 | 128)  # ignore Caps/Num lock
        kind = int(event[3] or 1)
        if code in (13, 57414) or (code == ord('c') and modifiers == 4):
            return kind == 1
        if code in (ord('q'), ord('w')) and (modifiers in (0, 1) or kind == 3):
            name = chr(code)
            if kind != 2:  # a repeat after focus loss must not restart a grip
                self.expires.pop(name, None)
                self.gripper.key(name, kind == 1)
        return False


@contextmanager
def terminal_keys(gripper):
    fd = sys.stdin.fileno()
    keys = TerminalKeys(gripper)

    def poll():
        data = b''
        if select.select([fd], [], [], 0)[0]:
            data = os.read(fd, 4096)
            if not data:
                raise RuntimeError('控制终端已关闭')
        return keys.input(data, time.monotonic())

    if not os.isatty(fd):
        try:
            yield poll
        finally:
            keys.release()
        return

    previous = termios.tcgetattr(fd)
    # Write to the input terminal even if stdout was redirected to a log.
    with open(os.ttyname(fd), 'wb', buffering=0) as terminal:
        try:
            tty.setcbreak(fd, termios.TCSANOW)
            terminal.write(b'\x1b[>11u\x1b[?1004h\x1b[?2004h')
            yield poll
        finally:
            keys.release()
            try:
                terminal.write(b'\x1b[?2004l\x1b[?1004l\x1b[<u')
            finally:
                termios.tcsetattr(fd, termios.TCSAFLUSH, previous)
