"""Verify that the collection keys coexist with the original gripper parser."""
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE.parent / 'Controller_Arm')]
from gripper import JogGrasp
from keys import CollectionKeys


class KeyTest(unittest.TestCase):
    def setUp(self):
        self.events = []
        self.gripper = JogGrasp(lambda _: None)
        self.keys = CollectionKeys(self.gripper, self.events.append)

    def test_plain_keys_and_enter(self):
        self.assertFalse(self.keys.input(b' q', 1.))
        self.assertEqual(self.gripper.held, {'q'})
        self.keys.input(b' ', 1.04)
        self.assertTrue(self.keys.input(b' D\r ', 1.4))
        self.assertEqual(self.events, [' ', ' ', 'd'])
        self.assertFalse(self.gripper.held)

    def test_kitty_press_repeat_release_and_focus(self):
        self.keys.input(b'\x1b[32;1:', 1.)
        self.keys.input(b'1u\x1b[32;1:2u\x1b[32;1:3u\x1b[100;2:1u', 1.2)
        self.keys.input(b'\x1b[119;1:1u', 1.3)
        self.assertEqual(self.gripper.held, {'w'})
        self.keys.input(b'\x1b[O', 1.4)
        self.assertFalse(self.gripper.held)
        self.assertEqual(self.events, [' ', 'd'])
        self.assertTrue(self.keys.input(b'\x1b[13;1:1u', 2.))

    def test_paste_and_arrows_do_not_trigger_actions(self):
        for chunk in (b'\x1b[200~d ', b'qwD\r', b' \x1b[201~\x1b[D', b'\x1bd\x1b '):
            self.assertFalse(self.keys.input(chunk, 2.))
        self.assertEqual(self.events, [])
        self.assertFalse(self.gripper.held)


if __name__ == '__main__':
    unittest.main()
