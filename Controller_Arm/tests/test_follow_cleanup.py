"""Exercise teleop teardown without starting ROS, a recorder, or a motor process."""
from contextlib import nullcontext
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import follow


class FollowCleanupTest(unittest.TestCase):
    def setUp(self):
        self.events = []
        self.stop_reply = 'HOLD'
        self.freeze_error = None
        self.session = object.__new__(follow.Session)
        self.session.sent = True
        self.session.fb = SimpleNamespace(state='CONTROL')
        self.session.freeze = object()
        self.session.transition = object()
        self.session.child = Mock(spec=follow.subprocess.Popen)
        self.session.child.poll.return_value = None
        self.session.child.terminate.side_effect = lambda: self.events.append('terminate')
        self.session.child.wait.side_effect = lambda **kw: self.events.append('wait')
        self.session.call = self.call
        self.session.confirm_handoff = lambda: self.events.append('confirm_handoff')
        self.session.wait_for_support = lambda: self.events.append('wait_for_support')
        self.enterContext(patch.object(follow.subprocess, 'run', side_effect=self.recording_command))

    def call(self, client, request):
        if client is self.session.freeze:
            self.assertIsInstance(request, follow.Trigger.Request)
            self.events.append('freeze')
            if self.freeze_error:
                raise RuntimeError(self.freeze_error)
            return 'holding last position reference until motion session stops'
        self.assertIs(client, self.session.transition)
        self.assertEqual(request.action, 'stop')
        self.events.append('stop')
        if self.stop_reply is None:
            raise RuntimeError('driver stop timed out')
        return self.stop_reply

    def recording_command(self, args, **kwargs):
        self.assertEqual(args[0], follow.MOTION)
        self.assertIn(args[1], ('start', 'stop'))
        self.assertTrue(kwargs.get('check'))
        self.events.append('seal' if args[1] == 'stop' else 'record')

    def test_takeover_checks_raw_stroke_before_starting_motion(self):
        self.session.stopping = SimpleNamespace(is_set=lambda: False)
        self.session.spin = Mock()
        self.session.leader = SimpleNamespace(sample=lambda: (0, [0.] * 7))
        self.enterContext(patch.object(follow, 'enter_pressed', return_value=True))
        for stroke, accepted in ((.04446, False), (-.000012, False), (.044001, True), (0., True)):
            with self.subTest(stroke=stroke):
                motors = [{'healthy': True, 'q': 0.} for _ in range(8)]
                motors[-1]['q'] = stroke
                self.session.call = Mock(return_value=json.dumps(
                    {'state': 'HOLD', 'motion_active': False, 'feedback': motors}))
                if accepted:
                    self.assertTrue(self.session.preview(True))
                else:
                    with self.assertRaisesRegex(RuntimeError, '夹爪编码器行程'):
                        self.session.preview(True)
                self.assertEqual(self.events, [])

    def test_normal_freeze_confirms_handoff_before_releasing_controller(self):
        self.session.finish_motion()
        self.assertEqual(self.events, ['freeze', 'confirm_handoff', 'stop', 'terminate', 'wait', 'seal'])

    def test_cancel_during_feedback_hold_does_not_claim_motor_confirmation(self):
        self.session.fb.state = 'FEEDBACK_HOLD'
        self.session.call = lambda client, request: (
            'automatic resume cancelled during feedback hold'
            if client is self.session.freeze else self.call(client, request))
        self.session.finish_motion()
        self.assertEqual(self.events, ['wait_for_support', 'stop', 'terminate', 'wait', 'seal'])

    def test_slow_controller_exit_still_seals_after_confirmed_handoff(self):
        self.session.child.wait.side_effect = follow.subprocess.TimeoutExpired('controller', 3)
        with self.assertRaises(follow.subprocess.TimeoutExpired):
            self.session.finish_motion()
        self.assertEqual(self.events, ['freeze', 'confirm_handoff', 'stop', 'terminate', 'seal'])

    def test_freeze_refusal_still_hands_off_and_finalizes(self):
        self.freeze_error = 'freeze explicitly refused'
        freeze_error = self.session.finish_motion()
        self.assertIsInstance(freeze_error, RuntimeError)
        self.assertIn(self.freeze_error, str(freeze_error))
        self.assertEqual(self.events, ['freeze', 'wait_for_support', 'stop', 'terminate', 'wait', 'seal'])

    def test_table_mapping_uses_only_fresh_gripper_stroke(self):
        self.session.leader = SimpleNamespace(open_fraction=.5)
        sample = follow.JointFeedback(state='CONTROL')
        sample.q[7] = .25 * follow.STROKE_M
        self.session.feedback(sample)
        self.assertEqual(self.session.leader.open_fraction, .5)
        sample.fresh[7] = True
        self.session.feedback(sample)
        self.assertEqual(self.session.leader.open_fraction, .25)

    def test_session_reports_tracking_failure_after_completing_cleanup(self):
        self.freeze_error = 'freeze explicitly refused'
        self.session.node = Mock()
        self.session.spin = lambda: self.session.feedback(follow.JointFeedback(state='CONTROL'))
        self.session.prepare_driver = Mock()
        self.session.stream = Mock(side_effect=RuntimeError('FEEDBACK_OUTSIDE_LIMITS'))
        self.enterContext(patch.object(follow, 'terminal_keys', return_value=nullcontext(None)))
        self.enterContext(patch.object(follow.subprocess, 'Popen', return_value=self.session.child))
        with self.assertRaisesRegex(RuntimeError, 'FEEDBACK_OUTSIDE_LIMITS'):
            self.session.run_motion(-1, follow.JogGrasp(lambda _: None))
        self.assertEqual(self.events, ['record', 'freeze', 'wait_for_support', 'stop', 'terminate', 'wait', 'seal'])

    def test_missing_stop_confirmation_preserves_recorder_and_controller(self):
        for reply in (None, 'CONTROL'):
            with self.subTest(reply=reply):
                self.events.clear()
                self.stop_reply = reply
                with self.assertRaises(RuntimeError):
                    self.session.finish_motion()
                self.assertEqual(self.events, ['freeze', 'confirm_handoff', 'stop'])

    def test_fault_hold_finalizes_but_reports_fault(self):
        self.stop_reply = 'FAULT_HOLD'
        with self.assertRaisesRegex(RuntimeError, 'FAULT_HOLD'):
            self.session.finish_motion()
        self.assertEqual(self.events, ['freeze', 'confirm_handoff', 'stop', 'terminate', 'wait', 'seal'])


if __name__ == '__main__':
    unittest.main()
