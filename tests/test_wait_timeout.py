import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from xarm.x3.code import APIState
from xarm.x3.xarm import XArm


class TestWaitTimeout(unittest.TestCase):
    def test_timeout_starts_after_the_pause(self):
        for trans_id in (-1, 1):  # wait_move, wait_feedback
            now = [1000.0]
            with self.subTest(trans_id=trans_id), patch('time.monotonic', lambda: now[0]), \
                    patch('time.sleep', lambda sec: now.__setitem__(0, now[0] + sec)):
                arm = XArm(do_not_open=True)
                arm._stream = SimpleNamespace(connected=True)
                arm._support_feedback = True
                arm.version_is_ge = MagicMock(return_value=True)
                arm.arm_cmd = MagicMock()
                arm.arm_cmd.get_state.return_value = [0, 1]  # never stops moving
                arm.set_pause_time(2)
                self.assertEqual(arm.wait_move(timeout=5, trans_id=trans_id), APIState.WAIT_FINISH_TIMEOUT)
                self.assertAlmostEqual(now[0], 1007, delta=0.1)


if __name__ == '__main__':
    unittest.main()
