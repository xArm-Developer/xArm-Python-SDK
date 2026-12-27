import logging
import math
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from xarm.core.config.x_config import XCONF
from xarm.core.utils.log import logger
from xarm.x3.code import APIState
from xarm.x3.xarm import XArm


def _make_arm(check_joint_limit=True, check_tcp_limit=False):
    arm = XArm(do_not_open=True, axis=6, type=XCONF.Robot.Type.XARM6_X4)
    # XArm.__init__ only accepts a subset of arm types, set directly for tests
    arm._arm_type = XCONF.Robot.Type.XARM6_X4
    arm._stream_type = 'socket'
    arm._enable_report = True
    arm._check_joint_limit = check_joint_limit
    arm._check_tcp_limit = check_tcp_limit
    arm._stream = SimpleNamespace(connected=True)
    arm._stream_report = SimpleNamespace(connected=True)
    arm._is_sync = True
    arm._state = 0
    arm._arm_motor_enable_states = [1] * 8
    arm._check_is_ready = False
    arm._check_is_pause = False
    arm._check_cmdnum_limit = False
    arm.version_is_ge = lambda *args: True
    arm.arm_cmd = MagicMock()
    arm.arm_cmd.move_joint.return_value = [0]
    arm.arm_cmd.move_servoj.return_value = [0]
    arm.arm_cmd.move_line_common.return_value = [0]
    return arm


class TestNanTarget(unittest.TestCase):
    def setUp(self):
        self._logger_level = logger.level
        logger.setLevel(logging.CRITICAL + 1)

    def tearDown(self):
        logger.setLevel(self._logger_level)

    def test_joint_commands_reject_nan(self):
        for check_joint_limit in (True, False):
            for i in range(6):
                with self.subTest(check_joint_limit=check_joint_limit, joint=i + 1):
                    arm = _make_arm(check_joint_limit=check_joint_limit)
                    angles = [0.0] * 6
                    angles[i] = math.nan
                    self.assertEqual(arm.set_servo_angle(angle=angles, is_radian=True), APIState.OUT_OF_RANGE)
                    self.assertEqual(arm.set_servo_angle(servo_id=i + 1, angle=math.nan), APIState.OUT_OF_RANGE)
                    self.assertEqual(arm.set_servo_angle_j(angles, is_radian=True), APIState.OUT_OF_RANGE)
                    arm.arm_cmd.move_joint.assert_not_called()
                    arm.arm_cmd.move_servoj.assert_not_called()

    def test_set_position_rejects_nan(self):
        for check_tcp_limit in (True, False):
            for name in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
                with self.subTest(check_tcp_limit=check_tcp_limit, name=name):
                    arm = _make_arm(check_tcp_limit=check_tcp_limit)
                    self.assertEqual(arm.set_position(**{name: math.nan}), APIState.OUT_OF_RANGE)
                    arm.arm_cmd.move_line_common.assert_not_called()

    def test_unset_targets_are_still_sent_as_inf(self):
        arm = _make_arm(check_tcp_limit=True)
        self.assertEqual(arm.set_servo_angle(servo_id=2, angle=0.3, is_radian=True), 0)
        self.assertEqual(arm.arm_cmd.move_joint.call_args[0][0][:6], [math.inf, 0.3] + [math.inf] * 4)
        self.assertEqual(arm.set_position(x=300), 0)
        self.assertEqual(arm.arm_cmd.move_line_common.call_args[0][0], [300.0] + [math.inf] * 5)


if __name__ == '__main__':
    unittest.main()
