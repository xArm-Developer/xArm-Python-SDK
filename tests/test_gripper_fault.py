#!/usr/bin/env python3
import logging
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from xarm.core.utils.log import logger
from xarm.x3.code import APIState
from xarm.x3.xarm import XArm


def _make_arm():
    arm = XArm(do_not_open=True)
    arm._stream_type = 'socket'
    arm._stream = SimpleNamespace(connected=True)
    arm.arm_cmd = MagicMock()
    return arm


class TestGripperFault(unittest.TestCase):
    def setUp(self):
        level = logger.level
        logger.setLevel(logging.CRITICAL + 1)
        self.addCleanup(logger.setLevel, level)
        self.arm = _make_arm()
        self.arm.arm_cmd.gripper_modbus_set_pos.return_value = [0]
        self.arm.arm_cmd.gripper_modbus_get_pos.return_value = [0, 100]

    def test_get_position_returns_tuple(self):
        self.arm.arm_cmd.gripper_modbus_get_errcode.return_value = [0, 9]
        expected = (APIState.END_EFFECTOR_HAS_FAULT, None)
        self.assertEqual(self.arm.get_gripper_position(check_baud=False), expected)
        self.assertEqual(self.arm.get_gripper_g2_position(check_baud=False), expected)

    def test_fault_during_position_wait_returns_code(self):
        # with gripper firmware before 3.4.3 the wait reads the position
        self.arm.gripper_version_numbers = [3, 4, 2]
        self.arm.arm_cmd.gripper_modbus_get_errcode.side_effect = [[0, 0], [0, 0], [0, 9]]
        code = self.arm.set_gripper_position(500, wait=True, wait_motion=False, check_baud=False)
        self.assertEqual(code, APIState.END_EFFECTOR_HAS_FAULT)


if __name__ == '__main__':
    unittest.main()
