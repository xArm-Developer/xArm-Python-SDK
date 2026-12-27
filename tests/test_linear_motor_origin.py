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


class TestLinearMotorBackOrigin(unittest.TestCase):
    def setUp(self):
        level = logger.level
        logger.setLevel(logging.CRITICAL + 1)
        self.addCleanup(logger.setLevel, level)

    def _back_origin(self, enable_code=0, **status):
        arm = _make_arm()
        arm.checkset_modbus_baud = MagicMock(return_value=0)
        arm._check_modbus_code = MagicMock(return_value=0)
        arm.arm_cmd.linear_motor_modbus_r16s.return_value = [0]
        status = dict({'error': 0, 'is_enabled': 1, 'on_zero': 0, 'sci': 1}, **status)
        arm.get_linear_motor_registers = MagicMock(return_value=(0, status))
        arm.set_linear_motor_enable = MagicMock(return_value=enable_code)
        code = arm.set_linear_motor_back_origin(timeout=0.1)
        arm.set_linear_motor_enable.assert_called_once_with(True)
        return code

    def test_wait_failure_is_kept_when_enable_succeeds(self):
        self.assertEqual(self._back_origin(on_zero=0), APIState.WAIT_FINISH_TIMEOUT)
        self.assertEqual(self._back_origin(sci=0), APIState.LINEAR_MOTOR_SCI_IS_LOW)

    def test_enable_code_is_returned_after_homing(self):
        self.assertEqual(self._back_origin(on_zero=1), 0)
        self.assertEqual(self._back_origin(on_zero=1, enable_code=APIState.RES_TIMEOUT),
                         APIState.RES_TIMEOUT)


if __name__ == '__main__':
    unittest.main()
