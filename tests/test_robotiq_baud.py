#!/usr/bin/env python3
import logging
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from xarm.core.utils.log import logger
from xarm.x3.xarm import XArm


def _make_arm():
    arm = XArm(do_not_open=True)
    arm._stream_type = 'socket'
    arm._stream = SimpleNamespace(connected=True)
    arm.arm_cmd = MagicMock()
    return arm


class TestRobotiqBaud(unittest.TestCase):
    def setUp(self):
        level = logger.level
        logger.setLevel(logging.CRITICAL + 1)
        self.addCleanup(logger.setLevel, level)

    def _set_position(self, activated=True, **kwargs):
        arm = _make_arm()
        arm.checkset_modbus_baud = MagicMock(return_value=0)
        arm.set_rs485_data = MagicMock(return_value=(0, []))
        arm.robotiq_is_activated = activated
        arm.robotiq_reset = MagicMock()
        arm.robotiq_set_activate = MagicMock()
        arm.robotiq_set_position(255, wait=False, wait_motion=False, **kwargs)
        return arm

    def test_baud_is_checked_by_default(self):
        arm = self._set_position()
        arm.checkset_modbus_baud.assert_called_with(arm._default_robotiq_baud)

    def test_baud_is_checked_before_automatic_activation(self):
        arm = self._set_position(activated=False)
        arm.robotiq_reset.assert_called_once_with(check_baud=True)
        arm.robotiq_set_activate.assert_called_once_with(wait=True, check_baud=True)

    def test_baud_check_can_be_disabled(self):
        for kwargs in ({'check_baud': False}, {'no_check': True}):
            self._set_position(**kwargs).checkset_modbus_baud.assert_not_called()


if __name__ == '__main__':
    unittest.main()
