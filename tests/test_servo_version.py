#!/usr/bin/env python3
import logging
import unittest
from types import SimpleNamespace

from xarm.core.config.x_config import XCONF
from xarm.core.utils.log import logger
from xarm.core.wrapper import UxbusCmdTcp
from xarm.x3.xarm import XArm


class _DeadPort:
    """Socket stand-in whose send fails."""
    connected = True

    def flush(self, *args, **kwargs):
        pass

    def write(self, data):
        return -1


class TestServoVersion(unittest.TestCase):
    def setUp(self):
        level = logger.level
        logger.setLevel(logging.CRITICAL + 1)
        self.addCleanup(logger.setLevel, level)
        self.arm = XArm(do_not_open=True)
        self.arm._stream_type = 'socket'
        self.arm._stream = SimpleNamespace(connected=True)
        self.arm.arm_cmd = UxbusCmdTcp(_DeadPort())

    def test_failed_send_returns_code(self):
        self.assertEqual(self.arm.get_servo_version(1), (XCONF.UxbusState.ERR_NOTTCP, '*.*.*'))
        # the tool GPIO version is read the same way and reports the failure as a code
        self.assertEqual(self.arm.get_tgpio_version(), (XCONF.UxbusState.ERR_NOTTCP, '*.*.*'))

    def test_failed_send_returns_code_for_all_servos(self):
        code, versions = self.arm.get_servo_version(8)
        self.assertEqual(code, XCONF.UxbusState.ERR_NOTTCP)
        self.assertEqual(versions, ['*.*.*'] * self.arm.axis)


if __name__ == '__main__':
    unittest.main()
