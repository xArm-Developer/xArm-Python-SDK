#!/usr/bin/env python3
import logging
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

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


def _make_arm():
    arm = XArm(do_not_open=True)
    arm._stream_type = 'socket'
    arm._stream = SimpleNamespace(connected=True)
    return arm


class TestModbusRtuParams(unittest.TestCase):
    def setUp(self):
        level = logger.level
        logger.setLevel(logging.CRITICAL + 1)
        self.addCleanup(logger.setLevel, level)

    def test_failed_send_returns_code(self):
        arm = _make_arm()
        arm.arm_cmd = UxbusCmdTcp(_DeadPort())
        code, params = arm.get_modbusrtu_params()
        self.assertEqual(code, XCONF.UxbusState.ERR_NOTTCP)
        # the tool GPIO monitor parameters come through the same request
        self.assertEqual(arm.get_tgpio_monitor_params()[0], XCONF.UxbusState.ERR_NOTTCP)

    def test_baud_index_is_converted(self):
        arm = _make_arm()
        arm.arm_cmd = MagicMock()
        arm.arm_cmd.BAUDRATES = UxbusCmdTcp.BAUDRATES
        arm.arm_cmd.get_common_param.return_value = [0, [3, 2, 1, 0]]
        self.assertEqual(arm.get_modbusrtu_params(), (0, [3, UxbusCmdTcp.BAUDRATES[2], 1, 0]))


if __name__ == '__main__':
    unittest.main()
