#!/usr/bin/env python3
import logging
import unittest
from types import SimpleNamespace

from xarm.core.config.x_config import XCONF
from xarm.core.utils.log import logger
from xarm.core.wrapper import UxbusCmdTcp
from xarm.x3.xarm import XArm


class _Port:
    """Socket stand-in: sending fails unless a reply is queued."""
    connected = True

    def __init__(self, reply=None):
        self.reply = reply

    def flush(self, *args, **kwargs):
        pass

    def write(self, data):
        if self.reply is None:
            return -1
        self.sent = data
        return 0

    def read(self, timeout=None):
        # echo the transaction id of the request in front of the reply
        return self.sent[:2] + self.reply


def _make_arm(port):
    arm = XArm(do_not_open=True)
    arm._stream_type = 'socket'
    arm._stream = SimpleNamespace(connected=True)
    arm.arm_cmd = UxbusCmdTcp(port)
    return arm


class TestTgpioOutputDigital(unittest.TestCase):
    def setUp(self):
        level = logger.level
        logger.setLevel(logging.CRITICAL + 1)
        self.addCleanup(logger.setLevel, level)

    def test_send_failure_returns_code(self):
        arm = _make_arm(_Port())
        code, states = arm.get_tgpio_output_digital()
        self.assertEqual(code, XCONF.UxbusState.ERR_NOTTCP)
        self.assertEqual(len(states), 5)
        code, state = arm.get_tgpio_output_digital(1)
        self.assertEqual(code, XCONF.UxbusState.ERR_NOTTCP)
        self.assertIn(state, (0, 1))
        # the input getter reports the same failure as a code
        self.assertEqual(arm.get_tgpio_digital()[0], XCONF.UxbusState.ERR_NOTTCP)

    def test_reads_output_bits(self):
        # protocol 2, length 6, register 0x7C (TGPIO_R16B), state 0, value 0b10011
        reply = bytes([0, 2, 0, 6, XCONF.UxbusReg.TGPIO_R16B, 0, 0, 0, 0, 0b10011])
        arm = _make_arm(_Port(reply))
        self.assertEqual(arm.get_tgpio_output_digital(), (0, [1, 1, 1, 0, 0]))
        self.assertEqual(arm.get_tgpio_output_digital(2), (0, 1))


if __name__ == '__main__':
    unittest.main()
