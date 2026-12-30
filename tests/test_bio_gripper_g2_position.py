#!/usr/bin/env python3
import logging
import struct
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from xarm.core.utils.log import logger
from xarm.core.wrapper import UxbusCmdTcp
from xarm.x3.code import APIState
from xarm.x3.xarm import XArm


class _DeadPort:
    """Socket stand-in whose send fails."""
    connected = True

    def flush(self, *args, **kwargs):
        pass

    def write(self, data):
        return -1


def _make_arm(version):
    arm = XArm(do_not_open=True)
    arm._stream_type = 'socket'
    arm._stream = SimpleNamespace(connected=True)
    arm.arm_cmd = MagicMock()
    arm._bio_gripper_version = version
    arm._bio_gripper_mode = 0
    return arm


def _reply(raw_position):
    # slave id, function code, byte count, position as a signed 32 bit value
    return [0x08, 0x03, 0x04] + list(struct.pack('>i', raw_position))


class TestBioGripperG2Position(unittest.TestCase):
    def setUp(self):
        level = logger.level
        logger.setLevel(logging.CRITICAL + 1)
        self.addCleanup(logger.setLevel, level)

    def test_no_reply_returns_code(self):
        for version in (1, 2):
            arm = _make_arm(version)
            arm.get_bio_gripper_register = MagicMock(return_value=(APIState.MODBUS_ERR_LENG, []))
            self.assertEqual(arm.get_bio_gripper_g2_position(), (APIState.MODBUS_ERR_LENG, -1))

    def test_failed_send_returns_code(self):
        arm = _make_arm(2)
        arm.arm_cmd = UxbusCmdTcp(_DeadPort())
        code, position = arm.get_bio_gripper_g2_position()
        self.assertNotEqual(code, 0)
        self.assertEqual(position, -1)

    def test_position_from_reply(self):
        arm = _make_arm(2)
        arm.get_bio_gripper_register = MagicMock(return_value=(0, _reply(108)))
        # (108 + 265.13) / 3.7342 = 99.92
        self.assertEqual(arm.get_bio_gripper_g2_position(), (0, 100))
        arm.get_bio_gripper_register.return_value = (0, _reply(-300))
        self.assertEqual(arm.get_bio_gripper_g2_position(), (0, 71))

        arm = _make_arm(1)
        arm.get_bio_gripper_register = MagicMock(return_value=(0, _reply(101)))
        self.assertEqual(arm.get_bio_gripper_g2_position(), (0, 150))
        arm.get_bio_gripper_register.return_value = (0, _reply(100))
        self.assertEqual(arm.get_bio_gripper_g2_position(), (0, 71))


if __name__ == '__main__':
    unittest.main()
