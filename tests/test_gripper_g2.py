import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from xarm.core.config.x_config import XCONF
from xarm.x3.xarm import XArm


class TestGripperG2Position(unittest.TestCase):
    def test_get_returns_the_position_that_was_set(self):
        arm = XArm(do_not_open=True)
        arm._stream_type = 'socket'
        arm._stream = SimpleNamespace(connected=True)
        arm.arm_cmd = MagicMock()
        arm.set_rs485_data = MagicMock(return_value=[0])
        for pos in range(85):
            arm.set_gripper_g2_position(pos, no_check=True, check_err=False)
            frame = arm.set_rs485_data.call_args[0][0]
            pulse = int.from_bytes(bytes(frame[-4:]), 'big', signed=True)
            arm.get_gripper_position = MagicMock(return_value=(0, pulse))
            self.assertEqual(arm.get_gripper_g2_position(), (0, pos))


if __name__ == '__main__':
    unittest.main()
