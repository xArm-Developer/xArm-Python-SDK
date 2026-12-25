import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from xarm.x3.xarm import XArm


def _make_arm(gobj):
    arm = XArm(do_not_open=True)
    arm._stream_type = 'socket'
    arm._stream = SimpleNamespace(connected=True)
    arm.arm_cmd = MagicMock()
    arm.checkset_modbus_baud = MagicMock(return_value=0)
    # status register: gOBJ, gSTA=3 (activation completed), gACT=1; no fault
    response = [0x09, 0x03, 0x06, gobj << 6 | 0x31, 0, 0, 0, 0, 0]
    arm.set_rs485_data = MagicMock(return_value=(0, response))
    return arm


class TestRobotiqCatch(unittest.TestCase):
    def test_object_detected(self):
        for gobj in (1, 2):
            self.assertTrue(_make_arm(gobj).check_robotiq_is_catch(timeout=0.2))

    def test_position_reached_without_object(self):
        self.assertFalse(_make_arm(3).check_robotiq_is_catch(timeout=0.2))

    def test_motion_completed_without_detection_check(self):
        self.assertEqual(_make_arm(3).robotiq_wait_motion_completed(timeout=0.2), 0)


if __name__ == '__main__':
    unittest.main()
