from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from xarm.core.config.x_config import XCONF
from xarm.x3.xarm import XArm


def _make_arm(sn, axis=6, device_type=XCONF.Robot.Type.XARM6_X4):
    arm = XArm(do_not_open=True, axis=axis, type=device_type)
    arm._stream_type = 'socket'
    arm._enable_report = True
    arm._check_joint_limit = True
    arm._robot_sn = sn
    arm._stream = SimpleNamespace(connected=True)
    arm.arm_cmd = MagicMock()
    return arm


@pytest.mark.parametrize('sn', [None, '', '      ', 'XI', 'NULL', 'XI----', 'XI²³⁴⁵'])
def test_is_out_of_joint_range_handles_missing_or_non_numeric_sn(sn):
    arm = _make_arm(sn)
    # 2.05 rad is within XARM6_X4 J2 (-2.059488, 2.094395),
    # outside XARM6_X4_1305 (-2.042035, 2.024581).
    assert arm._is_out_of_joint_range(2.05, 1) is False
    assert arm._is_out_of_joint_range(2.2, 1) is True


def test_is_out_of_joint_range_uses_1305_limits_for_1305_sn():
    arm = _make_arm('XI130501234567')
    assert arm._is_out_of_joint_range(2.05, 1) is True
    assert arm._is_out_of_joint_range(1.5, 1) is False


@pytest.mark.parametrize('sn', [None, '', '      ', 'XI', 'NULL', 'XI----'])
def test_set_reduced_joint_range_handles_missing_or_non_numeric_sn(sn):
    arm = _make_arm(sn)
    arm.arm_cmd.set_reduced_jrange.return_value = [0]
    joint_range = [-180, 180] * 6
    assert arm.set_reduced_joint_range(joint_range, is_radian=False) == 0
    arm.arm_cmd.set_reduced_jrange.assert_called_once()


@pytest.mark.parametrize('sn', [None, '', '      ', 'XI', 'NULL', 'XI----'])
def test_get_tool_digital_input_handles_missing_or_non_numeric_sn(sn):
    arm = _make_arm(sn)
    arm.arm_cmd.tgpio_get_digital.return_value = [0, 1, 0, 1, 0]
    code, states = arm.get_tool_digital_input(ionum=None)
    assert code == 0
    assert states == [1, 0]


def test_get_tool_digital_input_uses_extended_slice_for_1305_sn():
    arm = _make_arm('XI130501234567')
    arm.arm_cmd.tgpio_get_digital.return_value = [0, 1, 0, 1, 0]
    code, states = arm.get_tool_digital_input(ionum=None)
    assert code == 0
    assert states == [1, 0, 1, 0]


def test_set_servo_angle_with_non_numeric_sn_does_not_raise():
    arm = _make_arm('      ')
    arm._is_sync = True
    arm._state = 0
    arm._arm_motor_enable_states = [1] * 8
    arm._stream_report = SimpleNamespace(connected=True)
    arm.arm_cmd.move_gohome = MagicMock()
    arm.arm_cmd.move_joint.return_value = [0]
    arm._check_is_ready = False
    arm._check_is_pause = False
    arm._check_cmdnum_limit = False
    arm.version_is_ge = lambda *args: True
    code = arm.set_servo_angle(angle=[0, 0, 0, 0, 0, 0], is_radian=True)
    assert code == 0
    arm.arm_cmd.move_joint.assert_called_once()
