import logging
import math
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import xarm.x3.base as base_module
from xarm.core.config.x_config import XCONF
from xarm.core.utils.log import logger
from xarm.version import __version__
from xarm.x3.code import APIState
from xarm.x3.xarm import XArm


def _make_arm(sn, axis=6, device_type=XCONF.Robot.Type.XARM6_X4):
    arm = XArm(do_not_open=True, axis=axis, type=device_type)
    # XArm.__init__ only accepts a subset of arm types, set directly for tests
    arm._arm_type = device_type
    arm._stream_type = 'socket'
    arm._enable_report = True
    arm._check_joint_limit = True
    arm._robot_sn = sn
    arm._stream = SimpleNamespace(connected=True)
    arm.arm_cmd = MagicMock()
    return arm


def _make_robot_sn_response(robot_sn, control_box_sn):
    text = '{}\0{}\0\0'.format(robot_sn, control_box_sn)
    return [0] + [ord(c) for c in text]


class TestSnParsing(unittest.TestCase):
    def setUp(self):
        # 屏蔽测试期间预期的 SDK 日志，结束后恢复原级别
        self._logger_level = logger.level
        logger.setLevel(logging.CRITICAL + 1)

    def tearDown(self):
        logger.setLevel(self._logger_level)

    def test_get_sn_series_num(self):
        cases = [
            (None, None),
            ('', None),
            ('      ', None),
            ('XI', None),
            ('XI130', None),
            ('XI1305', 1305),
            ('XI129901234567', 1299),
            ('XI130401234567', 1304),
            ('XI130501234567', 1305),
            ('XI849912345678', 8499),
            ('XI850012345678', 8500),
            ('XI999901234567', 9999),
            ('XI²³⁴⁵', None),
            ('XI----', None),
            (b'XI130501234567', None),
            (1305, None),
        ]
        for sn, expected in cases:
            with self.subTest(sn=sn):
                self.assertEqual(_make_arm(sn)._get_sn_series_num(), expected)

    def test_get_joint_limit_device_type(self):
        cases = [
            (None, XCONF.Robot.Type.XARM6_X4),
            ('XI129901234567', XCONF.Robot.Type.XARM6_X4),
            ('XI130401234567', XCONF.Robot.Type.XARM6_X4),
            ('XI130501234567', XCONF.Robot.Type.XARM6_X4_1305),
            ('XI849912345678', XCONF.Robot.Type.XARM6_X4_1305),
            ('XI850012345678', XCONF.Robot.Type.XARM6_X4),
            ('XI999901234567', XCONF.Robot.Type.XARM6_X4),
        ]
        for sn, expected in cases:
            with self.subTest(sn=sn):
                self.assertEqual(
                    _make_arm(sn)._get_joint_limit_device_type(), expected
                )

    def test_is_out_of_joint_range_handles_missing_or_non_numeric_sn(self):
        for sn in (None, '', '      ', 'XI', 'NULL', 'XI----', 'XI²³⁴⁵'):
            with self.subTest(sn=sn):
                arm = _make_arm(sn)
                # 2.05 rad is within XARM6_X4 J2 (-2.059488, 2.094395),
                # outside XARM6_X4_1305 (-2.042035, 2.024581).
                self.assertIs(arm._is_out_of_joint_range(2.05, 1), False)
                self.assertIs(arm._is_out_of_joint_range(2.2, 1), True)

    def test_is_out_of_joint_range_uses_1305_limits_for_1305_sn(self):
        arm = _make_arm('XI130501234567')
        self.assertIs(arm._is_out_of_joint_range(2.05, 1), True)
        self.assertIs(arm._is_out_of_joint_range(1.5, 1), False)

    def test_is_out_of_joint_range_handles_1304_and_8500_series(self):
        arm = _make_arm('XI130401234567')
        self.assertIs(arm._is_out_of_joint_range(2.05, 1), False)
        self.assertIs(arm._is_out_of_joint_range(2.2, 1), True)

        arm = _make_arm('XI850012345678', device_type=XCONF.Robot.Type.XARM6_X12)
        self.assertIs(arm._is_out_of_joint_range(2.05, 1), False)
        self.assertIs(arm._is_out_of_joint_range(2.4, 1), True)

    def test_set_reduced_joint_range_handles_missing_or_non_numeric_sn(self):
        for sn in (None, '', '      ', 'XI', 'NULL', 'XI----'):
            with self.subTest(sn=sn):
                arm = _make_arm(sn)
                arm.arm_cmd.set_reduced_jrange.return_value = [0]
                joint_range = [-180, 180] * 6
                self.assertEqual(arm.set_reduced_joint_range(joint_range, is_radian=False), 0)
                self.assertEqual(arm.arm_cmd.set_reduced_jrange.call_count, 1)

    def test_set_reduced_joint_range_uses_series_limits(self):
        cases = [
            ('XI130401234567', XCONF.Robot.Type.XARM6_X4, -2.059488, 2.094395),
            ('XI130501234567', XCONF.Robot.Type.XARM6_X4, -2.042035, 2.024581),
            ('XI850012345678', XCONF.Robot.Type.XARM6_X12, -2.303834612632515, 2.303834612632515),
        ]
        for sn, device_type, j2_min, j2_max in cases:
            with self.subTest(sn=sn):
                arm = _make_arm(sn, device_type=device_type)
                arm.arm_cmd.set_reduced_jrange.return_value = [0]
                self.assertEqual(
                    arm.set_reduced_joint_range([-180, 180] * 6, is_radian=False), 0
                )
                limits = arm.arm_cmd.set_reduced_jrange.call_args[0][0]
                self.assertAlmostEqual(limits[2], j2_min, places=6)
                self.assertAlmostEqual(limits[3], j2_max, places=6)

    def test_get_tool_digital_input_handles_missing_or_non_numeric_sn(self):
        for sn in (None, '', '      ', 'XI', 'NULL', 'XI----'):
            with self.subTest(sn=sn):
                arm = _make_arm(sn)
                arm.arm_cmd.tgpio_get_digital.return_value = [0, 1, 0, 1, 0]
                code, states = arm.get_tool_digital_input(ionum=None)
                self.assertEqual(code, 0)
                self.assertEqual(states, [1, 0])

    def test_get_tool_digital_input_uses_extended_slice_for_1305_sn(self):
        arm = _make_arm('XI130501234567')
        arm.arm_cmd.tgpio_get_digital.return_value = [0, 1, 0, 1, 0]
        code, states = arm.get_tool_digital_input(ionum=None)
        self.assertEqual(code, 0)
        self.assertEqual(states, [1, 0, 1, 0])

    def test_get_tool_digital_input_boundaries(self):
        for sn, expected in [
            ('XI130401234567', [1, 0]),
            ('XI130501234567', [1, 0, 1, 0]),
        ]:
            with self.subTest(sn=sn):
                arm = _make_arm(sn)
                arm.arm_cmd.tgpio_get_digital.return_value = [0, 1, 0, 1, 0]
                code, states = arm.get_tool_digital_input(ionum=None)
                self.assertEqual(code, 0)
                self.assertEqual(states, expected)

        arm = _make_arm('XI850012345678', device_type=XCONF.Robot.Type.XARM6_X12)
        arm.arm_cmd.tgpio_get_digital.return_value = [0, 1, 0, 1, 0]
        arm.arm_cmd.tgpio_addr_r16.return_value = [0, 9]
        code, states = arm.get_tool_digital_input(ionum=None)
        self.assertEqual(code, 0)
        self.assertEqual(states, [1, 0, 9, 1, 0])

        arm = _make_arm('XI130501234567', device_type=XCONF.Robot.Type.XARM6_X9)
        arm.arm_cmd.tgpio_get_digital.return_value = [0, 1, 0, 1, 0]
        arm.arm_cmd.tgpio_addr_r16.return_value = [0, 9]
        code, states = arm.get_tool_digital_input(ionum=None)
        self.assertEqual(code, 0)
        self.assertEqual(states, [1, 0, 9])

    def test_set_servo_angle_with_non_numeric_sn_does_not_raise(self):
        for sn in (None, '      ', 'XI----', 'XI²³⁴⁵', 'XI130501234567'):
            with self.subTest(sn=sn):
                arm = _make_arm(sn)
                arm._is_sync = True
                arm._state = 0
                arm._arm_motor_enable_states = [1] * 8
                arm._stream_report = SimpleNamespace(connected=True)
                arm.arm_cmd.move_joint.return_value = [0]
                arm._check_is_ready = False
                arm._check_is_pause = False
                arm._check_cmdnum_limit = False
                arm.version_is_ge = lambda *args: True
                code = arm.set_servo_angle(angle=[0, 0, 0, 0, 0, 0], is_radian=True)
                self.assertEqual(code, 0)
                self.assertEqual(arm.arm_cmd.move_joint.call_count, 1)

    def test_get_robot_sn_handles_non_numeric_sn(self):
        cases = [
            ('XI²³⁴⁵', 'AC²³⁴⁵', False),
            ('XI----', 'AC----', False),
            ('XI130501234567', 'AC130501234567', True),
        ]
        for robot_sn, control_box_sn, expected_1300 in cases:
            with self.subTest(robot_sn=robot_sn):
                arm = _make_arm(None)
                arm.arm_cmd.get_robot_sn.return_value = _make_robot_sn_response(
                    robot_sn, control_box_sn
                )
                code, sn = arm.get_robot_sn()
                self.assertEqual(code, 0)
                self.assertEqual(sn, robot_sn)
                self.assertEqual(arm.control_box_sn, control_box_sn)
                self.assertEqual(arm._arm_type_is_1300, expected_1300)
                self.assertEqual(arm._control_box_type_is_1300, expected_1300)

    def test_check_version_handles_non_numeric_sn(self):
        cases = [
            ('XI²³⁴⁵', 'AC²³⁴⁵', False),
            ('XI130501234567', 'AC130501234567', True),
        ]
        for robot_sn, control_box_sn, expected_1300 in cases:
            with self.subTest(robot_sn=robot_sn):
                arm = _make_arm(None)
                arm._version = '6,6,{},{},v2.0.0'.format(robot_sn, control_box_sn)
                self.assertEqual(arm._check_version(), 0)
                self.assertEqual(arm._arm_type_is_1300, expected_1300)
                self.assertEqual(arm._control_box_type_is_1300, expected_1300)


    def test_get_joint_limit_device_type_uses_axis_specific_1305_type(self):
        cases = [
            (5, XCONF.Robot.Type.XARM5_X4, 'XI130501234567', XCONF.Robot.Type.XARM5_X4_1305),
            (7, XCONF.Robot.Type.XARM7_X4, 'XI130501234567', XCONF.Robot.Type.XARM7_X4_1305),
            (5, XCONF.Robot.Type.XARM5_X4, 'XI130401234567', XCONF.Robot.Type.XARM5_X4),
            (7, XCONF.Robot.Type.XARM7_X4, 'XI130401234567', XCONF.Robot.Type.XARM7_X4),
        ]
        for axis, device_type, sn, expected in cases:
            with self.subTest(axis=axis, sn=sn):
                arm = _make_arm(sn, axis=axis, device_type=device_type)
                self.assertEqual(arm._get_joint_limit_device_type(), expected)

    def test_is_out_of_joint_range_uses_1305_limits_for_5_and_7_axis(self):
        for axis, device_type in [
            (5, XCONF.Robot.Type.XARM5_X4),
            (7, XCONF.Robot.Type.XARM7_X4),
        ]:
            with self.subTest(axis=axis):
                arm = _make_arm('XI130501234567', axis=axis, device_type=device_type)
                self.assertIs(arm._is_out_of_joint_range(2.05, 1), True)
                self.assertIs(arm._is_out_of_joint_range(1.5, 1), False)

    def test_is_out_of_joint_range_early_exits(self):
        arm = _make_arm('XI130501234567')
        self.assertIs(arm._is_out_of_joint_range(math.inf, 1), False)
        self.assertIs(arm._is_out_of_joint_range(2.2, 6), False)

        arm = _make_arm('XI130501234567')
        arm._check_joint_limit = False
        self.assertIs(arm._is_out_of_joint_range(2.2, 1), False)

        arm = _make_arm('XI130501234567')
        arm._enable_report = False
        self.assertIs(arm._is_out_of_joint_range(2.2, 1), False)

    def test_is_out_of_joint_range_tolerance_boundary(self):
        arm = _make_arm('XI130501234567')
        j2_min, j2_max = XCONF.Robot.JOINT_LIMITS[6][XCONF.Robot.Type.XARM6_X4_1305][1]
        tolerance = math.radians(0.1)
        self.assertIs(arm._is_out_of_joint_range(j2_max + tolerance, 1), False)
        self.assertIs(arm._is_out_of_joint_range(j2_max + tolerance + 1e-9, 1), True)
        self.assertIs(arm._is_out_of_joint_range(j2_min - tolerance, 1), False)
        self.assertIs(arm._is_out_of_joint_range(j2_min - tolerance - 1e-9, 1), True)

    def test_set_reduced_joint_range_is_radian_true(self):
        arm = _make_arm('XI130501234567')
        arm.arm_cmd.set_reduced_jrange.return_value = [0]
        self.assertEqual(arm.set_reduced_joint_range([-1, 1] * 6, is_radian=True), 0)
        limits = arm.arm_cmd.set_reduced_jrange.call_args[0][0]
        self.assertAlmostEqual(limits[0], -1.0, places=6)
        self.assertAlmostEqual(limits[1], 1.0, places=6)
        self.assertAlmostEqual(limits[2], -1.0, places=6)
        self.assertAlmostEqual(limits[3], 1.0, places=6)

    def test_set_reduced_joint_range_normalizes_reversed_range(self):
        arm = _make_arm('XI130401234567')
        arm.arm_cmd.set_reduced_jrange.return_value = [0]
        self.assertEqual(arm.set_reduced_joint_range([10, -10] * 6, is_radian=False), 0)
        limits = arm.arm_cmd.set_reduced_jrange.call_args[0][0]
        self.assertAlmostEqual(limits[0], math.radians(-10), places=6)
        self.assertAlmostEqual(limits[1], math.radians(10), places=6)
        self.assertAlmostEqual(limits[2], math.radians(-10), places=6)
        self.assertAlmostEqual(limits[3], math.radians(10), places=6)

    def test_set_reduced_joint_range_out_of_range_does_not_send_command(self):
        arm = _make_arm('XI130501234567')
        joint_range = [-180, 180] * 6
        joint_range[2:4] = [130, 180]  # J2 exceeds the 1305 upper limit
        self.assertEqual(
            arm.set_reduced_joint_range(joint_range, is_radian=False),
            APIState.OUT_OF_RANGE,
        )
        self.assertEqual(arm.arm_cmd.set_reduced_jrange.call_count, 0)

    def test_set_reduced_joint_range_propagates_error_code(self):
        arm = _make_arm('XI130401234567')
        arm.arm_cmd.set_reduced_jrange.return_value = [3]
        self.assertEqual(arm.set_reduced_joint_range([-180, 180] * 6, is_radian=False), 3)

    def test_get_tool_digital_input_single_io(self):
        arm = _make_arm('XI130401234567')
        arm.arm_cmd.tgpio_get_digital.return_value = [0, 1, 0, 1, 0]
        arm.arm_cmd.tgpio_addr_r16.return_value = [0, 9]
        for ionum, expected in [(0, 1), (1, 0), (2, 1), (3, 1), (4, 0)]:
            with self.subTest(ionum=ionum):
                self.assertEqual(arm.get_tool_digital_input(ionum=ionum), (0, expected))
        arm.arm_cmd.tgpio_addr_r16.assert_called_once_with(0x0A12)

    def test_get_tool_digital_input_simulation_robot(self):
        arm = _make_arm('XI130501234567')
        arm._is_simulation_robot = True
        self.assertEqual(arm.get_tool_digital_input(ionum=None), (0, [0, 0, 0, 0, 0]))
        self.assertEqual(arm.get_tool_digital_input(ionum=0), (0, 0))
        self.assertEqual(arm.arm_cmd.tgpio_get_digital.call_count, 0)

    def test_get_tool_digital_input_propagates_error_code(self):
        arm = _make_arm('XI130401234567')
        arm.arm_cmd.tgpio_get_digital.return_value = [1, 1, 0]
        self.assertEqual(arm.get_tool_digital_input(ionum=None), (1, [1, 0]))

        arm = _make_arm('XI130501234567')
        arm.arm_cmd.tgpio_get_digital.return_value = [1, 1, 0, 1]
        self.assertEqual(arm.get_tool_digital_input(ionum=None), (1, [1, 0, 1]))

    def test_check_version_computes_1300_flags_independently(self):
        cases = [
            ('XI130501234567', 'AC129901234567', True, False),
            ('XI129901234567', 'AC130501234567', False, True),
        ]
        for robot_sn, control_box_sn, arm_1300, control_box_1300 in cases:
            with self.subTest(robot_sn=robot_sn, control_box_sn=control_box_sn):
                arm = _make_arm(None)
                arm._version = '6,6,{},{},v2.0.0'.format(robot_sn, control_box_sn)
                self.assertEqual(arm._check_version(), 0)
                self.assertEqual(arm._arm_type_is_1300, arm_1300)
                self.assertEqual(arm._control_box_type_is_1300, control_box_1300)

    def test_check_version_strips_control_box_sn(self):
        arm = _make_arm(None)
        arm._version = '6,6,XI130501234567, AC130501234567 ,v2.0.0'
        self.assertEqual(arm._check_version(), 0)
        self.assertEqual(arm._control_box_sn, 'AC130501234567')
        self.assertEqual(arm.control_box_sn, 'AC130501234567')
        self.assertIs(arm._control_box_type_is_1300, True)

    def test_check_version_legacy_version_string_keeps_1300_flags_false(self):
        arm = _make_arm(None)
        arm._version = 'v1.2.3'
        self.assertEqual(arm._check_version(), 0)
        self.assertEqual(arm.version_number, (1, 2, 3))
        self.assertIs(arm._arm_type_is_1300, False)
        self.assertIs(arm._control_box_type_is_1300, False)


class TestSdkVersionLog(unittest.TestCase):
    def setUp(self):
        self._logger_level = logger.level
        logger.setLevel(logging.CRITICAL + 1)
        self._sdk_version_logged = base_module._sdk_version_logged
        base_module._sdk_version_logged = False

    def tearDown(self):
        base_module._sdk_version_logged = self._sdk_version_logged
        logger.setLevel(self._logger_level)

    def test_connect_logs_sdk_version_before_failure_once_per_process(self):
        arm = XArm(do_not_open=True)
        with patch.object(base_module.origin_logger, 'info') as mock_info:
            with self.assertRaises(Exception):
                arm.connect()
            self.assertEqual(mock_info.call_count, 1)
            self.assertIn(
                'SDK_VERSION: {}'.format(__version__),
                mock_info.call_args[0][0],
            )

            # Same instance retry: already logged.
            with self.assertRaises(Exception):
                arm.connect()
            self.assertEqual(mock_info.call_count, 1)

            # Another instance in the same process: still not logged again.
            other = XArm(do_not_open=True)
            with self.assertRaises(Exception):
                other.connect()
            self.assertEqual(mock_info.call_count, 1)


if __name__ == '__main__':
    unittest.main()
