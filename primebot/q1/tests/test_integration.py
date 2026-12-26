"""Validate entry composition without starting ROS or robot workers."""
import ast
from functools import partial
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

Q1 = Path(__file__).resolve().parents[1]


class IntegratedEntryContract(unittest.TestCase):
    def build(self, path, function_name, **extra):
        tree = ast.parse(path.read_text())
        function = next(n for n in tree.body
                        if isinstance(n, ast.FunctionDef) and n.name == function_name)
        names = ("BatteryCard", "JointsCard", "ExpressionCard", "LedCard", "MicCard",
                 "PresetPosturesCard", "VendorLink", "LocoCard", "WaistCard", "LocoStateCard",
                 "CameraRgbCard", "VisionCaptureCard", "ActionRecordingCard", "NativeTtsCard", "LocoServoCard")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        # Cards whose attributes are read need named objects instead of strings.
        scope['MicCard'].from_ros = Mock(
            return_value=type('MicCard', (), {'pulse_server': None, 'source': None})())
        scope['LocoStateCard'] = Mock(
            return_value=type('LocoStateCard', (), {'samples': 'samples'})())
        scope['ImuCard'] = Mock(
            return_value=type('ImuCard', (), {'samples': object()})())
        scope['partial'] = partial
        scope['run_link'] = Mock()
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}, **extra}, "test_q1", ros)
        return result, scope

    def test_dashboard_registers_upstream_cards_and_the_new_pair(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        vendor_target = constructors["VendorLink"].call_args.kwargs["target"]
        imu = result.pop(1)
        self.assertIs(imu, constructors["ImuCard"].return_value)
        self.assertIs(vendor_target.keywords["imu_output"], imu.samples)
        self.assertEqual([type(x).__name__ if not isinstance(x, str) else x for x in result],
                         ["LocoStateCard", "BatteryCard", "LedCard", "PresetPosturesCard",
                          "ActionRecordingCard", "NativeTtsCard", "MicCard", "LocoCard", "LocoServoCard", "WaistCard", "JointsCard", "ExpressionCard",
                          "CameraRgbCard", "VisionCaptureCard"])
        constructors["ActionRecordingCard"].assert_called_once_with(17, motion_link=constructors["VendorLink"].return_value)
        constructors["NativeTtsCard"].assert_called_once_with(constructors["VendorLink"].return_value)
        self.assertFalse(vendor_target.keywords["servo_live"])
        self.assertIs(constructors["LocoServoCard"].call_args.args[-1], False)

    def test_explicit_servo_switches_cannot_enable_vendor_by_accident(self):
        for config, registered, live in (
            ({"enabled": False, "allow_live": True}, False, False),
            ({"enabled": "false"}, False, False), (None, False, False),
            ({}, True, False), ({"allow_live": "true"}, True, False),
            ({"enabled": True, "allow_live": True}, True, True),
        ):
            with self.subTest(config=config):
                result, constructors = self.build(Q1 / "main.py", "build_plugins", loco_servo=config)
                self.assertEqual("LocoServoCard" in result, registered)
                target = constructors["VendorLink"].call_args.kwargs["target"]
                self.assertIs(target.keywords["servo_live"], live)
                if registered:
                    self.assertIs(constructors["LocoServoCard"].call_args.args[-1], live)
                else:
                    constructors["LocoServoCard"].assert_not_called()

    def test_jetson_serves_both_new_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        self.assertEqual(result, ["JointsCard", "ExpressionCard"])
        constructors["BatteryCard"].assert_not_called()
        constructors["ExpressionCard"].assert_called_once_with(17)


if __name__ == "__main__":
    unittest.main()
