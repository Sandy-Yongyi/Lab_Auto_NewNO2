import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from model.motionplan.BasePositionConfig import BASE_TYPES, SIDES, base_pairs, normalize_targets, rail_ends, save_base_positions, validate_base_files
from model.motionplan.motionutil.MachineAxisMap import get_axis_position_limits
from model.utils.TomlLoader import TomlLoader


class BasePositionConfigTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.path = Path(temporary.name) / "MachineConfig2.toml"
        self.path.write_bytes(Path("model/tomls/MachineConfig2.toml").read_bytes())
        self.config = TomlLoader.load(self.path)

    def test_pairs_follow_plc_order_for_every_strategy(self):
        for strategy in (1, 2, 3):
            config = TomlLoader.load(f"model/tomls/MachineConfig{strategy}.toml")
            pairs = base_pairs(config)
            self.assertEqual((5000, 5000), rail_ends(pairs))
            self.assertEqual(((0, 0), (0, 0), (5000, 5000)), tuple(tuple(device["max_limit_pos"][0] for device in pair) for pair in pairs))
            self.assertEqual(((0, 4), (1, 5), (2, 6)), tuple(tuple(device["sn"] for device in pair) for pair in pairs))
            for kind, pair in zip(BASE_TYPES, pairs):
                self.assertEqual(SIDES, tuple(device["install_orietation"] for device in pair))
                self.assertTrue(all(device["type"] == kind for device in pair))

    def test_malformed_layout_limits_and_speeds_are_rejected(self):
        for sn, key, value in (("0", "sn", False), ("1", "type", "xn_updown"), ("6", "install_orietation", "left"), ("3", "axis_type", ["y"]), ("7", "safe_pos", [0]),
                               ("0", "z_position", None), ("4", "max_limit_pos", [32768, 500, 500]), ("5", "min_limit_pos", [5, 0, 0]), ("2", "z_zeroing_speed", 0)):
            with self.subTest(sn=sn, key=key), self.assertRaises(ValueError):
                base_pairs({**self.config, sn: {**self.config[sn], key: value}})
        del self.config["7"]
        with self.assertRaises(ValueError):
            base_pairs(self.config)

    def test_normalization_checks_both_sides_before_and_after_clamping(self):
        self.assertEqual((200, 200, 200), normalize_targets(self.config, [1000, 900, 200]))
        self.assertEqual((100, 200, 200), normalize_targets(self.config, (100, 300, 200)))
        self.config["6"]["max_limit_pos"][0] = 900
        self.config["6"]["safe_pos"][0] = 100
        self.config["5"]["safe_pos"][0] = 100
        self.config["4"]["safe_pos"][0] = 100
        self.config["4"]["min_limit_pos"][0] = 50
        self.assertEqual((50, 1000, 1000), normalize_targets(self.config, (50, 1000, 1000)))
        for targets in (None, [0, 0], [0, 1, 2, 3], [False, 0, 0], [50, 50.0, 70], [1001, 600, 600], [50, 40, 60], [-1, 0, 0]):
            with self.subTest(targets=targets), self.assertRaises(ValueError):
                normalize_targets(self.config, targets)

    def test_full_stroke_remains_available_for_subsequent_adjustments(self):
        validate_base_files(self.path, self.config)
        for target in (1000, 3500, 5000, 0):
            config = TomlLoader.load(self.path)
            save_base_positions(self.path, config, (target,) * 3)
            for pair, stroke in zip(base_pairs(TomlLoader.load(self.path)), (0, 0, 5000 - target)):
                for device in pair:
                    self.assertEqual(target, device["safe_pos"][0])
                    self.assertEqual(stroke, device["max_limit_pos"][0])
                    self.assertEqual(self.config[str(device["sn"])]["z_position"], device["z_position"])

    def test_shared_rail_gaps_in_all_strategies_after_repeated_saves(self):
        paths = [self.path, *self.copy_other_strategies()]
        for targets, strokes in (((0, 1000, 3000), (1000, 2000, 2000)), ((1200, 2200, 5000), (1000, 2800, 0)), ((0, 0, 0), (0, 0, 5000))):
            save_base_positions(self.path, TomlLoader.load(self.path), targets)
            for path in paths:
                pairs = base_pairs(TomlLoader.load(path))
                self.assertEqual((5000, 5000), rail_ends(pairs))
                for pair, target, stroke in zip(pairs, targets, strokes):
                    for device in pair:
                        self.assertEqual(stroke, device["max_limit_pos"][0])
                        self.assertEqual((target, target + stroke), get_axis_position_limits(device, "z"))

    def test_preserves_unrelated_edits_comments_and_other_axes(self):
        content = self.path.read_bytes().replace(b"x_position = 1085", b"x_position = 1087  # onsite adjustment")
        self.path.write_bytes(content)
        expected = TomlLoader.load(self.path)
        save_base_positions(self.path, self.config, (100, 200, 300))
        for pair, target, stroke in zip(base_pairs(expected), (100, 200, 300), (100, 100, 4700)):
            for device in pair:
                device["safe_pos"][0] = target
                device["max_limit_pos"][0] = stroke
        self.assertEqual(expected, TomlLoader.load(self.path))
        self.assertIn(b"x_position = 1087  # onsite adjustment", self.path.read_bytes())
        self.assertIn(b"# Z, Y, X, R1, R2", self.path.read_bytes())
        self.assertEqual(0, self.config["0"]["safe_pos"][0])

    def test_changed_limits_or_write_failure_never_overwrite_original(self):
        original = self.path.read_bytes()
        self.config["6"]["max_limit_pos"][0] -= 1
        with self.assertRaises(ValueError):
            validate_base_files(self.path, self.config)
        with self.assertRaises(ValueError):
            save_base_positions(self.path, self.config, (100, 200, 300))
        self.assertEqual(original, self.path.read_bytes())
        with patch("os.replace", side_effect=PermissionError), self.assertRaises(PermissionError):
            save_base_positions(self.path, TomlLoader.load(self.path), (100, 200, 300))
        self.assertEqual(original, self.path.read_bytes())
        self.assertEqual([self.path], list(self.path.parent.iterdir()))

    def copy_other_strategies(self):
        paths = [self.path.with_name(f"MachineConfig{code}.toml") for code in (1, 3)]
        for path in paths:
            path.write_bytes((Path("model/tomls") / path.name).read_bytes())
        return paths

    def test_strategies_follow_shared_bases_and_keep_individual_settings(self):
        first, third = self.copy_other_strategies()
        top = {"safe_pos": [200, 0, 0, 0], "max_limit_pos": [4800, 1200, 1500, 180]}
        TomlLoader.save({"0": {"z_zeroing_speed": 75}, "1": {"max_limit_pos": [200, 1200, 1500, 180]}, "2": top}, first)
        before = {path: TomlLoader.load(path) for path in (first, self.path, third)}
        with patch("tomlkit.parse", side_effect=AssertionError("运动前无需解析注释")):
            validate_base_files(self.path, self.config)
        save_base_positions(self.path, self.config, (1000, 1200, 1500))
        for path, expected in before.items():
            for pair, target, stroke in zip(base_pairs(expected), (1000, 1200, 1500), (200, 300, 3500)):
                for device in pair:
                    device["safe_pos"][0] = target
                    device["max_limit_pos"][0] = stroke
            self.assertEqual(expected, TomlLoader.load(path))
            validate_base_files(path, expected)

    def test_differing_physical_limits_reject_all_writes(self):
        first, third = self.copy_other_strategies()
        for change in ({"z_position": 3001}, {"min_limit_pos": [-1, 0, 0, -180]}, {"max_limit_pos": [4900, 1200, 1500, 180]}):
            with self.subTest(change=change):
                third.write_bytes((Path("model/tomls") / third.name).read_bytes())
                TomlLoader.save({"6": change}, third)
                before = {path: path.read_bytes() for path in (self.path, first, third)}
                with self.assertRaisesRegex(ValueError, third.name):
                    validate_base_files(self.path, self.config)
                with self.assertRaisesRegex(ValueError, third.name):
                    save_base_positions(self.path, self.config, (100, 200, 300))
                self.assertEqual(before, {path: path.read_bytes() for path in before})

    def test_last_replace_failure_rolls_back_both_prior_files(self):
        first, third = self.copy_other_strategies()
        before = {path: path.read_bytes() for path in (self.path, first, third)}
        replace = os.replace

        def fail_last(source, destination):
            if destination == third:
                self.assertNotEqual(before[first], first.read_bytes())
                self.assertNotEqual(before[self.path], self.path.read_bytes())
                raise PermissionError("文件只读")
            replace(source, destination)

        with patch("os.replace", side_effect=fail_last), self.assertRaisesRegex(OSError, third.name):
            save_base_positions(self.path, self.config, (100, 200, 300))
        self.assertEqual(before, {path: path.read_bytes() for path in self.path.parent.iterdir()})

    def test_rollback_reports_concurrent_edit_and_restores_remaining_files(self):
        first, third = self.copy_other_strategies()
        original = self.path.read_bytes()
        replace = os.replace

        def edit_first_then_fail(source, destination):
            if destination == third:
                first.write_bytes(first.read_bytes() + b"\n# concurrent edit")
                raise PermissionError("文件只读")
            replace(source, destination)

        with patch("os.replace", side_effect=edit_first_then_fail), self.assertRaisesRegex(OSError, f"未能恢复 {first.name}"):
            save_base_positions(self.path, self.config, (100, 200, 300))
        self.assertTrue(first.read_bytes().endswith(b"# concurrent edit"))
        self.assertEqual(original, self.path.read_bytes())
