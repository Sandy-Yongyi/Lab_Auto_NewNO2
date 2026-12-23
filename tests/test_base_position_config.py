import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from model.motionplan.BasePositionConfig import BASE_TYPES, SIDES, base_pairs, base_settings_match, normalize_targets, rail_ends, save_base_positions, validate_base_files
from model.motionplan.motionutil.MachineAxisMap import get_axis_position_limits
from model.utils.TomlLoader import TomlLoader


def _copy_with_bases_at_zero(path: Path) -> None:
    """只重置临时副本的 Z 安全位和行程，不依赖上一次现场调整的位置。"""
    path.write_bytes((Path("model/tomls") / path.name).read_bytes())
    changes = {}
    for pair, stroke in zip(base_pairs(TomlLoader.load(path)), (0, 0, 5000)):
        for device in pair:
            changes[str(device["sn"])] = {"safe_pos": [0, *device["safe_pos"][1:]], "max_limit_pos": [stroke, *device["max_limit_pos"][1:]]}
    TomlLoader.save(changes, path)


class BasePositionConfigTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.path = Path(temporary.name) / "MachineConfig2.toml"
        _copy_with_bases_at_zero(self.path)
        self.config = TomlLoader.load(self.path)

    def test_pairs_follow_plc_order_for_every_strategy(self):
        for strategy in (1, 2, 3):
            config = TomlLoader.load(f"model/tomls/MachineConfig{strategy}.toml")
            pairs = base_pairs(config)
            self.assertEqual((5000, 5000), rail_ends(pairs))
            for devices in zip(*pairs):
                inner, side, top = (device["safe_pos"][0] for device in devices)
                self.assertEqual((side - inner, top - side, 5000 - top), tuple(device["max_limit_pos"][0] for device in devices))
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

    def test_normalization_checks_both_sides_without_clamping(self):
        for invalid in ([1000, 900, 200], (100, 300, 200), (0, 2000, 200)):
            with self.subTest(targets=invalid), self.assertRaisesRegex(ValueError, "不符合"):
                normalize_targets(self.config, invalid)
        self.config["6"]["max_limit_pos"][0] = 900
        self.config["6"]["safe_pos"][0] = 100
        self.config["5"]["safe_pos"][0] = 100
        self.config["4"]["safe_pos"][0] = 100
        self.config["4"]["min_limit_pos"][0] = 50
        self.assertEqual(((50, 50), (1000, 1000), (1000, 1000)), normalize_targets(self.config, (50, 1000, 1000)))
        self.assertEqual(((0, 80), (3000, 80), (3000, 1000)), normalize_targets(self.config, [[0, 80], [3000, 80], [3000, 1000]]))
        with self.assertRaisesRegex(ValueError, "设备 4"):
            normalize_targets(self.config, ((0, 1001), (100, 80), (5000, 1000)))
        with self.assertRaisesRegex(ValueError, "右侧.*内翻转.*侧面云雀"):
            normalize_targets(self.config, ((0, 50), (100, 40), (5000, 1000)))
        for targets in (None, [0, 0], [0, 1, 2, 3], [False, 0, 0], [50, 50.0, 70], [1001, 600, 600], [50, 40, 60], [-1, 0, 0]):
            with self.subTest(targets=targets), self.assertRaises(ValueError):
                normalize_targets(self.config, targets)

    def test_invalid_paired_targets_never_write_any_strategy(self):
        before = {path: path.read_bytes() for path in (self.path, *self.copy_other_strategies())}
        for invalid in (None, 10, (10,), (0, 1, 2), (1, None), (False, 1), ("2", 3), (2, 3.5), (-1, 2), (5001, 2), (1, 5001)):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                save_base_positions(self.path, self.config, ((0, 0), invalid, (500, 700)))
        for invalid in (((0, 0), (2000, 100), (200, 700)), ((0, 0), (200, 2000), (300, 200)), ((100, 900), (200, 100), (300, 200))):
            with self.subTest(targets=invalid), self.assertRaisesRegex(ValueError, "不符合"):
                save_base_positions(self.path, self.config, invalid)
        self.assertEqual(before, {path: path.read_bytes() for path in before})

    def test_independent_adjustments_persist_both_rails_and_match_only_all_six_axes(self):
        paths = [self.path, *self.copy_other_strategies()]
        targets = ((1000, 100), (2500, 100), (4200, 2000))
        self.assertEqual(targets, normalize_targets(self.config, targets))
        save_base_positions(self.path, self.config, targets)
        for path in paths:
            pairs = base_pairs(TomlLoader.load(path))
            self.assertTrue(base_settings_match(pairs, targets, targets))
            self.assertFalse(base_settings_match(pairs, ((1000, 90), *targets[1:]), targets))
            self.assertFalse(base_settings_match(pairs, targets, ()))
            for devices, positions, strokes in zip(pairs, targets, ((1500, 0), (1700, 1900), (800, 3000))):
                self.assertEqual(positions, tuple(device["safe_pos"][0] for device in devices))
                self.assertEqual(strokes, tuple(device["max_limit_pos"][0] for device in devices))
            pairs[1][1]["max_limit_pos"][0] -= 1
            self.assertFalse(base_settings_match(pairs, targets, targets))

        # 仅右侧再次调整，左侧的安全位、行程和零点都应保持不变。
        snapshots = {path: TomlLoader.load(path) for path in paths}
        updated = ((1000, 300), (2500, 800), (4200, 5000))
        save_base_positions(paths[1], TomlLoader.load(paths[1]), updated)
        for path, expected in snapshots.items():
            config = TomlLoader.load(path)
            for sn in ("0", "1", "2"):
                self.assertEqual(expected[sn], config[sn])
            self.assertTrue(base_settings_match(base_pairs(config), updated, updated))
            self.assertEqual((500, 4200, 0), tuple(config[sn]["max_limit_pos"][0] for sn in ("4", "5", "6")))

    def test_position_tolerance_applies_to_all_six_measurements_but_not_settings(self):
        targets = ((1000, 200), (1500, 1000), (2200, 1700))
        save_base_positions(self.path, self.config, targets)
        pairs = base_pairs(TomlLoader.load(self.path))
        actual = ((990, 210), (1502, 997), (2200, 1690))
        self.assertTrue(base_settings_match(pairs, actual, targets, tolerance=10))
        self.assertFalse(base_settings_match(pairs, (*actual[:2], (2200, 1689)), targets, tolerance=10))
        self.assertFalse(base_settings_match(pairs, actual, targets, tolerance=9.5))
        self.assertFalse(base_settings_match(pairs, actual, targets))
        for incomplete in ((), actual[:2], (*actual[:2], (2200,)), (*actual[:2], (2200, None))):
            self.assertFalse(base_settings_match(pairs, incomplete, targets, tolerance=10))
        pairs[1][0]["safe_pos"][0] += 1
        self.assertFalse(base_settings_match(pairs, actual, targets, tolerance=10))
        pairs[1][0]["safe_pos"][0] -= 1
        pairs[1][0]["max_limit_pos"][0] -= 1
        self.assertFalse(base_settings_match(pairs, actual, targets, tolerance=10))

    def test_each_side_uses_its_own_rail_end_when_saving_and_reloading(self):
        self.config["6"]["max_limit_pos"][0] = 3500
        TomlLoader.save(self.config, self.path)
        targets = ((0, 600), (2400, 2000), (4500, 2800))
        save_base_positions(self.path, self.config, targets)
        saved = TomlLoader.load(self.path)
        self.assertEqual((5000, 3500), rail_ends(base_pairs(saved)))
        self.assertEqual((500, 700), (saved["2"]["max_limit_pos"][0], saved["6"]["max_limit_pos"][0]))
        self.assertEqual(targets, normalize_targets(saved, targets))
        with self.assertRaisesRegex(ValueError, "右侧设备 6"):
            normalize_targets(saved, ((0, 600), (2400, 2000), (4500, 3501)))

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
            _copy_with_bases_at_zero(path)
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
        original = third.read_bytes()
        for change in ({"z_position": 3001}, {"min_limit_pos": [-1, 0, 0, -180]}, {"max_limit_pos": [4900, 1200, 1500, 180]}):
            with self.subTest(change=change):
                third.write_bytes(original)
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
