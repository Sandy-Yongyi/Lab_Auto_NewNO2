import unittest
from pathlib import Path

from model.motionplan.motionutil.MachineAxisMap import LIDAR_AXIS_MAP, apply_to_axis_list, get_axis_map, get_axis_position_limits, get_axis_safe_pos, get_axis_speed_limit
from model.MovingFrameData import AXIS_LIST_COUNT, AxisData, SendMovingFrameData, create_axis_list
from model.utils.TomlLoader import TomlLoader


class ProjectAxisMapTests(unittest.TestCase):
    def test_all_z_strokes_start_at_configured_safe_position(self):
        devices = TomlLoader.load("model/tomls/MachineConfig1.toml")
        for cfg in devices.values():
            if "z" not in cfg["axis_type"]:
                continue
            cfg["safe_pos"][0] = 240
            cfg["max_limit_pos"][0] = 2000
            self.assertEqual((240, 2240), get_axis_position_limits(cfg, "z"))
            axes = create_axis_list()
            index = get_axis_map(cfg["type"], cfg["install_orietation"])["z"]
            for target, expected in ((0, 240), (1600, 1600), (5400, 2240)):
                apply_to_axis_list({"z": AxisData(Pos=target, Speed=100)}, cfg, axes)
                self.assertEqual(expected, axes[index].Pos)

    def test_all_strategies_match_plc_axis_slots(self):
        expected_starts = (0, 5, 30, 37, 39, 44, 69, 76)
        paths = sorted(Path("model/tomls").glob("MachineConfig[123].toml"))
        self.assertEqual(3, len(paths))
        for path in paths:
            with self.subTest(path=path):
                devices = TomlLoader.load(str(path))
                self.assertEqual(len(expected_starts), len(devices))
                actual_indices = []
                for sn, start in enumerate(expected_starts):
                    cfg = devices[str(sn)]
                    axis_map = get_axis_map(cfg["type"], cfg["install_orietation"])
                    expected = dict(zip(cfg["axis_type"], range(start, start + len(cfg["axis_type"]))))
                    self.assertEqual(expected, axis_map)
                    actual_indices.extend(axis_map.values())
                self.assertEqual(list(range(AXIS_LIST_COUNT)), actual_indices)
        self.assertEqual({}, LIDAR_AXIS_MAP)

    def test_rotation_axes_use_independent_configuration(self):
        cfg = dict(type="in_rotate", min_limit_pos=[0, 0, 0, -90, -120], max_limit_pos=[1500, 1200, 1500, 90, 120],
                   max_limit_speed=[250, 500, 500, 100, 150], safe_pos=[0, 0, 0, 10, 20])
        self.assertEqual((-90, 90), get_axis_position_limits(cfg, "r1"))
        self.assertEqual((-120, 120), get_axis_position_limits(cfg, "r2"))
        self.assertEqual(100, get_axis_speed_limit(cfg, "r1"))
        self.assertEqual(150, get_axis_speed_limit(cfg, "r2"))
        self.assertEqual(10, get_axis_safe_pos(cfg, "r1"))
        self.assertEqual(20, get_axis_safe_pos(cfg, "r2"))

    def test_site_commands_use_configured_limits_and_slots(self):
        devices = TomlLoader.load("model/tomls/MachineConfig2.toml")
        frame = SendMovingFrameData()
        for cfg in devices.values():
            commands = {name: AxisData(Pos=-30000 if name.startswith("r") else 30000, Speed=30000, Status=3) for name in cfg["axis_type"]}
            apply_to_axis_list(commands, cfg, frame.AxisList)

        expected_half = [(0, 250), (1200, 500), (1500, 500), (-180, 150), (-180, 150)]
        expected_half += [(0, 250), *([(1200, 500), (1500, 500), (-180, 150)] * 8)]
        expected_half += [(5000, 250), *([(1200, 500), (1500, 500), (-180, 150)] * 2)]
        expected_half += [(1500, 500), (1200, 500)]
        raw = frame.to_bytes()
        self.assertEqual(498, len(raw))
        decoded, _ = SendMovingFrameData.from_bytes(raw)
        self.assertEqual(expected_half * 2, [(axis.Pos, axis.Speed) for axis in decoded.AxisList])
        self.assertTrue(all(axis.Status == 3 for axis in decoded.AxisList))

    def test_missing_limit_leaves_device_axes_untouched(self):
        cfg = TomlLoader.load("model/tomls/MachineConfig2.toml")["0"]
        cfg["max_limit_speed"] = cfg["max_limit_speed"][:-1]
        axes = create_axis_list()
        with self.assertRaises(ValueError):
            apply_to_axis_list({"z": AxisData(Pos=50, Speed=30), "r2": AxisData(Pos=20, Speed=10)}, cfg, axes)
        self.assertEqual(create_axis_list(), axes)
