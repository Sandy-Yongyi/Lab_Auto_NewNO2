import unittest
from unittest.mock import patch

from model.MovingFrameData import ReceiveMovingFrameData
from model.motionplan.complete_workpiece.MotionXNSidePlanning import MotionXNSidePlanning
from model.motionplan.motionutil.MachineAxisMap import get_axis_map, get_axis_safe_pos
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.motionplan.motionutil.MotionUtil import MotionUtil
from model.utils.TomlLoader import TomlLoader


class MotionToTargetTests(unittest.TestCase):
    def setUp(self):
        self.cfg = TomlLoader.load("model/tomls/MachineConfig1.toml")
        self.spray = {"spray_pos_tolerance": 20, "r_tolerance": 2}
        self.plc = ReceiveMovingFrameData()

    def _origin_commands(self, planner: MotionToTarget, cfg, runtime_cfg):
        commands, ready = planner.move_to_origin_safe(cfg, runtime_cfg, self.plc)
        if commands is None:
            self.fail("未生成回安全位的轴指令")
        return commands, ready

    def test_each_device_uses_degrees_for_rotation_and_mm_for_linear_axes(self):
        planner = MotionToTarget(spray_cfg=self.spray)
        for cfg in self.cfg.values():
            axes = get_axis_map(cfg["type"], cfg["install_orietation"])
            for name, index in axes.items():
                self.plc.AxisList[index].Pos = get_axis_safe_pos(cfg, name)
            for name, index in axes.items():
                with self.subTest(sn=cfg["sn"], axis=name):
                    axis = self.plc.AxisList[index]
                    safe = axis.Pos
                    axis.Pos = safe + (2 if name.startswith("r") else 20)
                    self.assertTrue(planner.move_to_origin_safe(cfg, {}, self.plc)[1])
                    axis.Pos += 1
                    self.assertFalse(planner.move_to_origin_safe(cfg, {}, self.plc)[1])
                axis.Pos = safe

    def test_partial_return_and_upper_limit_checks_apply_axis_tolerance_and_require_feedback(self):
        planner = MotionToTarget(spray_cfg=self.spray)
        util = MotionUtil(spray_cfg=self.spray)
        cfg = self.cfg["0"]
        axes = get_axis_map("in_rotate", "left")
        for name, check in (("x", planner._check_x_axes_arrived_by_type), ("y", planner._check_y_axes_arrived_by_type)):
            self.plc.AxisList[axes[name]].Pos = get_axis_safe_pos(cfg, name) + 20
            self.assertTrue(check(cfg, self.plc))
            self.plc.AxisList[axes[name]].Pos += 1
            self.assertFalse(check(cfg, self.plc))
            with patch.object(self.plc, "AxisList", []):
                self.assertFalse(check(cfg, self.plc))
                self.assertFalse(planner.move_x_axes_to_target(cfg, self.plc, 0, 100)[1])
        for name, limit, tolerance in (("x", cfg["max_limit_pos"][2], 20), ("r1", cfg["max_limit_pos"][3], 2)):
            self.plc.AxisList[axes[name]].Pos = limit - tolerance
            self.assertTrue(util.is_axis_at_upper_limit(cfg, self.plc, name))
            self.plc.AxisList[axes[name]].Pos -= 1
            self.assertFalse(util.is_axis_at_upper_limit(cfg, self.plc, name))

    def test_default_return_keeps_z_safe_target_and_switches_speed_after_last_x_retracts(self):
        planner = MotionToTarget(spray_cfg=self.spray)
        for cfg in self.cfg.values():
            axes = get_axis_map(cfg["type"], cfg["install_orietation"])
            if "z" not in axes or cfg["type"] in ("in_rotate", "out_rotate"):
                continue
            with self.subTest(sn=cfg["sn"]):
                cfg["safe_pos"][:3] = [-100, 30, 70]
                cfg["max_limit_pos"][0] = 1500
                for name, index in axes.items():
                    self.plc.AxisList[index].Pos = get_axis_safe_pos(cfg, name)
                self.plc.AxisList[axes["z"]].Pos = 350
                last_x = self.plc.AxisList[max(index for name, index in axes.items() if name.startswith("x"))]
                self.plc.ChainSpeed = 45
                for status, position, speed in (("moving_forward", 91, 45), ("stopped", 91, 0), ("stopped", 90, 85)):
                    self.plc.ChainStatus = status
                    last_x.Pos = position
                    commands, ready = self._origin_commands(planner, cfg, {"z_zeroing_speed": 85})
                    self.assertFalse(ready)
                    self.assertEqual((-100, speed), (commands["z"].Pos, commands["z"].Speed))

    def test_rotation_keeps_y_first_and_never_treats_missing_x_as_zero(self):
        cfg = self.cfg["0"]
        cfg["max_limit_pos"][0] = 1000
        axes = get_axis_map("in_rotate", "left")
        planner = MotionToTarget(spray_cfg=self.spray)
        self.plc.ChainStatus = "moving_forward"
        self.plc.ChainSpeed = 45
        for name, position in (("z", 200), ("x", 400), ("y", 300), ("r1", 90)):
            self.plc.AxisList[axes[name]].Pos = position
        commands, _ = self._origin_commands(planner, cfg, {})
        self.assertEqual((0, 400, 90), tuple(commands[name].Pos for name in ("y", "x", "r1")))
        self.assertEqual((200, 45), (commands["z"].Pos, commands["z"].Speed))
        self.plc.AxisList[axes["y"]].Pos = 0
        commands, _ = self._origin_commands(planner, cfg, {"z_zeroing_speed": 85})
        self.assertEqual((0, 85), (commands["z"].Pos, commands["z"].Speed))
        feedback = [None if index == axes["x"] else axis for index, axis in enumerate(self.plc.AxisList)]
        with patch.object(self.plc, "AxisList", feedback):
            commands, ready = self._origin_commands(planner, cfg, {})
        self.assertFalse(ready)
        self.assertEqual((200, 0), (commands["z"].Pos, commands["z"].Speed))

    def test_complete_side_waits_for_x_before_moving_to_mode_position(self):
        cfg = self.cfg["1"]
        cfg["max_limit_pos"][0] = 1500
        cfg["safe_pos"][:3] = [100, 30, 70]
        side = MotionXNSidePlanning(spray_cfg=self.spray)
        axes = get_axis_map("xn_side", "left")
        self.plc.ChainStatus = "moving_forward"
        self.plc.ChainSpeed = 45
        for name, index in axes.items():
            self.plc.AxisList[index].Pos = get_axis_safe_pos(cfg, name)
        ctx = dict(machine_cfg=cfg, runtime_cfg={"z_spray_position": 500, "z_zeroing_speed": 85}, plc_data=self.plc, spray_mode="flat")
        for position, target, speed in ((350, 1600, 45), (70, 500, 85)):
            self.plc.AxisList[axes["x8"]].Pos = position
            for commands, ready in (side._build_safe_axes_for_z_target(ctx, 500), side._move_to_mode_safe(ctx)):
                self.assertFalse(ready)
                self.assertEqual((target, speed), (commands["z"].Pos, commands["z"].Speed))

    def test_complete_side_checks_r_at_both_mode_return_points(self):
        cfg = self.cfg["1"]
        cfg["max_limit_pos"][0] = 2000
        cfg["safe_pos"][3] = -15
        side = MotionXNSidePlanning(spray_cfg=self.spray)
        axes = get_axis_map("xn_side", "left")
        for name, index in axes.items():
            self.plc.AxisList[index].Pos = get_axis_safe_pos(cfg, name)
        self.plc.AxisList[axes["z"]].Pos = 500
        ctx = dict(machine_cfg=cfg, runtime_cfg={"z_spray_position": 500}, plc_data=self.plc, spray_mode="flat")
        for angle, ready in ((-18, False), (-17, True)):
            self.plc.AxisList[axes["r8"]].Pos = angle
            self.assertEqual(ready, side._build_safe_axes_for_z_target(ctx, 500)[1])
            self.assertEqual(ready, side._move_to_mode_safe(ctx)[1])

    def test_zero_gap_does_not_allow_flat_mode_to_advance_side_z(self):
        cfg = self.cfg["1"]
        side = MotionXNSidePlanning(spray_cfg=self.spray)
        ctx = dict(machine_cfg=cfg, runtime_cfg={"z_spray_position": 500}, plc_data=self.plc, spray_mode="flat")
        commands, ready = side._move_to_mode_safe(ctx)
        self.assertTrue(ready)
        self.assertEqual(0, commands["z"].Pos)
