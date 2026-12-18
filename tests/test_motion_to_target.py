import unittest

from model.MovingFrameData import ReceiveMovingFrameData
from model.motionplan.complete_workpiece.MotionXNSidePlanning import MotionXNSidePlanning
from model.motionplan.motionutil.MachineAxisMap import get_axis_map, get_axis_safe_pos
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.utils.TomlLoader import TomlLoader


class MotionToTargetTests(unittest.TestCase):
    def setUp(self):
        self.cfg = TomlLoader.load("model/tomls/MachineConfig1.toml")
        self.spray = {"spray_pos_tolerance": 20, "r_tolerance": 2}
        self.plc = ReceiveMovingFrameData()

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
                    commands, ready = planner.move_to_origin_safe(cfg, {"z_zeroing_speed": 85}, self.plc)
                    self.assertFalse(ready)
                    self.assertEqual((-100, speed), (commands["z"].Pos, commands["z"].Speed))

    def test_rotation_keeps_y_first_and_never_treats_missing_x_as_zero(self):
        cfg = self.cfg["0"]
        axes = get_axis_map("in_rotate", "left")
        planner = MotionToTarget(spray_cfg=self.spray)
        self.plc.ChainStatus = "moving_forward"
        self.plc.ChainSpeed = 45
        for name, position in (("z", 200), ("x", 400), ("y", 300), ("r1", 90)):
            self.plc.AxisList[axes[name]].Pos = position
        commands, _ = planner.move_to_origin_safe(cfg, {}, self.plc)
        self.assertEqual((0, 400, 90), tuple(commands[name].Pos for name in ("y", "x", "r1")))
        self.assertEqual((200, 45), (commands["z"].Pos, commands["z"].Speed))
        self.plc.AxisList[axes["y"]].Pos = 0
        commands, _ = planner.move_to_origin_safe(cfg, {"z_zeroing_speed": 85}, self.plc)
        self.assertEqual((0, 85), (commands["z"].Pos, commands["z"].Speed))
        self.plc.AxisList[axes["x"]] = None
        commands, ready = planner.move_to_origin_safe(cfg, {}, self.plc)
        self.assertFalse(ready)
        self.assertEqual((200, 0), (commands["z"].Pos, commands["z"].Speed))

    def test_complete_side_waits_for_x_before_moving_to_mode_position(self):
        cfg = self.cfg["1"]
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
