import unittest
from types import SimpleNamespace
from unittest.mock import patch

from model.MovingFrameData import ReceiveMovingFrameData
from model.motionplan.complete_workpiece.MotionInUpPlanning import MotionInUpPlanning
from model.motionplan.complete_workpiece.MotionOutDowmPlanning import MotionOutDownPlanning
from model.motionplan.complete_workpiece.MotionOutFxCompleteWorkpiecePlanning import MotionOutFxCompleteWorkpiecePlanning
from model.motionplan.complete_workpiece.MotionXNSidePlanning import MotionXNSidePlanning
from model.motionplan.motionutil.MachineAxisMap import get_axis_map
from model.utils.TomlLoader import TomlLoader


class CompleteWorkpieceToleranceTests(unittest.TestCase):
    def setUp(self):
        self.plc = ReceiveMovingFrameData()
        self.machine = {"type": "H2D_XYservo", "install_orietation": "left", "axis_type": ["y", "x"], "max_limit_pos": [600, 600]}
        self.axes = get_axis_map("H2D_XYservo", "left")

    def test_inside_and_outside_reverse_only_inside_the_configured_band(self):
        ctx = dict(machine_cfg=self.machine, runtime_cfg={}, plc_data=self.plc, outside_data=[object()])
        for tolerance in (0, 4):
            with patch.object(TomlLoader, "load", return_value={"spray_pos_tolerance": tolerance}):
                inside, outside = MotionInUpPlanning(), MotionOutDownPlanning()
            with patch.object(inside, "_is_current_column_enabled", return_value=True), patch.object(inside, "_should_wait_pre_position_before_recip", return_value=False), \
                    patch.object(inside, "_get_current_inside_x_range", return_value=(200, 400)), patch.object(outside, "_resolve_outside_x_range", return_value=(200, 400)), \
                    patch.object(outside, "_build_wait_front_axes", return_value={}):
                for planner in (inside, outside):
                    for error, target in ((tolerance + 1, 300), (tolerance, 100)):
                        with self.subTest(planner=type(planner).__name__, tolerance=tolerance, error=error):
                            self.plc.AxisList[self.axes["x"]].Pos = 300 - error
                            self.assertEqual(target, planner._build_recip_axes(ctx, {})["x"].Pos)

    def test_side_z_position_and_y_turn_use_the_same_tolerance(self):
        machine = dict(type="xn_side", install_orietation="left", safe_pos=[100, 0, 0, 0])
        ctx = dict(machine_cfg=machine, runtime_cfg={}, plc_data=self.plc)
        axes = get_axis_map("xn_side", "left")
        group = SimpleNamespace(gundata_list=[SimpleNamespace(gun_y_enable=1, gun_y_downer=100, gun_y_upper=300)])
        for tolerance in (0, 4):
            side = MotionXNSidePlanning(spray_cfg={"spray_pos_tolerance": tolerance}, process_cfg={})
            for error, arrived in ((tolerance + 1, False), (tolerance, True)):
                with self.subTest(tolerance=tolerance, error=error):
                    self.plc.AxisList[axes["z"]].Pos = 100 + error
                    self.assertEqual(arrived, side._has_mode_z_target_arrived(ctx))
                    self.plc.AxisList[axes["y1"]].Pos = 300 - error
                    cmd = side.recip_manager.build_side_wait_y_reciprocate(machine, {}, self.plc, group, "waiting")
                    if cmd is None:
                        self.fail("未生成 Y 轴等待往复指令")
                    self.assertEqual(100 if arrived else 300, cmd.Pos)

    def test_profile_and_safe_return_honor_zero_tolerance(self):
        for idle in (0, 1):
            planner = MotionOutFxCompleteWorkpiecePlanning(spray_cfg={"spray_pos_tolerance": 0, "frame_idle_y_reciprocate_enabled": idle})
            for error, arrived in ((1, False), (0, True)):
                with self.subTest(idle=idle, error=error):
                    self.plc.AxisList[self.axes["x"]].Pos = error
                    _, done, _ = planner.auto_out_fx_complete_move(self.machine, {}, self.plc, [{"data": object()}])
                    self.assertEqual(arrived, done)
