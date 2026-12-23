import unittest
from unittest.mock import patch

from acquisition_sdk import BlockData, OutsideData
from model.MovingFrameData import AxisData, ReceiveMovingFrameData
from model.motionplan.complete_workpiece.MotionXYFlatPlanning import MotionXYFlatPlanning
from model.motionplan.motionutil.MachineAxisMap import get_axis_map
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.utils.TomlLoader import TomlLoader


class PreProgramFlatTests(unittest.TestCase):
    def setUp(self):
        self.devices = TomlLoader.load("model/tomls/MachineConfig2.toml")
        self.spray = {"spray_pos_tolerance": 20}
        self.target = MotionToTarget(spray_cfg=self.spray)
        self.planner = self._planner("left")
        self.plc = ReceiveMovingFrameData(Status=1, ChainSpeed=100)
        setattr(self.plc, "ChainStatus", "moving_forward")
        self.block = BlockData(fifo_frame_pos=1900, outside_data=[OutsideData(1400, 2000, 1800, 2400, 100, 900)])

    def _planner(self, origin):
        return MotionXYFlatPlanning(self.target, self.spray, {"workpiece_origin_side": origin, "workpiece_origin_reference_x": 3950})

    def _feedback(self, sn, x, y):
        cfg = self.devices[str(sn)]
        axes = get_axis_map(cfg["type"], cfg["install_orietation"])
        self.plc.AxisList[axes["x"]].Pos = x
        self.plc.AxisList[axes["y"]].Pos = y

    def _move(self, sn=3, **runtime):
        commands, done, stop_chain = self.planner.move(self.devices[str(sn)], runtime, self.plc, self.block)
        self.assertFalse(stop_chain)
        self.assertEqual(commands["y"].Status, 0)
        return commands, done

    def test_preposition_and_reciprocate_only_after_window_and_both_axes_ready(self):
        self.block.fifo_frame_pos = 1799
        cmd, done = self._move()
        self.assertFalse(done)
        self.assertEqual((cmd["x"].Pos, cmd["y"].Pos, cmd["x"].Status), (0, 0, 0))
        self.block.fifo_frame_pos = 1800
        cmd, _ = self._move()
        self.assertEqual(cmd, {"x": AxisData(265, 500), "y": AxisData(200, 300), "r": AxisData()})
        self._feedback(3, 265, 200)
        self.assertEqual(self._move()[0]["x"].Status, 0)
        self.block.fifo_frame_pos = 1900
        for x, y in ((0, 200), (265, 700), (265, 0)):
            self._feedback(3, x, y)
            self.assertEqual(self._move()[0]["x"].Status, 0)
        for pos, target in ((200, 1000), (550, 1000), (1000, 200), (550, 200), (200, 1000)):
            self._feedback(3, 265, pos)
            cmd, done = self._move()
            self.assertFalse(done)
            self.assertEqual(cmd, {"x": AxisData(265, 500, 1), "y": AxisData(target, 200), "r": AxisData()})
        self._feedback(3, 220, 450)
        self.assertEqual(self._move()[0]["x"].Status, 0)

    def test_shared_origin_mirrors_only_opposite_station_and_keeps_independent_state(self):
        for origin, left, right in (("left", 265, 815), ("right", 815, 265)):
            with self.subTest(origin=origin):
                self.planner = self._planner(origin)
                self._feedback(3, left, 200)
                self._feedback(7, right, 500)
                self.assertEqual(self._move(3)[0]["x"], AxisData(left, 500, 1))
                self.assertEqual(self._move(7)[0]["x"], AxisData(right, 500, 0))
                self._feedback(7, right, 200)
                self.assertEqual(self._move(7)[0]["x"].Status, 1)
                self._feedback(3, left, 500)
                self._feedback(7, right, 500)
                self.planner.reset_state(7)
                self.assertEqual(self._move(3)[0]["x"].Status, 1)
                self.assertEqual(self._move(7)[0]["x"].Status, 0)
                self.planner.reset_state()
                self.assertEqual(self._move(3)[0]["x"].Status, 0)

    def test_tail_latches_return_first_x_then_y_without_respray_or_early_dequeue(self):
        self._feedback(3, 265, 200)
        self.block.fifo_frame_pos = 3099
        self.assertEqual(self._move()[0]["x"].Status, 1)
        self.block.fifo_frame_pos = 3100
        cmd, done = self._move()
        self.assertFalse(done)
        self.assertEqual(cmd["x"], AxisData(0, 500))
        self.assertEqual(cmd["y"].Pos, 200)
        self.block.fifo_frame_pos = 2100
        self.assertEqual(self._move()[0]["x"].Status, 0)
        self._feedback(3, 0, 200)
        cmd, done = self._move()
        self.assertFalse(done)
        self.assertEqual(cmd["y"], AxisData(0, 300))
        self._feedback(3, 0, 0)
        self.assertTrue(self._move()[1])
        self.block = BlockData(fifo_frame_pos=3200, outside_data=self.block.outside_data)
        cmd, done = self._move()
        self.assertTrue(done)
        self.assertEqual(cmd["x"].Status, 0)

    def test_missing_feedback_stopped_reverse_and_servo_alarm_close_gun(self):
        self._feedback(7, 815, 200)
        self.assertEqual(self._move(7)[0]["x"].Status, 1)
        for status in ("stopped", "moving_reverse", None):
            setattr(self.plc, "ChainStatus", status)
            cmd, done = self._move(7)
            self.assertFalse(done)
            self.assertTrue(all(axis.Status == axis.Speed == 0 for axis in cmd.values()))
        setattr(self.plc, "ChainStatus", "moving_forward")
        for speed in (0, -100):
            self.plc.ChainSpeed = speed
            self.assertEqual(self._move(7)[0]["x"].Status, 0)
        self.plc.ChainSpeed = 100
        self.plc.Status = 0
        self.assertEqual(self._move(7)[0]["x"].Status, 0)
        self.plc.Status = 1
        axes = self.plc.AxisList
        self.plc.AxisList = axes[:-1]
        self.assertEqual(self._move(7)[0]["x"].Status, 0)
        self.block.fifo_frame_pos = 3200
        self.assertFalse(self._move(7)[1])
        self.block.fifo_frame_pos = 1900
        self.plc.AxisList = axes
        self.assertEqual(self._move(7)[0]["x"].Status, 0)

    def test_runtime_offsets_speed_limits_and_y_travel(self):
        self.block.outside_data = [OutsideData(1400, 2000, 1450, 3200, 100, 900)]
        self._feedback(3, 215, 0)
        cmd, _ = self._move(out_front_x_offset=100, x_pos_speed=700, y_recip_speed=800)
        self.assertEqual(cmd, {"x": AxisData(215, 500, 1), "y": AxisData(1500, 500), "r": AxisData()})
        self.assertEqual(self._move(y_recip_speed=0, out_front_x_offset=100)[0]["x"].Status, 0)

    def test_short_stroke_distinguishes_endpoints_inside_position_tolerance(self):
        self.block.outside_data = [OutsideData(1400, 2000, 1600, 1630, 100, 900)]
        for y, target, status in ((115, 100, 0), (100, 130, 1), (115, 130, 1), (130, 100, 1), (115, 100, 1)):
            self._feedback(3, 265, y)
            cmd, _ = self._move(out_down_y_offset=0, out_up_y_offset=0)
            self.assertEqual((cmd["y"].Pos, cmd["x"].Status), (target, status))

    def test_x_outside_travel_reports_target_and_limits_once_per_station(self):
        self.block.outside_data = [OutsideData(767, 1260, 1619, 2671, 0, 2528)]
        for sn, target in ((3, -368), (7, 1555)):
            with self.subTest(sn=sn), patch("model.motionplan.complete_workpiece.MotionXYFlatPlanning.logger") as log:
                self._feedback(sn, 100, 200)
                for _ in range(2):
                    cmd, done = self._move(sn)
                    self.assertFalse(done)
                    self.assertEqual(cmd["x"].Status, 0)
                reason = f"X 目标 {target} mm 超出行程 [0, 1200] mm"
                self.assertIn(reason, self.planner.stage_text(sn))
                log.warning.assert_called_once()
                self.assertIn(f"SN[{sn}]", log.warning.call_args.args[0])
                self.assertIn(reason, log.warning.call_args.args[0])

    def test_missing_or_invalid_data_never_opens_gun(self):
        self._feedback(3, 265, 200)
        self.assertEqual(self._move()[0]["x"].Status, 1)
        for block in (None, BlockData(), BlockData(outside_data=self.block.outside_data), BlockData(fifo_frame_pos=1900, lidar_status=1, outside_data=self.block.outside_data)):
            cmd, done, _ = self.planner.move(self.devices["3"], {}, self.plc, block)
            self.assertFalse(done)
            self.assertEqual(cmd["x"].Status, 0)
        for outside in (OutsideData(), OutsideData(1400, 2000, 200, 400, 100, 900), OutsideData(1400, 2000, 1800, 2400, 900, 100), OutsideData(1000, 2000, 1800, 2400, 100, 900)):
            self.block = BlockData(fifo_frame_pos=1900, outside_data=[outside])
            cmd, done = self._move()
            self.assertFalse(done)
            self.assertEqual(cmd["x"].Status, 0)
            self._feedback(3, 0, 0)
            self.assertTrue(self._move()[1])
            self._feedback(3, 265, 200)

    def test_only_single_gun_xy_stations_can_spray(self):
        for sn in ("0", "1", "2", "4", "5", "6"):
            self.assertEqual(self.planner.move(self.devices[sn], {}, self.plc, self.block), ({}, False, False))
        self.assertEqual(self.planner.move(dict(self.devices["3"], spray_num=2), {}, self.plc, self.block), ({}, False, False))
