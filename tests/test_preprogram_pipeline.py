"""整件分区结果到 PLC 报文的离线验证，不创建实际 PLC 连接。"""

import queue
import shutil
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from acquisition_sdk import BlockData, OutsideData
from control.DataProcessingProcess import DataProcessingProcess
from control.PipelineRuntime import PreprogramInput
from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.MovingFrameData import ReceiveMovingFrameData, SendMovingFrameData
from model.motionplan.motionutil.MachineAxisMap import get_axis_map, get_axis_position_limits, get_axis_safe_pos
from model.preprogram.ProgramParameters import ProgramParameters
from model.utils.TomlLoader import TomlLoader
from model.utils.UiTaskFeedback import build_task_summary


class PreprogramPipelineTests(unittest.TestCase):
    def setUp(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.config = root / "tomls"
        shutil.copytree(Path(__file__).resolve().parents[1] / "model" / "tomls", self.config)
        (self.config / "ModeConfig.toml").write_text("strategy_name = 2\ncomplete_workpiece_motio = 2\n", encoding="utf-8")
        TomlLoader.save({"find_boundary_type": 2}, str(self.config / "ProcessConfig.toml"))
        TomlLoader.save({"translate_data_origin": 1, "workpiece_origin_side": "left", "workpiece_origin_reference_x": 3950}, str(self.config / "ReadDataConfig.toml"))
        self.raw = queue.Queue()
        self.processed = queue.Queue()
        self.plc = PlcCommunicationProcess(self.raw, queue.Queue(), queue.Queue(), self.processed, "complete_workpiece", config_dir=str(self.config))
        self.machines = TomlLoader.load(self.config / "MachineConfig2.toml")
        spray_cfg = TomlLoader.load(self.config / "SprayConfig.toml")
        self.bounds = [1400, 2000, 1800, 2400, 100, 900]
        cabinet = {"type": 3, "outside_bounds_mm": self.bounds, "inside_bounds_mm": []}
        profiles = {"matching": dict.fromkeys(("tolerance_x_mm", "tolerance_y_mm", "tolerance_z_mm"), 0), "cabinet_types": [cabinet]}
        self.processor = DataProcessingProcess(self.raw, self.processed, config_dir=str(self.config), cabinet_config=profiles)
        self.feedback = ReceiveMovingFrameData(Status=1, ChainSpeed=40, HeartBeat=101)
        setattr(self.feedback, "ChainStatus", "moving_forward")
        self.axes: dict[int, dict[str, int]] = {}
        self.programs = {}
        for sn in range(8):
            machine = self.machines[str(sn)]
            axes = get_axis_map(machine["type"], machine["install_orietation"])
            self.axes[sn] = axes
            for name, index in axes.items():
                self.feedback.AxisList[index].Pos = get_axis_safe_pos(machine, name)
            program = ProgramParameters(machine, spray_cfg).new_program()
            step = program["steps"][0]
            step["buttons"].update(spray_enable=True, gun_1=True)
            step["inputs"].update(start=1900, end=2200)
            name = "X" if "x" in axes else "X1"
            step["inputs"][f"{name}_end"] = 100 + sn
            self.programs[sn] = {3: program}

    def start(self):
        self.plc.preprogram_snapshot = self.programs
        with patch("control.PlcCommunicationProcess.PlcManager"), patch("control.PlcCommunicationProcess.GunDistributor") as distributor:
            self.plc._initialize_runtime_state()
            distributor.assert_not_called()
        self.plc.pc_auto_mode = True
        self.plc.device_enable_mask = 0x1FF
        self.plc.plc_data = self.feedback

    def partition(self, matched=True, origin=1):
        outside = OutsideData(*self.bounds)
        if not matched:
            outside.outside_y_max = 2450
        block = BlockData(fifo_frame_pos=1900, outside_data=[outside])
        self.processor._partition_points = Mock(return_value=block)
        PreprogramInput(self.raw).put({"translate_data_origin": origin, "all_data": np.ones((2, 3)), "left_stop_pulse": 0, "all_stop_pulse": 0, "lidar_status": 0})
        self.processor._process_data(self.raw.get_nowait())

    def spray(self):
        self.plc._process_pending_scan_data()
        return self.plc._axis_to_moving_frame()

    @staticmethod
    def active(frame):
        return {index for index, axis in enumerate(frame.AxisList) if axis.Status}

    def test_one_match_selects_eight_independent_programs_and_serializes_all_axis_slots(self):
        self.programs[3][3]["steps"][0]["inputs"]["R_end"] = 30
        self.programs[7][3]["steps"][0]["inputs"]["R_end"] = -40
        self.start()
        self.partition()
        frame = self.spray()
        self.processor._partition_points.assert_called_once()
        decoded, _ = SendMovingFrameData.from_bytes(frame.to_bytes())
        self.assertEqual(80, len(decoded.AxisList))
        self.assertEqual(510, len(frame.to_bytes()))
        self.assertEqual((30, -40), (decoded.AxisList[39].Pos, decoded.AxisList[79].Pos))
        self.assertEqual((0, 0), (decoded.AxisList[39].Status, decoded.AxisList[79].Status))
        self.assertEqual(101, decoded.HeartBeat)
        self.assertEqual(0x41FF, decoded.Operate)
        self.assertEqual({2, 7, 32, 38, 42, 47, 72, 78}, self.active(decoded))
        for sn, index in enumerate(sorted(self.active(decoded))):
            self.assertEqual(100 + sn, decoded.AxisList[index].Pos)
        task = build_task_summary(self.plc)
        self.assertEqual(8, len(task.details))
        self.assertEqual(8, task.stage.count("序号 3"))
        self.plc.device_enable_mask &= ~(1 << 2)
        self.assertNotIn(7, self.active(self.spray()))
        self.assertIn(47, self.active(self.spray()))

    def test_only_true_unmatched_workpiece_goes_to_both_xy_machines(self):
        self.programs = {}
        self.start()
        self.partition(matched=False)
        frame = self.spray()
        self.assertFalse(self.active(frame))
        for index in (37, 38, 77, 78):
            self.feedback.AxisList[index].Pos = frame.AxisList[index].Pos
        self.assertEqual({38, 78}, self.active(self.spray()))
        self.feedback.ChainSpeed = 0
        self.assertFalse(self.active(self.spray()))

    def test_legacy_xy_program_retains_xy_and_defaults_r_to_safe_angle(self):
        for sn in (3, 7):
            program = self.programs[sn][3]
            for key in ("r_locate_speed", "r_standby_position"):
                del program["common"][key]
            for step in program["steps"]:
                for key in ("R_start", "R_end", "speed_r", "r_repeat_count"):
                    del step["inputs"][key]
        self.start()
        self.partition()
        frame = self.spray()
        self.assertEqual((103, 107), (frame.AxisList[38].Pos, frame.AxisList[78].Pos))
        self.assertEqual((0, 0), (frame.AxisList[39].Pos, frame.AxisList[79].Pos))

    def test_bad_or_missing_program_is_not_a_flat_workpiece(self):
        self.programs.pop(7)
        self.programs[3][3]["steps"][0]["inputs"]["speed_x"] = 0
        self.start()
        self.partition()
        self.assertEqual({2, 7, 32, 42, 47, 72}, self.active(self.spray()))
        summary = build_task_summary(self.plc)
        self.assertIn("往复速度", summary.stage)
        self.assertIn("未配置程序", summary.stage)
        self.feedback.ChainPulse = 66000
        self.spray()
        self.assertIsNone(self.plc.frame_queue_manager.queues["right"][7][0])

    def test_split_origin_and_stale_results_cannot_start_motion(self):
        self.start()
        self.partition(origin=2)
        self.assertFalse(self.active(self.spray()))
        self.assertIn("统一原点", self.plc.preprogram_error)
        self.partition()
        self.plc._update_workpiece_lidar_status(2)
        self.plc._update_workpiece_lidar_status(0)
        self.assertFalse(self.active(self.spray()))
        self.partition()
        self.assertTrue(self.active(self.spray()))
        self.assertFalse(self.plc.preprogram_error)

    def test_one_device_tracking_limit_suppresses_all_guns_and_latches_chain_stop(self):
        self.programs[5][3]["steps"][0]["buttons"]["track_enable"] = True
        self.start()
        self.partition()
        self.assertTrue(self.active(self.spray()))
        self.feedback.AxisList[self.axes[5]["z"]].Pos = get_axis_position_limits(self.machines["5"], "z")[1]
        self.plc.manual_chain_control = 7
        self.plc.manual_chain_speed = 40
        for _ in range(2):
            frame = self.spray()
            self.assertFalse(self.active(frame))
            self.assertEqual((5, 0), (frame.ChainControl, frame.ChainSpeed))
            self.assertIn("SN 5", self.plc.preprogram_stop)

    def test_old_result_is_ignored_after_reconnect(self):
        self.start()
        self.partition()
        self.plc.plc_reconnect_pending = True
        self.assertFalse(self.active(self.spray()))
        self.assertLessEqual(self.plc._preprogram_cutoff_ns, time.perf_counter_ns())
        self.partition()
        self.assertTrue(self.active(self.spray()))

    def test_recent_reverse_and_stop_suppress_guns_even_if_five_frame_net_travel_is_positive(self):
        self.start()
        self.partition()
        for pulse in (100, 110, 120, 130, 140):
            self.plc._update_chain_status(0, pulse)
        self.assertTrue(self.active(self.spray()))
        self.plc._update_chain_status(0, 140)
        self.assertFalse(self.active(self.spray()))
        self.plc._update_chain_status(0, 135)
        self.assertFalse(self.active(self.spray()))
        self.assertEqual("moving_forward", self.plc.chain_motion_status)
        self.assertEqual("moving_reverse", getattr(self.feedback, "ChainStatus"))
        for pulse in (159960, 159970, 159980, 159990, 0):
            self.plc._update_chain_status(0, pulse)
        self.assertEqual("moving_forward", getattr(self.feedback, "ChainStatus"))

    def test_empty_program_keeps_workpiece_occupied_until_passed_even_with_disabled_devices(self):
        for programs in self.programs.values():
            programs[3]["steps"][0]["buttons"]["spray_enable"] = False
        self.start()
        self.plc.device_enable_mask &= ~(1 << 2)
        self.partition()
        frame = self.spray()
        self.assertEqual(1, frame.Status)
        self.assertFalse(self.active(frame))
        self.feedback.ChainPulse = 66000
        self.assertEqual(0, self.spray().Status)

    def test_returning_device_at_tracking_limit_stops_chain(self):
        self.start()
        self.partition()
        self.assertTrue(self.active(self.spray()))
        self.feedback.AxisList[self.axes[1]["x1"]].Pos = 100
        self.feedback.AxisList[self.axes[1]["z"]].Pos = get_axis_position_limits(self.machines["1"], "z")[1]
        self.plc.device_enable_mask &= ~(1 << 2)
        frame = self.spray()
        self.assertFalse(self.active(frame))
        self.assertEqual((5, 0), (frame.ChainControl, frame.ChainSpeed))
        self.assertIn("X 轴未收回", self.plc.preprogram_stop)
