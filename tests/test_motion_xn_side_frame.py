import unittest
from types import SimpleNamespace
from unittest.mock import patch

from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.MovingFrameData import ReceiveMovingFrameData
from model.motionplan.frame_by_frame.MotionFrameByFramePlanning import MotionFrameByFramePlanning
from model.motionplan.frame_by_frame.MotionXNSideFramePlanning import MotionXNSideFramePlanning
from model.motionplan.motionutil.MachineAxisMap import get_axis_map
from model.utils.MachineConfigUtil import normalize_machine_config_offsets
from model.utils.TomlLoader import TomlLoader


class XNSideFrameTests(unittest.TestCase):
    def setUp(self):
        self.proc = PlcCommunicationProcess(None, None, None)
        self.proc.machine_config = normalize_machine_config_offsets(TomlLoader.load(self.proc.machine_config_path))
        for sn in ("1", "5"):
            self.proc.machine_config[sn]["z_position"] = 3000  # 本组测试的工件窗口以第 300 帧为中心。
            self.proc.machine_config[sn]["max_limit_pos"][0] = 1500
        self.proc._initialize_device_runtime_state(return_to_safe=False)
        self.proc.pc_auto_mode = True
        self.proc.device_enable_mask = 1 | (1 << 2) | (1 << 6)
        self.proc.plc_data = ReceiveMovingFrameData(Status=3, ChainSpeed=50)
        self.proc.plc_data.ChainStatus = "moving_forward"
        self.frames: dict[str, list[SimpleNamespace | None]] = {"left": [None] * 500, "right": [None] * 500}
        self.proc.frame_queue_manager = SimpleNamespace(frame_stack=self.frames)
        self.planner = MotionFrameByFramePlanning()
        self.proc.frame_by_frame_motion_planner = self.planner
        self.side = self.planner.xn_side_planner
        self.left = get_axis_map("xn_side", "left")
        self.right = get_axis_map("xn_side", "right")
        self.point = SimpleNamespace(FrameData=[SimpleNamespace(H_Axis=1500, V_Axis_Min=800, V_Axis_Max=1200)])

    def test_safe_return_respects_separate_linear_and_rotation_tolerances(self):
        side = MotionXNSideFramePlanning(spray_cfg={"spray_pos_tolerance": 4, "r_tolerance": 2, "frame_x_slow_in_out_enabled": 1}, read_data_cfg={})
        cfg = {**self.proc.machine_config["1"], "safe_pos": [0, 0, 0, 0]}
        for x, angle, ready in ((5, 0, False), (4, 3, False), (4, 2, True)):
            with self.subTest(x=x, angle=angle):
                side._get_state(1).stage = "return_safe"
                self.proc.plc_data.AxisList[self.left["x8"]].Pos = x
                self.proc.plc_data.AxisList[self.left["r8"]].Pos = angle
                _, arrived, _ = side.auto_xn_side_move(cfg, {}, self.proc.plc_data, self.proc.frame_queue_manager)
                self.assertEqual(ready, arrived)

    def test_independent_powder_offsets_and_zero_runtime_override(self):
        self.frames["left"][320] = self.point
        self.frames["left"][275] = self.point
        self.frames["right"][320] = self.point
        self.proc._handle_config_update(1, {"front_status_offset": 50, "after_status_offset": 10})
        self.assertEqual(50, self.proc.runtime_machine_config[1]["front_status_offset"])
        self.assertEqual(10, self.proc.runtime_machine_config[1]["after_status_offset"])
        frame = self.proc._axis_to_moving_frame()
        self.assertEqual(1, frame.AxisList[self.left["x1"]].Status)
        self.assertEqual(0, frame.AxisList[self.right["x1"]].Status)
        self.proc._handle_config_update(1, {"front_status_offset": 0})
        self.proc._handle_config_update(5, {"after_status_offset": 0})
        frame = self.proc._axis_to_moving_frame()
        self.assertEqual(0, frame.AxisList[self.left["x1"]].Status)
        self.assertEqual(1, frame.AxisList[self.right["x1"]].Status)
        self.assertEqual(750, frame.AxisList[self.left["x1"]].Pos)

    def test_direct_profile_searches_around_feedback_and_returns_to_configured_safe_positions(self):
        self.proc.machine_config["1"]["safe_pos"] = [-200, 30, 70, -15]
        self.side.spray_cfg["frame_idle_y_reciprocate_enabled"] = 0
        axes = self.proc.plc_data.AxisList
        for name, index in self.left.items():
            if name.startswith("x"):
                axes[index].Pos = 70
        # 反馈 Z=500 时实际窗口是 [330,370]，不能把安全位重复加减到搜索中心。
        self.frames["left"][330] = self.point
        for interpolation in (0, 1):
            with self.subTest(interpolation=interpolation):
                self.side.spray_cfg["frame_x_interpolation_enabled"] = interpolation
                axes[self.left["z"]].Pos = 500
                commands = self.proc._axis_to_moving_frame().AxisList
                x = commands[self.left["x1"]]
                self.assertEqual((750, 1), (x.Pos, x.Status))
                self.assertEqual(-200, commands[self.left["z"]].Pos)
                axes[self.left["z"]].Pos = -200
                commands = self.proc._axis_to_moving_frame().AxisList
                x = commands[self.left["x1"]]
                self.assertEqual((70, 0), (x.Pos, x.Status))
                self.assertEqual(30, commands[self.left["y8"]].Pos)
                self.assertEqual(-15, commands[self.left["r8"]].Pos)

    def test_missing_z_feedback_does_not_scan_at_zero_or_enable_powder(self):
        self.proc.machine_config["1"]["safe_pos"][0] = 100
        self.frames["left"][300] = self.point
        feedback = [None if index == self.left["z"] else axis for index, axis in enumerate(self.proc.plc_data.AxisList)]
        with patch.object(self.proc.plc_data, "AxisList", feedback):
            commands = self.proc._axis_to_moving_frame().AxisList
        self.assertFalse(any(commands[index].Speed or commands[index].Status for index in self.left.values()))

    def test_window_past_queue_does_not_reuse_last_frame_as_current_z(self):
        self.proc.machine_config["1"]["safe_pos"] = [900, 30, 70, -15]
        self.proc.plc_data.AxisList[self.left["z"]].Pos = 2350
        self.frames["left"][-1] = self.point
        x = self.proc._axis_to_moving_frame().AxisList[self.left["x1"]]
        self.assertEqual((70, 0), (x.Pos, x.Status))

    def test_tracking_follows_chain_and_checks_z_until_all_x_retract(self):
        self.proc.machine_config["1"]["safe_pos"] = [100, 30, 70, -15]
        self.side.spray_cfg.update(frame_x_slow_in_out_enabled=1, side_2d_cycle_axis="x", stage_detect_frame_count=8)
        self.proc.runtime_machine_config[1].update(tracking=1, outside_total_cycles=1, z_zeroing_speed=85)
        axes = self.proc.plc_data.AxisList
        axes[self.left["z"]].Pos = 100
        self.frames["left"][280:288] = [self.point] * 8

        def set_all_x(position):
            for name, index in self.left.items():
                if name.startswith("x"):
                    axes[index].Pos = position

        def check_stage(stage, stop):
            frame = self.proc._axis_to_moving_frame()
            self.assertEqual(stage, self.side._work_states[1].stage)
            self.assertEqual(stop, self.planner.stop_chain_requested)
            return frame.AxisList

        def check_retraction(stage, stop):
            commands = check_stage(stage, stop)
            for name, index in self.left.items():
                axis = commands[index]
                if name.startswith("x"):
                    self.assertEqual((70, 0), (axis.Pos, axis.Status))
                elif name.startswith("y"):
                    self.assertEqual((axes[index].Pos, 0), (axis.Pos, axis.Speed))
            z = commands[self.left["z"]]
            self.assertEqual((1600, self.proc.plc_data.ChainSpeed), (z.Pos, z.Speed))

        commands = check_stage("preposition", False)
        self.assertEqual(650, commands[self.left["x1"]].Pos)
        set_all_x(650)
        check_stage("preposition", False)
        self.frames["left"][290:298] = [self.point] * 8
        check_stage("start", False)
        set_all_x(750)
        check_stage("start", False)
        axes[self.left["z"]].Pos = 1500
        check_stage("start", False)
        axes[self.left["z"]].Pos = 1600
        self.frames["left"][440:448] = [self.point] * 8
        set_all_x(1150)
        check_stage("start", True)
        set_all_x(750)
        axes[self.left["y1"]].Pos = 120
        axes[self.left["y8"]].Pos = 150
        check_retraction("start_retract", True)
        set_all_x(70)
        axes[self.left["x8"]].Pos = 700
        self.proc.plc_data.ChainSpeed = 35
        check_retraction("start_retract", True)
        axes[self.left["x8"]].Pos = 70
        z = check_stage("middle", False)[self.left["z"]]
        self.assertEqual((100, 85), (z.Pos, z.Speed))
        commands = check_stage("middle", False)
        self.assertEqual(100, commands[self.left["z"]].Pos)
        axes[self.left["z"]].Pos = 1000
        self.frames["left"][413:421] = [self.point] * 8
        set_all_x(750)
        check_stage("end", False)
        set_all_x(1150)
        check_stage("end", False)
        set_all_x(750)
        check_retraction("end_retract", False)
        axes[self.left["z"]].Pos = 1600
        check_retraction("end_retract", True)
        axes[self.left["z"]].Pos = 1650
        check_retraction("end_retract", True)
        set_all_x(70)
        z = check_stage("return_safe", False)[self.left["z"]]
        self.assertEqual((100, 85), (z.Pos, z.Speed))
        commands = check_stage("return_safe", False)
        for name, index in self.left.items():
            expected = {"z": 100, "y": 30, "x": 70, "r": -15}[name[0]]
            self.assertEqual(expected, commands[index].Pos)
            axes[index].Pos = expected
        check_stage("idle", False)

    def test_shutdown_and_faults_reset_side_state(self):
        self.planner.build_moving_frame(self.proc)
        self.assertEqual({1, 5}, set(self.side._work_states))
        self.proc.device_enable_mask &= ~(1 << 2)
        self.proc.plc_data.AxisList[self.left["x1"]].Pos = 600
        frame = self.planner.build_moving_frame(self.proc)
        self.assertEqual({5}, set(self.side._work_states))
        self.assertTrue(self.proc.device_returning_to_origin[1])
        self.assertTrue(frame.Operate & (1 << 2))
        self.assertEqual(0, frame.AxisList[self.left["x1"]].Pos)
        self.proc.plc_data.AxisList[self.left["x1"]].Pos = 0
        for reason in ("servo", "timeout", "lidar"):
            with self.subTest(reason=reason):
                self.proc.plc_data.Status = 3
                self.proc.raw_data_timeout_active = False
                self.proc.last_operate_state = 0
                self.proc.device_returning_to_origin[5] = False
                self.planner.build_moving_frame(self.proc)
                self.assertIn(5, self.side._work_states)
                if reason == "servo":
                    self.proc.plc_data.Status = 0
                elif reason == "timeout":
                    self.proc.raw_data_timeout_active = True
                else:
                    self.proc.lidar_status = 1
                self.planner.build_moving_frame(self.proc)
                self.assertFalse(self.side._work_states)
