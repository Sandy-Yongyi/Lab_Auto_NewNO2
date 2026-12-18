import unittest
from types import SimpleNamespace

from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.MovingFrameData import ReceiveMovingFrameData
from model.motionplan.frame_by_frame.MotionFrameByFramePlanning import MotionFrameByFramePlanning
from model.motionplan.motionutil.MachineAxisMap import get_axis_map
from model.utils.MachineConfigUtil import normalize_machine_config_offsets
from model.utils.TomlLoader import TomlLoader


class XNSideFrameTests(unittest.TestCase):
    def setUp(self):
        self.proc = PlcCommunicationProcess(None, None, None)
        self.proc.machine_config = normalize_machine_config_offsets(TomlLoader.load(self.proc.machine_config_path))
        self.proc._initialize_device_runtime_state(return_to_safe=False)
        self.proc.device_enable_mask = 1 | (1 << 2) | (1 << 6)
        self.proc.plc_data = ReceiveMovingFrameData(Status=3, ChainSpeed=50)
        self.proc.plc_data.ChainStatus = "moving_forward"
        self.frames = {"left": [None] * 500, "right": [None] * 500}
        self.proc.frame_queue_manager = SimpleNamespace(frame_stack=self.frames)
        self.planner = MotionFrameByFramePlanning()
        self.proc.frame_by_frame_motion_planner = self.planner
        self.side = self.planner.xn_side_planner
        self.left = get_axis_map("xn_side", "left")
        self.right = get_axis_map("xn_side", "right")
        self.point = SimpleNamespace(FrameData=[SimpleNamespace(H_Axis=1500, V_Axis_Min=800, V_Axis_Max=1200)])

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

    def test_tracking_follows_chain_and_checks_z_until_all_x_retract(self):
        self.side.spray_cfg.update(frame_x_slow_in_out_enabled=1, side_2d_cycle_axis="x", stage_detect_frame_count=8)
        self.proc.runtime_machine_config[1].update(tracking=1, outside_total_cycles=1)
        self.frames["left"][280:288] = [self.point] * 8
        axes = self.proc.plc_data.AxisList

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
                    self.assertEqual((650, 0), (axis.Pos, axis.Status))
                elif name.startswith("y"):
                    self.assertEqual((axes[index].Pos, 0), (axis.Pos, axis.Speed))
            z = commands[self.left["z"]]
            self.assertEqual((1500, self.proc.plc_data.ChainSpeed), (z.Pos, z.Speed))

        check_stage("preposition", False)
        set_all_x(650)
        check_stage("start", False)
        set_all_x(750)
        check_stage("start", False)
        axes[self.left["z"]].Pos = 1500
        self.frames["left"][430:438] = [self.point] * 8
        set_all_x(1150)
        check_stage("start", True)
        set_all_x(750)
        axes[self.left["y1"]].Pos = 120
        axes[self.left["y8"]].Pos = 150
        check_retraction("start_retract", True)
        set_all_x(650)
        axes[self.left["x8"]].Pos = 700
        self.proc.plc_data.ChainSpeed = 35
        check_retraction("start_retract", True)
        axes[self.left["x8"]].Pos = 650
        check_stage("middle", False)
        axes[self.left["z"]].Pos = 1000
        self.frames["left"][413:421] = [self.point] * 8
        set_all_x(750)
        check_stage("end", False)
        set_all_x(1150)
        check_stage("end", False)
        set_all_x(750)
        check_retraction("end_retract", False)
        axes[self.left["z"]].Pos = 1500
        check_retraction("end_retract", True)
        set_all_x(650)
        check_stage("return_safe", False)

    def test_shutdown_cleaning_and_faults_reset_side_state(self):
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
        for reason in ("cleaning", "servo", "timeout", "lidar"):
            with self.subTest(reason=reason):
                self.proc.plc_data.Operate = 0
                self.proc.plc_data.Status = 3
                self.proc.raw_data_timeout_active = False
                self.proc.last_operate_state = 0
                self.planner.build_moving_frame(self.proc)
                self.assertIn(5, self.side._work_states)
                if reason == "cleaning":
                    self.proc.plc_data.Operate = self.planner.cleaning_planner.CLEAN_MODE_BIT
                elif reason == "servo":
                    self.proc.plc_data.Status = 0
                elif reason == "timeout":
                    self.proc.raw_data_timeout_active = True
                else:
                    self.proc.lidar_status = 1
                self.planner.build_moving_frame(self.proc)
                self.assertFalse(self.side._work_states)
