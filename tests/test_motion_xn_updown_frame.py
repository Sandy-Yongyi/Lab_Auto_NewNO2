import unittest
from types import SimpleNamespace
from unittest.mock import patch

from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.MovingFrameData import ReceiveMovingFrameData
from model.motionplan.frame_by_frame.MotionFrameByFramePlanning import MotionFrameByFramePlanning
from model.motionplan.motionutil.MachineAxisMap import get_axis_map
from model.utils.TomlLoader import TomlLoader


class XNUpdownFrameTests(unittest.TestCase):
    def setUp(self):
        self.proc = PlcCommunicationProcess(None, None, None)
        self.proc.machine_config = TomlLoader.load(self.proc.machine_config_path)
        self.cfg = self.proc.machine_config["2"]
        self.proc.machine_config["6"]["z_position"] = 2000
        self.cfg["max_limit_pos"][0] = 1500
        self.cfg.update(safe_pos=[120, 40, 60, 15], x_position=1000, z_position=2000, spray_functions=["out_up", "out_down"])
        self.proc._initialize_device_runtime_state(return_to_safe=False)
        self.proc.device_enable_mask = 1 | (1 << 3)
        self.proc.plc_data = ReceiveMovingFrameData(Status=3, ChainSpeed=50)
        self.proc.plc_data.ChainStatus = "moving_forward"
        self.frames: dict[str, list[SimpleNamespace | None]] = {"left": [None] * 500, "right": [None] * 500}
        self.proc.frame_queue_manager = SimpleNamespace(frame_stack=self.frames)
        self.planner = MotionFrameByFramePlanning()
        self.left = get_axis_map("xn_updown", "left")
        self.feedback(z=120, y1=40, x1=60, r1=0, y2=40, x2=60, r2=180)

    def feedback(self, **positions):
        for name, position in positions.items():
            self.proc.plc_data.AxisList[self.left[name]].Pos = position

    def cloud(self, heights=(1800, 1810, 2600, 2610), low=1500, high=1800, start=210, count=5):
        rows = [SimpleNamespace(H_Axis=y, V_Axis_Min=low, V_Axis_Max=high) for y in heights]
        self.frames["left"] = [None] * 500
        self.frames["left"][start:start + count] = [SimpleNamespace(FrameData=list(rows)) for _ in range(count)]

    def move(self):
        frame = self.planner.build_moving_frame(self.proc)
        return {name: frame.AxisList[index] for name, index in self.left.items()}

    def test_z_scans_around_actual_position_and_commands_safe_position(self):
        self.feedback(z=550)
        self.cloud(start=253)
        axes = self.move()
        self.assertEqual((120, 100), (axes["z"].Pos, axes["z"].Speed))
        self.assertEqual((200, 910), (axes["y1"].Pos, axes["y2"].Pos))
        self.assertEqual((450, 60), (axes["x1"].Pos, axes["x2"].Pos))
        self.assertEqual((0, 0), (axes["x1"].Status, axes["x2"].Status))
        self.assertFalse(self.planner.stop_chain_requested)

    def test_large_move_latches_through_retraction_and_latest_y_then_repositions_before_spraying(self):
        self.cloud()
        self.move()
        self.feedback(y1=200, y2=910, x1=450, x2=60)
        self.assertEqual(450, self.move()["x2"].Pos)
        self.feedback(x2=450)
        self.assertEqual((750, 1), self.x_command())
        self.feedback(x2=640)
        self.cloud((1700, 1710, 2300, 2310))
        self.assertEqual((750, 1), self.x_command())  # 恰好 300 mm 仍往复。
        self.cloud((1700, 1710, 2299, 2309))
        axes = self.move()
        self.assertEqual((60, 0, 910), (axes["x2"].Pos, axes["x2"].Status, axes["y2"].Pos))
        self.feedback(x2=60)
        self.cloud((1700, 1710, 2240, 2250))
        axes = self.move()
        self.assertEqual((60, 550), (axes["x2"].Pos, axes["y2"].Pos))
        self.feedback(y2=800)
        self.assertEqual((60, 0), self.x_command())
        self.feedback(y2=550)
        self.assertEqual((450, 0), self.x_command())
        self.feedback(x2=450)
        self.assertEqual((750, 1), self.x_command())

    def x_command(self):
        axis = self.move()["x2"]
        return axis.Pos, axis.Status

    def test_brief_loss_of_all_or_one_target_does_not_release_large_y_wait(self):
        self.feedback(x2=610, y2=910, y1=100)
        self.cloud((1700, 1710, 2240, 2250))
        self.assertEqual((60, 0), self.x_command())
        self.feedback(x2=60, y2=780)
        self.assertEqual((60, 0), self.x_command())
        for missing in ((), (1700, 1710, 3100, 3110)):
            with self.subTest(missing=missing):
                self.cloud(missing)
                self.assertEqual((60, 0), self.x_command())
                self.feedback(y2=760)
                self.cloud((1700, 1710, 2240, 2250))
                self.assertEqual((60, 0), self.x_command())
        self.feedback(y2=550)
        self.assertEqual((450, 0), self.x_command())

    def test_switch_waits_for_both_x_then_moves_y_and_r_together_and_uses_latest_selection_and_scan(self):
        self.cloud()
        self.feedback(y1=200, y2=910, x1=450, x2=450)
        self.assertEqual((750, 1), self.x_command())
        self.proc._handle_config_update(2, {"spray_functions": ["out_down", "out_up"]})
        self.assertEqual((750, 1), self.x_command())  # 选择顺序无关。
        self.proc._handle_config_update(2, {"spray_functions": ["in_up", "out_up"]})  # 角度仍为 0、180。
        axes = self.move()
        self.assertEqual((60, 60, 0, 0), (axes["x1"].Pos, axes["x2"].Pos, axes["x1"].Status, axes["x2"].Status))
        self.feedback(x1=60)
        self.proc._handle_config_update(2, {"spray_functions": ["in_up", "in_down"]})
        axes = self.move()
        self.assertEqual((200, 910, 0, 180), tuple(axes[k].Pos for k in ("y1", "y2", "r1", "r2")))
        self.feedback(x2=60)
        axes = self.move()
        self.assertEqual((40, 40, 180, 0), tuple(axes[k].Pos for k in ("y1", "y2", "r1", "r2")))
        self.feedback(y1=40, y2=40, r1=175, r2=0)
        self.assertEqual((60, 0), self.x_command())
        self.cloud((1900, 1910, 2650, 2660))
        self.feedback(r1=180)
        axes = self.move()
        self.assertEqual((590, 670), (axes["y1"].Pos, axes["y2"].Pos))

    def test_initial_rotation_then_empty_queue_preserves_work_angles_until_shutdown(self):
        self.feedback(r1=15, r2=15)
        self.cloud()
        axes = self.move()
        self.assertEqual((40, 40, 0, 180), tuple(axes[k].Pos for k in ("y1", "y2", "r1", "r2")))
        self.feedback(r1=0, r2=180)
        self.assertEqual(910, self.move()["y2"].Pos)
        self.cloud(count=0)
        self.assertEqual(180, self.move()["r2"].Pos)
        self.feedback(x1=450, y1=220, y2=800, z=510)
        self.proc.device_enable_mask = 1
        axes = self.move()
        self.assertEqual((60, 220, 800, 180), tuple(axes[k].Pos for k in ("x1", "y1", "y2", "r2")))
        self.assertEqual((120, 50), (axes["z"].Pos, axes["z"].Speed))
        self.feedback(x1=60)
        axes = self.move()
        self.assertEqual((40, 40, 15, 15), tuple(axes[k].Pos for k in ("y1", "y2", "r1", "r2")))
        self.assertEqual((120, 100), (axes["z"].Pos, axes["z"].Speed))
        self.feedback(z=120, y1=40, y2=40, r1=15, r2=7)
        self.move()
        self.assertFalse(self.proc.device_origin_complete[2])
        self.feedback(r2=15)
        self.move()
        self.assertTrue(self.proc.device_origin_complete[2])

    def test_minimum_gap_corrects_an_outer_target_before_positioning(self):
        for functions, height in ((["in_up", "out_up"], 920), (["out_down", "in_down"], 190)):
            with self.subTest(functions=functions):
                self.proc._handle_config_update(2, {"spray_functions": functions})
                self.cloud()
                axes = self.move()
                self.assertEqual((height, height), (axes["y1"].Pos, axes["y2"].Pos))

    def assert_pair_x_command(self, target, status):
        axes = self.move()
        for name in ("x1", "x2"):
            self.assertEqual((target, status), (axes[name].Pos, axes[name].Status), name)

    def test_inner_and_outer_top_wait_for_y_then_reciprocate(self):
        self.proc._handle_config_update(2, {"spray_functions": ["in_up", "out_up"]})
        self.cloud()
        self.assert_pair_x_command(60, 0)
        self.feedback(y1=920, y2=920)
        self.assert_pair_x_command(450, 0)
        self.feedback(x1=450, x2=450)
        self.assert_pair_x_command(750, 1)
        self.feedback(x1=750, x2=750)
        self.assert_pair_x_command(450, 1)

    def test_outer_and_inner_bottom_position_together_then_reciprocate(self):
        self.proc._handle_config_update(2, {"spray_functions": ["out_down", "in_down"]})
        self.cloud()
        self.assert_pair_x_command(450, 0)
        self.feedback(y1=190, y2=190, x1=450, x2=450)
        self.assert_pair_x_command(750, 1)
        self.feedback(x1=750, x2=750)
        self.assert_pair_x_command(450, 1)

    def test_adjusted_inner_target_is_checked_against_beam_and_local_points_again(self):
        self.proc._handle_config_update(2, {"spray_functions": ["in_up", "in_down"]})
        self.feedback(r1=180, r2=0, x1=450, x2=450, y1=590, y2=590)
        self.cloud((1900, 1910, 2510, 2520))
        # 内底2090，内顶2330，修正后的内顶2390；2480只会挡住修正后的高度。
        frame = self.frames["left"][210]
        if frame is None:
            self.fail("第 210 帧缺少测试点云")
        frame.FrameData.append(SimpleNamespace(H_Axis=2480, V_Axis_Min=0, V_Axis_Max=0))
        axes = self.move()
        self.assertEqual((590, 590), (axes["y1"].Pos, axes["y2"].Pos))
        self.assertEqual((750, 1, 450, 0), (axes["x1"].Pos, axes["x1"].Status, axes["x2"].Pos, axes["x2"].Status))
        self.cloud((1900, 1910, 2510, 2520))
        self.assertEqual((750, 1), self.x_command())
        self.cloud((1900, 1910, 2460, 2470))
        self.assertEqual((450, 0), self.x_command())

    def test_idle_upper_group_retracts_before_making_room_for_lower_group(self):
        self.proc._handle_config_update(2, {"spray_functions": ["out_down", "in_up"]})
        self.feedback(r2=0, x2=520)
        self.cloud((2100, 2800), count=1)  # 下组外底目标 2000，上组内顶缺梁。
        axes = self.move()
        self.assertEqual((60, 40, 40), (axes["x2"].Pos, axes["y1"].Pos, axes["y2"].Pos))
        self.feedback(x2=60)
        axes = self.move()
        self.assertEqual((500, 500), (axes["y1"].Pos, axes["y2"].Pos))
        self.feedback(y1=500, y2=500)
        self.move()
        self.feedback(x1=450)
        axes = self.move()
        self.assertEqual((1, 0), (axes["x1"].Status, axes["x2"].Status))

    def test_no_bottom_beam_never_moves_outer_bottom_to_the_idle_guns_safe_height(self):
        self.proc._handle_config_update(2, {"spray_functions": ["out_down", "in_down"]})
        self.cloud((2100, 2800), count=1)
        axes = self.move()
        self.assertEqual((500, 500), (axes["y1"].Pos, axes["y2"].Pos))
        self.assertEqual((60, 0), (axes["x2"].Pos, axes["x2"].Status))

    def test_equal_x_endpoints_reverse_offsets_and_moving_window(self):
        self.feedback(y1=200, y2=910, x2=60)
        self.cloud(low=1550, high=1550)
        self.assertEqual((400, 0), self.x_command())
        self.feedback(x2=400)
        self.assertEqual((500, 1), self.x_command())
        self.feedback(x2=500)
        self.assertEqual((400, 1), self.x_command())
        self.proc._handle_config_update(2, {"out_front_x_offset": 50, "out_after_x_offset": 250})
        self.cloud(low=1600, high=1700)  # 550 与 450，交换后向下往复。
        self.feedback(x2=850)
        self.assertEqual(450, self.x_command()[0])
        self.feedback(x2=200)
        self.assertEqual(550, self.x_command()[0])
        self.cloud(low=1000, high=1100)
        self.assertEqual((60, 0), self.x_command())  # 同时截断至下限时不可在原地开粉。

    def test_chain_changes_only_gate_powder_and_reciprocation_still_reverses(self):
        self.cloud()
        self.feedback(y1=200, y2=910, x1=450, x2=450)
        self.assertEqual((750, 1), self.x_command())
        self.proc.plc_data.ChainStatus = "stopped"
        self.feedback(x2=750)
        self.assertEqual((450, 0), self.x_command())
        self.proc.plc_data.ChainStatus = "moving_reverse"
        self.feedback(x2=550)
        self.assertEqual((450, 0), self.x_command())
        self.proc.plc_data.ChainStatus = "moving_forward"
        self.proc.plc_data.ChainSpeed = 0
        self.assertEqual((450, 0), self.x_command())
        self.proc.plc_data.ChainSpeed = 50
        self.assertEqual((450, 1), self.x_command())
        self.assertFalse(self.planner.stop_chain_requested)

    def test_independent_sides_use_their_own_angles_and_stacks(self):
        self.proc.device_enable_mask |= 1 << 7
        self.proc._handle_config_update(6, {"spray_functions": ["in_up", "in_down"]})
        self.cloud()
        right = get_axis_map("xn_updown", "right")
        self.feedback(y1=200, y2=910, x1=450, x2=450)
        frame = self.planner.build_moving_frame(self.proc)
        self.assertEqual((180, 0), tuple(frame.AxisList[right[r]].Pos for r in ("r1", "r2")))
        self.assertEqual(1, frame.AxisList[self.left["x1"]].Status)
        self.proc.plc_data.AxisList[right["r1"]].Pos = 180
        self.frames["right"] = self.frames["left"]
        frame = self.planner.build_moving_frame(self.proc)
        self.assertEqual((490, 620), tuple(frame.AxisList[right[y]].Pos for y in ("y1", "y2")))
        self.assertEqual((200, 910), tuple(frame.AxisList[self.left[y]].Pos for y in ("y1", "y2")))
        self.assertFalse(self.planner.stop_chain_requested)

    def test_cleaning_extends_x_while_y_and_r_return_to_configured_positions(self):
        self.cloud()
        self.feedback(y1=200, y2=910, x1=450, x2=450)
        self.assertEqual((750, 1), self.x_command())
        self.cloud(count=0)
        self.proc.plc_data.Operate = 1 << 15
        axes = self.move()
        self.assertEqual((120, 40, 1500, 15, 40, 1500, 15), tuple(axis.Pos for axis in axes.values()))
        self.assertFalse(any(axis.Status for axis in axes.values()))
        self.assertTrue(self.planner.stop_chain_requested)  # 总调度清理保护。
        self.proc.plc_data.Operate = 0
        axes = self.move()
        self.assertEqual((60, 60), (axes["x1"].Pos, axes["x2"].Pos))
        self.assertFalse(self.planner.stop_chain_requested)

    def test_servo_fault_timeout_and_lidar_interlock_all_retract_before_returning_y_and_r(self):
        self.cloud()
        self.feedback(y1=200, y2=910, x1=450, x2=450)
        self.assertEqual((750, 1), self.x_command())
        for reason in ("servo", "timeout", "lidar"):
            with self.subTest(reason=reason):
                self.proc.plc_data.Status = 0 if reason == "servo" else 3
                self.proc.raw_data_timeout_active = reason == "timeout"
                self.proc.lidar_status = int(reason == "lidar")
                self.feedback(x1=450, x2=450)
                axes = self.move()
                self.assertEqual((60, 60, 200, 910, 0, 180), tuple(axes[k].Pos for k in ("x1", "x2", "y1", "y2", "r1", "r2")))
                self.assertFalse(any(axis.Status for axis in axes.values()))
                self.feedback(x1=60, x2=60)
                axes = self.move()
                self.assertEqual((40, 40, 15, 15), tuple(axes[k].Pos for k in ("y1", "y2", "r1", "r2")))

    def test_missing_x_feedback_is_not_equivalent_to_being_at_safe_position(self):
        self.cloud()
        self.cfg["safe_pos"][2] = 0
        self.feedback(x1=0, y1=200, y2=910)
        feedback = [None if index == self.left["x2"] else axis for index, axis in enumerate(self.proc.plc_data.AxisList)]
        with patch.object(self.proc.plc_data, "AxisList", feedback):
            axes = self.move()
            self.assertFalse(any(axis.Speed or axis.Status for axis in axes.values()))
            self.proc.device_enable_mask = 1
            axes = self.move()
        self.assertEqual((200, 910, 0, 180), tuple(axes[k].Pos for k in ("y1", "y2", "r1", "r2")))
        self.assertFalse(self.proc.device_origin_complete[2])

    def test_missing_feedback_during_same_angle_change_still_requires_full_return(self):
        self.cloud((1800, 1810, 2120, 2130))
        self.feedback(y1=200, y2=430, x1=450, x2=450)
        self.assertEqual((750, 1), self.x_command())
        self.proc._handle_config_update(2, {"spray_functions": ["in_up", "out_up"]})
        self.assertEqual((60, 0), self.x_command())
        self.feedback(r2=None)
        self.assertFalse(any(axis.Speed or axis.Status for axis in self.move().values()))
        self.feedback(r2=180)
        self.assertEqual((60, 0), self.x_command())
