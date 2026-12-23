import unittest
from types import SimpleNamespace
from unittest.mock import patch

from model.MovingFrameData import create_axis_list
from model.motionplan.complete_workpiece.preprogram import MotionPreProgramPlanning
from model.motionplan.motionutil.MachineAxisMap import get_axis_map, get_axis_position_limits, get_axis_safe_pos
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.preprogram.ProgramParameters import ProgramParameters
from model.utils.TomlLoader import TomlLoader


class PreProgramMotionTests(unittest.TestCase):
    def setUp(self):
        self.machines = TomlLoader.load("model/tomls/MachineConfig2.toml")
        self.spray = {"spray_pos_tolerance": 10, "r_tolerance": 2}
        self.planner = MotionPreProgramPlanning(MotionToTarget(spray_cfg=self.spray), self.spray)
        self.plc = SimpleNamespace(AxisList=create_axis_list(), Status=1, ChainStatus="moving_forward", ChainSpeed=45)
        self.select_machine(2)

    def select_machine(self, sn):
        self.cfg = self.machines[str(sn)]
        self.axes = get_axis_map(self.cfg["type"], self.cfg["install_orietation"])
        for name, index in self.axes.items():
            self.plc.AxisList[index].Pos = get_axis_safe_pos(self.cfg, name)
        self.block = SimpleNamespace(fifo_frame_pos=1000)
        self.program = ProgramParameters(self.cfg, self.spray).new_program()
        self.common = self.program["common"]
        step = self.program["steps"][0]
        self.inputs = step["inputs"]
        self.buttons = step["buttons"]
        self.buttons.update(spray_enable=True, gun_1=True)
        self.inputs.update(start=1000, end=1200)

    def feedback(self, **positions):
        for name, value in positions.items():
            self.plc.AxisList[self.axes[name]].Pos = value

    def move(self, fifo=None, *, done=False, stop=False):
        if fifo is not None:
            self.block.fifo_frame_pos = fifo
        commands, finished, stopped = self.planner.move(self.cfg, {}, self.plc, self.block, self.program)
        self.assertEqual((done, stop), (finished, stopped), self.planner.stage_text(self.cfg["sn"]))
        self.assertEqual(set(self.axes), set(commands))
        return commands

    def test_each_machine_maps_only_selected_guns_to_its_x_axes(self):
        for sn in range(8):
            with self.subTest(sn=sn):
                self.select_machine(sn)
                self.buttons["gun_1"] = False
                self.buttons[f"gun_{self.cfg['spray_num']}"] = True
                x = "x" if "x" in self.axes else f"x{self.cfg['spray_num']}"
                self.inputs[f"{x.upper()}_end"] = 300
                self.buttons["track_enable"] = True
                commands = self.move()
                self.assertEqual([x], [name for name, axis in commands.items() if axis.Status])
                self.assertEqual((300, self.inputs["speed_x"]), (commands[x].Pos, commands[x].Speed))
                if "z" in commands:
                    self.assertEqual((get_axis_position_limits(self.cfg, "z")[1], 45), (commands["z"].Pos, commands["z"].Speed))

    def test_counted_groups_wait_for_all_axes_and_finish_independently_of_tracking(self):
        self.inputs.update(X1_end=100, X2_end=200, Y1_end=300, y_repeat_count=2, end=1000)
        self.assertEqual(100, self.move()["x1"].Pos)
        self.feedback(x1=100, y1=300)
        commands = self.move(1030)
        self.assertEqual((100, 200, 0), tuple(commands[name].Pos for name in ("x1", "x2", "y1")))
        self.feedback(x2=200, y1=0)
        self.assertEqual(0, self.move()["x1"].Pos)
        self.feedback(x1=0, x2=0)
        commands = self.move()
        self.assertEqual((0, 0, 300, 1), (commands["x1"].Pos, commands["x1"].Speed, commands["y1"].Pos, commands["x1"].Status))
        self.feedback(y1=300)
        self.assertEqual(0, self.move()["y1"].Pos)
        self.feedback(y1=0)
        self.assertEqual(0, self.move()["x1"].Status)
        self.assertIn("关枪", self.planner.stage_text(2))
        self.move(1080, done=True)

    def test_zero_repeats_follow_conveyor_window_with_or_without_tracking(self):
        for tracking in (False, True):
            self.select_machine(3)
            self.buttons["track_enable"] = tracking
            self.inputs.update(X_end=200, x_repeat_count=0)
            for fifo in (1000, 1050, 1100):
                self.feedback(x=0)
                self.assertEqual(200, self.move(fifo)["x"].Pos)
                self.feedback(x=200)
                self.assertEqual(0, self.move()["x"].Pos)
            self.assertEqual(0, self.move(1200)["x"].Status)
            self.assertEqual(0, self.move(1250)["x"].Pos)
            self.feedback(x=0)
            self.move(done=True)

    def test_mixed_count_first_keeps_zero_repeat_group_running_until_end(self):
        self.inputs.update(X1_end=200, Y1_end=100, y_repeat_count=0)
        self.move()
        self.feedback(x1=200)
        self.move()
        self.feedback(x1=0)
        commands = self.move(1150)
        self.assertEqual((0, 100, 1), (commands["x1"].Speed, commands["y1"].Pos, commands["x1"].Status))
        self.assertEqual(0, self.move(1200)["x1"].Status)

    def test_mixed_window_first_holds_zero_repeat_group_until_positive_count_finishes(self):
        self.inputs.update(X1_end=200, Y1_end=100, y_repeat_count=0)
        self.move()
        self.feedback(y1=55)
        commands = self.move(1200)
        self.assertEqual((55, 0, 1), (commands["y1"].Pos, commands["y1"].Speed, commands["x1"].Status))
        self.feedback(x1=200)
        self.assertEqual(0, self.move()["x1"].Pos)
        self.feedback(x1=0)
        self.assertEqual(0, self.move()["x1"].Status)

    def test_standby_preposition_entry_and_slow_return(self):
        self.common.update(x_standby_position=75, y_standby_position=40, r_standby_position=-12, z_standby_position=900, z_slow_return_speed=22)
        self.inputs.update(X1_start=250, X1_end=400, Y1_start=100, Y1_end=100, R1_start=-30, R1_end=-30)
        self.buttons["slow_return_enable"] = True
        commands = self.move(800)
        self.assertEqual((0, 40, -12, 900), tuple(commands[name].Pos for name in ("x1", "y1", "r1", "z")))
        self.feedback(z=900)
        self.assertEqual(0, self.move(950)["x1"].Pos)
        self.feedback(y1=100, r1=-27)
        self.assertEqual(0, self.move()["x1"].Pos)
        self.feedback(r1=-28)
        self.assertEqual(175, self.move()["x1"].Pos)
        self.feedback(x1=175)
        approach = self.move(1000)["x1"]
        self.assertEqual((250, 0), (approach.Pos, approach.Status))
        self.feedback(x1=250)
        commands = self.move()
        self.assertEqual((400, 1), (commands["x1"].Pos, commands["x1"].Status))
        self.assertEqual((get_axis_safe_pos(self.cfg, "z"), 22), (commands["z"].Pos, commands["z"].Speed))

    def test_short_stroke_rotation_counts_using_angular_tolerance_and_reversed_range(self):
        self.inputs.update(R1_end=-3, speed_r=55, end=1000)
        for _ in range(3):
            first = self.move()["r1"]
            self.assertEqual((-3, 55), (first.Pos, first.Speed))
        self.feedback(r1=-2)
        self.assertEqual(0, self.move()["r1"].Pos)
        self.feedback(r1=0)
        self.assertEqual(0, self.move()["x1"].Status)

    def test_overdue_steps_skip_individually_restart_never_resumes_old_step(self):
        for i in (1, 2):
            step = self.program["steps"][i]
            step["inputs"].update(start=1000 + 300 * i, end=1200 + 300 * i)
            step["buttons"].update(spray_enable=True, gun_2=True)
        self.assertEqual(1, self.move()["x1"].Status)
        self.planner.reset_state(2)
        with self.assertLogs(level="WARNING") as logs:
            self.assertEqual(1, self.move(1600)["x2"].Status)
        self.assertEqual(2, len(logs.records))
        self.block = SimpleNamespace(fifo_frame_pos=1850)
        self.assertFalse(any(axis.Status for axis in self.move(done=True).values()))

    def test_step_transition_closes_guns_and_waits_for_safe_before_repositioning(self):
        self.inputs.update(X1_end=100, x_repeat_count=0)
        step = self.program["steps"][1]
        step["inputs"].update(start=1300, end=1400)
        step["buttons"].update(spray_enable=True, gun_2=True)
        self.move()
        self.feedback(x1=80, y1=230)
        commands = self.move(1200)
        self.assertEqual((0, 230, 0), (commands["x1"].Pos, commands["y1"].Pos, commands["x1"].Status))
        self.feedback(x1=0)
        self.assertEqual(0, self.move(1250)["y1"].Pos)
        self.feedback(y1=0)
        self.assertEqual(1, self.move(1300)["x2"].Status)

    def test_idle_disabled_program_and_rotation_y_first(self):
        self.select_machine(4)
        self.buttons["spray_enable"] = False
        self.feedback(y=100, x=300, r1=45)
        commands = self.move()
        self.assertEqual((0, 300, 45, 0), (commands["y"].Pos, commands["x"].Pos, commands["r1"].Pos, commands["x"].Status))
        self.feedback(y=0)
        self.assertEqual(0, self.move()["x"].Pos)
        self.feedback(x=0, r1=0)
        self.move(done=True)

    def test_stopped_holds_reverse_cancels_and_program_change_clears_state(self):
        self.inputs.update(X1_end=100)
        self.move()
        self.feedback(x1=55)
        self.plc.ChainStatus = "stopped"
        paused = self.move()["x1"]
        self.assertEqual((55, 0, 0), (paused.Pos, paused.Speed, paused.Status))
        self.plc.ChainStatus = "moving_forward"
        self.assertEqual(1, self.move()["x1"].Status)
        self.plc.ChainStatus = "moving_reverse"
        self.assertEqual(0, self.move()["x1"].Status)
        self.feedback(x1=0)
        self.assertEqual(0, self.move()["x1"].Status)
        self.plc.ChainStatus = "moving_forward"
        self.assertEqual(0, self.move(done=True)["x1"].Status)
        self.program = self.program.copy()
        self.assertEqual(1, self.move()["x1"].Status)

    def test_reverse_does_not_consume_waiting_workpieces(self):
        self.plc.ChainStatus = "moving_reverse"
        self.assertFalse(any(axis.Status for axis in self.move(950).values()))
        self.plc.ChainStatus = "moving_forward"
        self.assertFalse(any(axis.Status for axis in self.move(960).values()))
        self.plc.ChainStatus = "moving_reverse"
        self.assertFalse(any(axis.Status for axis in self.move(940).values()))
        self.plc.ChainStatus = "moving_forward"
        self.assertEqual(1, self.move(1000)["x1"].Status)

    def test_fault_stops_tracking_and_latches_until_reset(self):
        self.buttons["track_enable"] = True
        self.move()
        self.feedback(z=get_axis_position_limits(self.cfg, "z")[1] - 10)
        self.assertFalse(any(axis.Speed or axis.Status for axis in self.move(stop=True).values()))
        self.assertIn("上限", self.planner.stage_text(2))
        self.feedback(z=get_axis_safe_pos(self.cfg, "z"))
        self.move(stop=True)
        self.planner.reset_state()
        self.assertEqual(1, self.move()["x1"].Status)
        self.plc.AxisList = []
        self.assertFalse(any(axis.Speed or axis.Status for axis in self.move(stop=True).values()))
        self.assertIn("反馈缺失", self.planner.stage_text(2))

    def test_unusable_speeds_or_servo_fault_abort_before_spraying(self):
        self.inputs.update(X1_end=200, speed_x=0)
        self.assertEqual(0, self.move(stop=True)["x1"].Status)
        self.select_machine(2)
        self.buttons["slow_return_enable"] = True
        self.common["z_slow_return_speed"] = 0
        self.assertEqual(0, self.move(stop=True)["x1"].Status)
        self.select_machine(2)
        self.plc.Status = 0
        self.assertEqual(0, self.move(stop=True)["x1"].Status)

    def test_stall_on_short_stroke_without_z_closes_the_gun_and_names_the_axis(self):
        self.select_machine(3)
        self.inputs.update(X_end=3)
        with patch(f"{MotionPreProgramPlanning.__module__}.monotonic", side_effect=[0, 4.9, 5]):
            self.assertEqual(1, self.move()["x"].Status)
            self.assertEqual(1, self.move()["x"].Status)
            self.assertFalse(any(axis.Speed or axis.Status for axis in self.move(stop=True).values()))
        self.assertIn("X 轴", self.planner.stage_text(3))
        self.assertIn("无进展", self.planner.stage_text(3))

    def test_axis_progress_and_chain_pause_restart_the_timer_but_feedback_jitter_does_not(self):
        self.planner = MotionPreProgramPlanning(MotionToTarget(spray_cfg=self.spray), {**self.spray, "preprogram_stall_timeout_s": 2.5})
        self.inputs.update(X1_end=100, X2_end=300)
        with patch(f"{MotionPreProgramPlanning.__module__}.monotonic", side_effect=[0, 2, 4, 30, 32, 32.5]):
            self.move()
            self.feedback(x1=100, x2=50)
            self.move()
            self.move()
            self.plc.ChainStatus = "stopped"
            self.move()
            self.plc.ChainStatus = "moving_forward"
            self.move()
            self.feedback(x2=49)
            self.move()
            self.feedback(x2=50)
            self.assertEqual(0, self.move(stop=True)["x1"].Status)
        self.assertIn("X2 轴", self.planner.stage_text(2))

    def test_stalled_gun_approach_and_rotation_abort_without_stationary_axis_false_positives(self):
        self.select_machine(7)
        self.inputs.update(X_start=50, X_end=50)
        self.common["x_standby_position"] = 50
        with patch(f"{MotionPreProgramPlanning.__module__}.monotonic", side_effect=[0, 5]):
            self.assertEqual(0, self.move()["x"].Status)
            self.move(stop=True)
        self.assertIn("X 轴", self.planner.stage_text(7))
        self.select_machine(6)
        self.inputs["R2_end"] = -5
        with patch(f"{MotionPreProgramPlanning.__module__}.monotonic", side_effect=[0, 5]):
            self.move()
            self.move(stop=True)
        self.assertIn("R2 轴", self.planner.stage_text(6))

    def test_z_tracks_during_approach_and_closed_gun_delay_until_retracting(self):
        self.buttons["track_enable"] = True
        self.inputs.update(X1_start=80, X1_end=80)
        self.common["x_standby_position"] = 80
        upper = get_axis_position_limits(self.cfg, "z")[1]
        approach = self.move()
        self.assertEqual((80, 0, upper, 45), (approach["x1"].Pos, approach["x1"].Status, approach["z"].Pos, approach["z"].Speed))
        self.feedback(x1=80)
        self.assertEqual(1, self.move()["x1"].Status)
        for fifo in (1200, 1230):
            commands = self.move(fifo)
            self.assertEqual((0, 0, upper, 45), (commands["x1"].Speed, commands["x1"].Status, commands["z"].Pos, commands["z"].Speed))
        self.feedback(z=upper - self.spray["spray_pos_tolerance"])
        self.assertFalse(any(axis.Speed or axis.Status for axis in self.move(1250, stop=True).values()))
        self.assertIn("上限", self.planner.stage_text(2))

    def test_z_limit_is_checked_on_the_exact_frame_a_counted_step_completes(self):
        self.inputs["X1_end"] = 200
        self.buttons["track_enable"] = True
        self.move()
        self.feedback(x1=200)
        self.move()
        self.feedback(x1=0, z=get_axis_position_limits(self.cfg, "z")[1])
        self.assertEqual(0, self.move(stop=True)["x1"].Status)
        self.assertIn("上限", self.planner.stage_text(2))
