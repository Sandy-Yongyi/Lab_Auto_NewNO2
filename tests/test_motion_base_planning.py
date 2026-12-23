import queue
import shutil
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from acquisition_sdk import AxisFrameData, FrameAxisData, FrameQueueManager
from control.ControlCenter import ControlCenter
from control.PipelineRuntime import PipelineRuntime
from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.MovingFrameData import ReceiveMovingFrameData, SendMovingFrameData
from model.motionplan.BasePositionConfig import DEFAULT_BASE_TIMEOUT_S, MAX_BASE_TIMEOUT_S, base_pairs, constrain_spray_strokes, save_base_positions
from model.motionplan.MotionBasePlanning import BASE_ENABLE_MASK
from model.motionplan.continuous_bidirectional.ContinuousLidarScan import ContinuousLidarScan
from model.motionplan.motionutil.DeviceEnableHelper import AUTO_MODE_BIT
from model.motionplan.motionutil.MachineAxisMap import get_axis_map, get_axis_position_limits
from model.utils.QueueUtil import DropOldestQueue
from model.utils.StrategyUtil import STRATEGY_CODE_MAP
from model.utils.TomlLoader import TomlLoader
from model.utils.UiTelemetry import UiStatusPublisher


class BasePlanningTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def make_process(self, code=1, *, adjusting=True):
        self.path = self.root / f"MachineConfig{code}.toml"
        shutil.copyfile(Path("model/tomls") / self.path.name, self.path)
        self.original = self.path.read_bytes()
        proc = PlcCommunicationProcess(queue.Queue(), queue.Queue(), queue.Queue(), strategy_name=STRATEGY_CODE_MAP[code], config_dir=str(self.root))
        proc.machine_config = TomlLoader.load(proc.machine_config_path)
        proc._initialize_device_runtime_state(False)
        proc.plc_connected = True
        proc.plc_data = ReceiveMovingFrameData(Status=1, Operate=-32768, HeartBeat=591)
        proc.pc_auto_mode = True
        proc.device_enable_mask = 1
        proc.lidar_status_queue = DropOldestQueue(1)
        proc.lidar_occlusion_counts[2] = 10
        for _ in range(5):
            proc._record_manual_chain_feedback()
        self.system_config = self.root / "SystemConfig.toml"
        self.system_config.write_text('left_lidar_ids = ["1"]\nright_lidar_ids = ["2"]\n', encoding="utf-8")
        proc.frame_queue_manager = FrameQueueManager(str(self.system_config), y_max=1110, x_max=10, machine_config=proc.machine_config, strategy_name=proc.strategy_name)
        if code == 3:
            proc.continuous_scan = ContinuousLidarScan({"max_swing_pulse": 3000}, {"spray_pos_tolerance": 10})
            proc.continuous_scan.update(proc.plc_data)
            proc.continuous_scan_pending = False
            proc.continuous_reported_error = ""
        if adjusting:
            self.set_mode(proc, True)
            self.assertEqual("ready", proc.base_planner.state.stage, proc.base_planner.state.message)
        return proc

    def set_mode(self, proc, enabled, **overrides):
        message = dict(base_adjustment=enabled, base_mode_request_id=proc.base_planner.state.mode_request_id + 1, plc_generation=0, requested_at=time.monotonic())
        proc.control_queue.put({**message, **overrides})
        proc._update_enable_value()
        return proc.base_planner.build_moving_frame(proc)

    def submit(self, proc, targets=(100, 200, 300), **changes):
        request = dict(base_targets=targets, base_request_id=proc.base_planner.state.request_id + 1, plc_generation=0, requested_at=time.monotonic())
        request["base_mode_request_id"] = proc.base_planner.state.mode_request_id
        proc.control_queue.put({**request, **changes})
        proc._update_enable_value()
        return proc._axis_to_moving_frame()

    def check_frame(self, proc, frame, moving=None):
        moving = moving or {}
        decoded, _ = SendMovingFrameData.from_bytes(frame.to_bytes())
        self.assertEqual((591, 10), (decoded.HeartBeat, decoded.LidarList[2].OcclPointCount))
        self.assertEqual(moving, {i: (a.Pos, a.Speed) for i, a in enumerate(decoded.AxisList) if a.Speed})
        self.assertFalse(any(a.Status for a in decoded.AxisList))
        for i, axis in enumerate(decoded.AxisList):
            if i not in moving and proc.plc_data.AxisList[i] is not None:
                self.assertEqual(proc.plc_data.AxisList[i].Pos, axis.Pos)

    def test_manual_mode_owns_all_axes_from_x_retraction_until_explicit_exit(self):
        for code in STRATEGY_CODE_MAP:
            with self.subTest(code=code):
                proc = self.make_process(code, adjusting=False)
                auto = Mock()
                auto.build_moving_frame.return_value = SendMovingFrameData()
                proc.frame_by_frame_motion_planner = proc.complete_workpiece_planner = proc.continuous_bidirectional_planner = auto
                proc.device_enable_mask = 7
                proc.last_operate_state = 7
                proc.device_returning_to_origin[0] = True
                axes = proc.plc_data.AxisList
                expected: dict[int, tuple[int, int]] = {}
                for cfg in proc.machine_config.values():
                    proc.runtime_machine_config[cfg["sn"]]["x_pos_speed"] = 123
                    for name, index in get_axis_map(cfg["type"], cfg["install_orietation"]).items():
                        if name.startswith("x"):
                            axes[index].Pos = 45
                            expected[index] = (0, 123)
                        elif name != "z":
                            axes[index].Pos = index + 5
                self.assertEqual(24, len(expected))
                frame = self.set_mode(proc, True)
                self.assertEqual((1, 1), (proc.device_enable_mask, frame.Operate))
                self.assertEqual("preparing", proc.base_planner.state.stage)
                self.check_frame(proc, proc._axis_to_moving_frame(), expected)
                self.check_frame(proc, self.submit(proc))
                self.assertIn("X", proc.base_planner.snapshot(proc).ready_error)
                for index in expected:
                    axes[index].Pos = 0
                axes[77].Speed = 1
                self.check_frame(proc, proc._axis_to_moving_frame())
                self.assertEqual("preparing", proc.base_planner.state.stage)
                axes[77].Speed = 0
                self.check_frame(proc, proc._axis_to_moving_frame())
                self.assertEqual("ready", proc.base_planner.state.stage)
                self.assertEqual("", proc.base_planner.snapshot(proc).ready_error)
                self.check_frame(proc, proc._axis_to_moving_frame())
                self.assertFalse(any(proc.device_returning_to_origin.values()))
                self.assertEqual(0, proc.last_operate_state)
                self.assertEqual(1, self.set_mode(proc, False).Operate)
                self.assertEqual(1, proc.device_enable_mask)
                self.assertFalse(proc.base_planner.state.exclusive)
                auto.build_moving_frame.assert_not_called()
                proc._axis_to_moving_frame()
                auto.build_moving_frame.assert_called_once()

    def test_targets_require_active_mode_and_match_the_current_session(self):
        proc = self.make_process(adjusting=False)
        proc.device_enable_mask = BASE_ENABLE_MASK
        self.check_frame(proc, self.submit(proc))
        self.assertFalse(proc.base_planner.state.adjusting)
        self.assertIn("开启", proc.base_planner.state.message)
        self.set_mode(proc, True)
        original_id = proc.base_planner.state.mode_request_id
        self.set_mode(proc, False)
        self.set_mode(proc, True)
        self.check_frame(proc, self.submit(proc, base_mode_request_id=original_id))
        self.assertEqual("rejected", proc.base_planner.state.stage)
        self.check_frame(proc, self.submit(proc), {30: (300, 100), 69: (300, 100)})

    def test_open_interlocks_and_x_retraction_failure_hold_all_axes(self):
        proc = self.make_process(adjusting=False)
        proc.device_enable_mask = 0
        self.assertIsNone(self.set_mode(proc, True))
        self.assertIn("总使能", proc.base_planner.state.message)
        proc.device_enable_mask = 1
        proc.manual_chain_control = 3
        self.assertIsNone(self.set_mode(proc, True))
        self.assertIn("链条", proc.base_planner.state.message)
        proc.manual_chain_control = 0
        self.assertIsNone(self.set_mode(proc, True, requested_at=time.monotonic() - 3))
        self.assertIsNone(self.set_mode(proc, True, plc_generation=99))
        proc.plc_data.AxisList[2].Pos = 123
        proc.plc_data.AxisList[77].Pos = 45
        proc.runtime_machine_config[7]["x_pos_speed"] = 0
        self.set_mode(proc, True)
        self.assertEqual("blocked", proc.base_planner.state.stage)
        self.check_frame(proc, proc._axis_to_moving_frame())
        self.assertIn("速度", proc.base_planner.state.message)
        proc.runtime_machine_config[7]["x_pos_speed"] = 100
        self.check_frame(proc, self.submit(proc))
        self.assertEqual("blocked", proc.base_planner.state.stage)

    def test_retraction_uses_each_x_safe_position_and_limit_then_stops_on_timeout(self):
        proc = self.make_process(adjusting=False)
        cfg = proc.machine_config["7"]
        cfg["safe_pos"][1] = 7
        cfg["max_limit_speed"][1] = 80
        proc.runtime_machine_config[7]["x_pos_speed"] = 100
        proc.plc_data.AxisList[77].Pos = 60
        proc.runtime_spray_config["base_move_timeout_s"] = 3
        with patch("model.motionplan.MotionBasePlanning.time.monotonic", return_value=10.0) as clock:
            self.set_mode(proc, True)
            self.check_frame(proc, proc._axis_to_moving_frame(), {77: (7, 80)})
            clock.return_value = 14.0
            self.check_frame(proc, proc._axis_to_moving_frame())
        self.assertEqual("blocked", proc.base_planner.state.stage)
        self.assertIn("超时（3 秒）", proc.base_planner.snapshot(proc).ready_error)
        self.assertEqual(1, self.set_mode(proc, False).Operate)
        self.assertEqual(self.original, self.path.read_bytes())

    def test_cloud_blocks_entry_and_interrupts_preparation_and_waiting_in_all_modes(self):
        for code in STRATEGY_CODE_MAP:
            for phase in ("idle", "preparing", "ready"):
                with self.subTest(code=code, phase=phase):
                    proc = self.make_process(code, adjusting=False)
                    if phase == "preparing":
                        proc.plc_data.AxisList[2].Pos = 123
                    if phase != "idle":
                        self.set_mode(proc, True)
                    manager = proc.frame_queue_manager
                    if code == 1:
                        manager.push_frame("left", AxisFrameData([FrameAxisData(0, 1, 0)]))
                    elif code == 2:
                        manager.queues["right"][7][-1] = {"data": object()}
                    else:
                        manager.frame_stack["right"][0] = object()
                    if phase == "idle":
                        self.assertIsNone(self.set_mode(proc, True))
                        self.assertFalse(proc.base_planner.state.adjusting)
                    else:
                        frame = proc._axis_to_moving_frame()
                        self.check_frame(proc, frame)
                        self.assertEqual((1, AUTO_MODE_BIT), (frame.Status, frame.Operate))
                        self.assertEqual("blocked", proc.base_planner.state.stage)
                    self.assertIn("工件", proc.base_planner.state.message)
                    self.check_frame(proc, self.submit(proc))
                    self.assertEqual(self.original, self.path.read_bytes())

    def test_abort_and_completion_lock_all_motion_even_after_disable_and_reenable_requests(self):
        for completed in (True, False):
            proc = self.make_process()
            self.submit(proc)
            if completed:
                for group, z in ((2, 300), (1, 200), (0, 100)):
                    for index in ((0, 39), (5, 44), (30, 69))[group]:
                        proc.plc_data.AxisList[index].Pos = z
                    proc._axis_to_moving_frame()
                self.assertEqual("completed", proc.base_planner.state.stage)
            else:
                self.set_mode(proc, False)
                self.assertEqual("failed", proc.base_planner.state.stage)
            proc.manual_chain_control = 1
            for enabled in (False, True):
                self.set_mode(proc, enabled)
                proc.control_queue.put({"device_enable_mask": 511})
                proc.control_queue.put({"manual_chain_action": "forward", "plc_generation": 0})
                proc._update_enable_value()
                frame = proc._axis_to_moving_frame()
                self.check_frame(proc, frame)
                self.assertEqual((0, 0, 0, 0), (proc.device_enable_mask, frame.Operate, frame.ChainControl & 2, frame.ChainSpeed))
                self.assertTrue(proc.base_planner.state.finished)
                self.assertFalse(proc.base_planner.state.adjusting)
                self.assertIn("启动软件" if not completed else "重启软件", proc.base_planner.state.message)

    def test_absent_aborted_and_malformed_requests_do_not_start_or_repeat_motion(self):
        proc = self.make_process(adjusting=False)
        planner = proc.base_planner
        self.assertIsNone(planner.build_moving_frame(proc))
        planner.request({"base_targets": (100, 200, 300), "base_request_id": 1, "plc_generation": 0, "requested_at": time.monotonic()})
        planner.abort("取消待处理请求")
        self.assertIsNone(planner.build_moving_frame(proc))
        self.set_mode(proc, True)
        for changes in ({"base_request_id": None}, {"requested_at": None}, {"requested_at": "invalid"}, {"targets": None},
                        {"targets": ((100, 80), (200,), (300, 500))}, {"targets": ((100, 80), (200, False), (300, 500))}, {"targets": ((100, 80), (200, 150), (300, 5001))}):
            with self.subTest(changes=changes):
                frame = self.submit(proc, **changes)
                self.assertEqual(AUTO_MODE_BIT | BASE_ENABLE_MASK, frame.Operate)
                self.check_frame(proc, frame)
                self.assertEqual("rejected", planner.state.stage)
                self.check_frame(proc, proc._axis_to_moving_frame())
        self.assertEqual(self.original, self.path.read_bytes())

    def test_invalid_order_on_either_side_rejects_entire_move_without_restart(self):
        for code in STRATEGY_CODE_MAP:
            with self.subTest(code=code):
                proc = self.make_process(code)
                axes = proc.plc_data.AxisList
                for index in (0, 39):
                    axes[index].Pos = 100
                for index in (5, 44, 30, 69):
                    axes[index].Pos = 200
                # 原先会将 2000 下调至 200，随后把内翻转移到 0 并锁定。现在两侧都不得移动。
                for targets in ((0, 2000, 200), ((0, 0), (2000, 200), (200, 300)), ((0, 240), (200, 200), (300, 300))):
                    self.check_frame(proc, self.submit(proc, targets))
                    state = proc.base_planner.state
                    self.assertEqual("rejected", state.stage)
                    self.assertIn("不符合", state.message)
                    self.assertTrue(state.adjusting)
                    self.assertFalse(state.locked)
                    self.assertEqual((), state.targets)
                    self.check_frame(proc, proc._axis_to_moving_frame())
                    self.assertEqual(self.original, self.path.read_bytes())
                self.check_frame(proc, self.submit(proc, (0, 200, 300)), {30: (300, 100), 69: (300, 100)})
                self.assertEqual("moving", proc.base_planner.state.stage)

    def test_three_strategies_wait_for_each_pair_before_committing_and_lock_until_restart(self):
        for code in STRATEGY_CODE_MAP:
            with self.subTest(code=code):
                proc = self.make_process(code)
                axes = proc.plc_data.AxisList
                axes[1].Pos = 234
                axes[4].Pos = -36
                self.assertEqual("", proc.base_planner.snapshot(proc).ready_error)
                frame = self.submit(proc, (1000, 1000, 1200))
                self.assertEqual(AUTO_MODE_BIT | BASE_ENABLE_MASK, frame.Operate)
                self.assertEqual(((1000, 1000), (1000, 1000), (1200, 1200)), proc.base_planner.state.targets)
                self.check_frame(proc, frame, {30: (1200, 100), 69: (1200, 100)})
                axes[30].Pos = 1200
                axes[69].Pos = 1199
                self.check_frame(proc, proc._axis_to_moving_frame(), {69: (1200, 100)})
                axes[69].Pos = 1200
                axes[69].Speed = 1
                self.check_frame(proc, proc._axis_to_moving_frame())
                axes[69].Speed = 0
                self.check_frame(proc, proc._axis_to_moving_frame(), {5: (1000, 100), 44: (1000, 100)})
                axes[44].Pos = 1000
                self.check_frame(proc, proc._axis_to_moving_frame(), {5: (1000, 100)})
                axes[5].Pos = 1000
                self.check_frame(proc, proc._axis_to_moving_frame(), {0: (1000, 100), 39: (1000, 100)})
                axes[0].Pos = 1000
                self.check_frame(proc, proc._axis_to_moving_frame(), {39: (1000, 100)})
                self.assertEqual(self.original, self.path.read_bytes())
                axes[39].Pos = 1000
                self.check_frame(proc, proc._axis_to_moving_frame())
                self.assertEqual("completed", proc.base_planner.state.stage)
                self.assertIn("停止完成", proc.base_planner.state.message)
                self.check_frame(proc, self.submit(proc, (0, 0, 0)))
                saved = TomlLoader.load(self.path)
                for pair, target, zero, stroke in zip(base_pairs(saved), (1000, 1000, 1200), (2000, 2500, 3000), (0, 200, 3800)):
                    for device in pair:
                        self.assertEqual(zero, device["z_position"])
                        self.assertEqual(stroke, device["max_limit_pos"][0])
                        self.assertEqual((target, target + stroke), get_axis_position_limits(device, "z"))
                self.assertEqual(proc.machine_config["7"], saved["7"])

    def test_independent_targets_wait_for_each_pair_and_save_distinct_strokes(self):
        proc = self.make_process()
        axes = proc.plc_data.AxisList
        axes[0].Pos, axes[5].Pos, axes[30].Pos = 800, 1800, 3000
        axes[39].Pos, axes[44].Pos, axes[69].Pos = 50, 100, 250
        proc.machine_config["6"]["z_zeroing_speed"] = 65
        TomlLoader.save(proc.machine_config, self.path)
        before = self.path.read_bytes()

        # 右侧目标低于左侧前车，仍满足右侧自身顺序。
        targets = ((1000, 200), (2500, 200), (4000, 300))
        frame = self.submit(proc, targets)
        self.assertEqual(targets, proc.base_planner.state.targets)
        self.check_frame(proc, frame, {30: (4000, 100), 69: (300, 65)})
        axes[69].Pos = 300
        self.check_frame(proc, proc._axis_to_moving_frame(), {30: (4000, 100)})
        axes[30].Pos, axes[30].Speed = 4000, 1
        self.check_frame(proc, proc._axis_to_moving_frame())
        axes[30].Speed = 0
        self.check_frame(proc, proc._axis_to_moving_frame(), {5: (2500, 100), 44: (200, 100)})
        axes[5].Pos = 2500
        self.check_frame(proc, proc._axis_to_moving_frame(), {44: (200, 100)})
        axes[44].Pos = 200
        self.check_frame(proc, proc._axis_to_moving_frame(), {0: (1000, 100), 39: (200, 100)})
        axes[0].Pos, axes[39].Pos, axes[39].Speed = 1000, 200, -2
        self.check_frame(proc, proc._axis_to_moving_frame())
        self.assertEqual("moving", proc.base_planner.state.stage)
        self.assertEqual(before, self.path.read_bytes())
        axes[39].Speed = 0
        self.check_frame(proc, proc._axis_to_moving_frame())
        self.assertEqual("completed", proc.base_planner.state.stage)
        for pair, positions, strokes in zip(base_pairs(TomlLoader.load(self.path)), targets, ((1500, 0), (1500, 100), (1000, 4700))):
            self.assertEqual(positions, tuple(device["safe_pos"][0] for device in pair))
            self.assertEqual(strokes, tuple(device["max_limit_pos"][0] for device in pair))

    def test_x_tolerance_applies_to_preparation_confirmation_and_z_motion_in_all_modes(self):
        for code in STRATEGY_CODE_MAP:
            with self.subTest(code=code):
                proc = self.make_process(code, adjusting=False)
                proc.runtime_spray_config["spray_pos_tolerance"] = 7
                proc.machine_config["7"]["safe_pos"][1] = 50
                TomlLoader.save(proc.machine_config, self.path)
                axis = proc.plc_data.AxisList[77]
                axis.Pos = 42
                self.set_mode(proc, True)
                self.check_frame(proc, proc._axis_to_moving_frame(), {77: (50, 500)})
                axis.Pos, axis.Speed = 43, 1
                proc._axis_to_moving_frame()
                self.assertEqual("preparing", proc.base_planner.state.stage)
                axis.Speed = 0
                self.check_frame(proc, proc._axis_to_moving_frame())
                self.assertEqual("ready", proc.base_planner.state.stage)
                self.assertEqual("", proc.base_planner.snapshot(proc).ready_error)
                axis.Pos = 57
                self.check_frame(proc, self.submit(proc), {30: (300, 100), 69: (300, 100)})
                self.check_frame(proc, proc._axis_to_moving_frame(), {30: (300, 100), 69: (300, 100)})
                axis.Pos = 58
                self.check_frame(proc, proc._axis_to_moving_frame())
                self.assertEqual("failed", proc.base_planner.state.stage)
                self.assertIn("安全位置", proc.base_planner.state.message)

    def test_z_tolerance_waits_for_settled_feedback_and_saves_measured_gaps_in_all_modes(self):
        targets = ((500, 100), (2000, 1000), (3000, 2500))
        for code in STRATEGY_CODE_MAP:
            with self.subTest(code=code):
                proc = self.make_process(code, adjusting=False)
                proc.runtime_spray_config["spray_pos_tolerance"] = 20
                self.set_mode(proc, True)
                axes = proc.plc_data.AxisList
                self.check_frame(proc, self.submit(proc, targets), {30: (3000, 100), 69: (2500, 100)})
                # 现场反馈的 Speed 始终为零，左侧途经目标后仍有几帧位置变化。
                axes[69].Pos = 2504
                for left in (2984, 2992, 3000, 3004, 3004, 2996, 2996):
                    axes[30].Pos = left
                    frame = proc._axis_to_moving_frame()
                    self.assertEqual((0, 0), (frame.AxisList[5].Speed, frame.AxisList[44].Speed))
                    self.assertEqual("moving", proc.base_planner.state.stage)
                self.check_frame(proc, proc._axis_to_moving_frame(), {5: (2000, 100), 44: (1000, 100)})
                axes[5].Pos, axes[44].Pos = 1980, 1021
                for _ in range(3):
                    frame = proc._axis_to_moving_frame()
                self.check_frame(proc, frame, {44: (1000, 100)})
                axes[44].Pos, axes[44].Speed = 1020, 1
                for _ in range(3):
                    self.check_frame(proc, proc._axis_to_moving_frame(), {44: (1000, 100)})
                axes[44].Speed = 0
                for _ in range(2):
                    self.check_frame(proc, proc._axis_to_moving_frame(), {44: (1000, 100)})
                self.check_frame(proc, proc._axis_to_moving_frame(), {0: (500, 100), 39: (100, 100)})
                axes[0].Pos, axes[39].Pos = 504, 96
                for _ in range(2):
                    proc._axis_to_moving_frame()
                    self.assertEqual(self.original, self.path.read_bytes())
                self.check_frame(proc, proc._axis_to_moving_frame())
                self.assertEqual("completed", proc.base_planner.state.stage)
                self.assertEqual(targets, proc.base_planner.state.targets)
                saved = base_pairs(TomlLoader.load(self.path))
                for pair, positions, strokes in zip(saved, ((504, 96), (1980, 1020), (2996, 2504)), ((1476, 924), (1016, 1484), (2004, 2496))):
                    self.assertEqual(positions, tuple(device["safe_pos"][0] for device in pair))
                    self.assertEqual(strokes, tuple(device["max_limit_pos"][0] for device in pair))

    def test_small_move_requires_actual_motion_and_does_not_relax_neighbor_limit(self):
        proc = self.make_process(adjusting=False)
        proc.runtime_spray_config["spray_pos_tolerance"] = 20
        self.set_mode(proc, True)
        self.check_frame(proc, self.submit(proc, ((0, 0), (10, 0), (10, 0))), {30: (10, 100)})
        for _ in range(4):
            self.check_frame(proc, proc._axis_to_moving_frame(), {30: (10, 100)})
        proc.plc_data.AxisList[30].Pos = 8
        for _ in range(3):
            frame = proc._axis_to_moving_frame()
            self.assertEqual(0, frame.AxisList[5].Speed)
        self.assertEqual("failed", proc.base_planner.state.stage)
        self.assertIn("超出当前可用行程", proc.base_planner.state.message)
        self.assertEqual(self.original, self.path.read_bytes())

    def test_z_tolerance_does_not_allow_negative_feedback_or_drift_after_settling(self):
        for drift in (False, True):
            with self.subTest(drift=drift):
                proc = self.make_process(adjusting=False)
                proc.runtime_spray_config["spray_pos_tolerance"] = 20
                self.set_mode(proc, True)
                axes = proc.plc_data.AxisList
                axes[30].Pos = 100
                if drift:
                    self.submit(proc, (100, 200, 300))
                    axes[30].Pos, axes[69].Pos = 296, 304
                    for _ in range(3):
                        proc._axis_to_moving_frame()
                    axes[30].Pos = 297
                else:
                    self.submit(proc, (0, 0, 0))
                    axes[30].Pos = -4
                self.check_frame(proc, proc._axis_to_moving_frame())
                self.assertEqual("failed", proc.base_planner.state.stage)
                self.assertIn("偏离保持位置" if drift else "超出物理行程", proc.base_planner.state.message)
                self.assertEqual(self.original, self.path.read_bytes())

    def test_one_side_can_remain_at_rest_for_the_entire_command(self):
        for targets, indices in ((((10, 0), (20, 0), (30, 0)), (30, 5, 0)), (((0, 10), (0, 20), (0, 30)), (69, 44, 39))):
            with self.subTest(targets=targets):
                proc = self.make_process()
                frame = self.submit(proc, targets)
                for index, target in zip(indices, (30, 20, 10)):
                    self.check_frame(proc, frame, {index: (target, 100)})
                    proc.plc_data.AxisList[index].Pos = target
                    frame = proc._axis_to_moving_frame()
                self.check_frame(proc, frame)
                self.assertEqual("completed", proc.base_planner.state.stage)

    def test_opposite_order_requirements_reject_both_rails_before_motion(self):
        proc = self.make_process()
        axes = proc.plc_data.AxisList
        axes[0].Pos, axes[5].Pos, axes[30].Pos = 600, 800, 900
        axes[39].Pos, axes[44].Pos, axes[69].Pos = 100, 300, 400
        for targets, blocked in ((((400, 350), (500, 400), (850, 450)), "左侧需先移动内翻转"), (((400, 120), (950, 150), (1000, 250)), "右侧需先移动内翻转")):
            with self.subTest(targets=targets):
                frame = self.submit(proc, targets)
                self.assertEqual(AUTO_MODE_BIT | BASE_ENABLE_MASK, frame.Operate)
                self.check_frame(proc, frame)
                self.assertEqual("rejected", proc.base_planner.state.stage)
                self.assertFalse(proc.base_planner.state.locked)
                self.assertIn(blocked, proc.base_planner.state.message)
                self.assertIn("分次调整", proc.base_planner.state.message)
                self.assertEqual(self.original, self.path.read_bytes())
        self.check_frame(proc, self.submit(proc, ((400, 150), (500, 250), (850, 450))), {0: (400, 100), 39: (150, 100)})

    def test_each_rail_must_hold_its_own_start_or_reached_target(self):
        for index in (0, 39, 30, 69):
            with self.subTest(index=index):
                proc = self.make_process()
                axes = proc.plc_data.AxisList
                axes[5].Pos, axes[44].Pos = 20, 40
                axes[30].Pos, axes[69].Pos = 50, 60
                self.submit(proc, ((100, 50), (200, 80), (300, 100)))
                axes[30].Pos, axes[69].Pos = 300, 100
                self.check_frame(proc, proc._axis_to_moving_frame(), {5: (200, 100), 44: (80, 100)})
                axes[index].Pos += 1
                frame = proc._axis_to_moving_frame()
                self.check_frame(proc, frame)
                self.assertEqual(0, frame.Operate)
                self.assertEqual("failed", proc.base_planner.state.stage)
                self.assertIn("偏离保持位置", proc.base_planner.state.message)
                self.assertEqual(self.original, self.path.read_bytes())

    def test_snapshot_reports_only_sent_speeds_and_preserves_missing_feedback(self):
        proc = self.make_process()
        proc.plc_data.AxisList[0].Speed = 999
        self.assertEqual((), proc.base_planner.snapshot(proc).speeds)
        frame = SendMovingFrameData()
        axes = frame.AxisList
        for index, speed in zip((0, 39, 5, 44, 30, 69), (12, -13, 24, -25, 36, -37)):
            axes[index].Speed = speed
        proc.base_planner.record_sent(frame)
        self.assertEqual(((12, -13), (24, -25), (36, -37)), proc.base_planner.snapshot(proc).speeds)
        with patch.object(axes[44], "Speed", None), patch.object(axes[30], "Speed", 32768):
            proc.base_planner.record_sent(frame)
            state = proc.base_planner.snapshot(proc)
            self.assertEqual(((12, -13), (24, None), (None, -37)), state.speeds)
            self.assertEqual(((0, 0),) * 3, state.positions)

    def test_all_x_feedback_including_both_xy_machines_and_only_master_enable_are_required(self):
        proc = self.make_process()
        for cfg in proc.machine_config.values():
            for name, index in get_axis_map(cfg["type"], cfg["install_orietation"]).items():
                if name.startswith("x"):
                    with self.subTest(index=index):
                        proc.plc_data.AxisList[index].Pos = 1
                        self.check_frame(proc, self.submit(proc))
                        self.assertIn("安全位置", proc.base_planner.state.message)
                        proc.plc_data.AxisList[index].Pos = 0
        for bit in range(9):
            proc.device_enable_mask = BASE_ENABLE_MASK ^ (1 << bit)
            self.check_frame(proc, self.submit(proc))
            self.assertEqual("rejected", proc.base_planner.state.stage)
        self.assertEqual(self.original, self.path.read_bytes())

    def test_base_enable_mask_does_not_change_acquisition_packets(self):
        for code in STRATEGY_CODE_MAP:
            proc = self.make_process(code)
            messages = []
            for enabled in (True, False):
                proc.device_enable_mask = BASE_ENABLE_MASK if enabled else 511
                if code == 3:
                    proc._publish_continuous_scan_state()
                else:
                    proc._publish_chain_state(0, 0, "stopped")
                messages.append(proc.pulse_queue.get_nowait())
            self.assertEqual(messages[0], messages[1])
            self.assertEqual(proc.continuous_scan.motion_status if code == 3 else "stopped", messages[0]["status"])

    def test_no_motion_on_unavailable_feedback_invalid_mode_occupancy_or_stale_requests(self):
        for key, value in (("plc_connected", False), ("simulation_mode", True), ("lidar_status", 3), ("raw_data_timeout_active", True), ("manual_chain_control", 3),
                           ("lidar_status_queue", None), ("realtime_queue_fault", True)):
            with self.subTest(key=key, value=value):
                proc = self.make_process()
                setattr(proc, key, value)
                self.check_frame(proc, self.submit(proc))
                self.assertEqual("rejected", proc.base_planner.state.stage)
        proc = self.make_process()
        for changes in ({"plc_generation": 2}, {"requested_at": time.monotonic() - 10}, {"targets": (5, 1, 5001)}, {"targets": (1, True, 3)}, {"targets": (100, 0, 0)}):
            self.check_frame(proc, self.submit(proc, **changes))
            self.assertEqual("rejected", proc.base_planner.state.stage)
        for field, value in (("Status", 2), ("ChainSpeed", 40)):
            with patch.object(proc.plc_data, field, value):
                self.check_frame(proc, self.submit(proc))
        for field, value in (("pc_auto_mode", False), ("cleaning_mode", True)):
            with patch.object(proc, field, value):
                self.check_frame(proc, self.submit(proc))
        with patch.object(proc.plc_data, "AxisList", [*proc.plc_data.AxisList[:77], None]):
            self.check_frame(proc, self.submit(proc))
        self.assertIn("反馈不完整", proc.base_planner.state.message)
        self.assertEqual(self.original, self.path.read_bytes())

    def test_queue_data_blocks_each_strategy(self):
        for code in STRATEGY_CODE_MAP:
            proc = self.make_process(code)
            manager = proc.frame_queue_manager
            if code == 1:
                manager.push_frame("right", AxisFrameData([FrameAxisData(0, -1, 0)]))
            elif code == 2:
                manager.queues["right"][7][-1] = {"data": object()}
            else:
                manager.frame_stack["left"][2] = object()
            frame = self.submit(proc)
            self.assertEqual(1, frame.Status)
            self.check_frame(proc, frame)
            self.assertEqual("rejected", proc.base_planner.state.stage)

    def test_reverse_adjustment_returns_all_six_axes_to_zero_in_one_request(self):
        proc = self.make_process()
        for pair, stroke in zip(base_pairs(proc.machine_config), (0, 0, 4000)):
            for cfg in pair:
                cfg["safe_pos"][0] = 1000
                cfg["max_limit_pos"][0] = stroke
                proc.plc_data.AxisList[get_axis_map(cfg["type"], cfg["install_orietation"])["z"]].Pos = 1000
        TomlLoader.save(proc.machine_config, self.path)
        before = self.path.read_bytes()
        frame = self.submit(proc, (0, 0, 0))
        for left, right in ((0, 39), (5, 44), (30, 69)):
            self.check_frame(proc, frame, {left: (0, 100), right: (0, 100)})
            proc.plc_data.AxisList[left].Pos = 0
            self.check_frame(proc, proc._axis_to_moving_frame(), {right: (0, 100)})
            self.assertEqual(before, self.path.read_bytes())
            proc.plc_data.AxisList[right].Pos = 0
            frame = proc._axis_to_moving_frame()
        self.check_frame(proc, frame)
        self.assertEqual("completed", proc.base_planner.state.stage)
        for pair, stroke in zip(base_pairs(TomlLoader.load(self.path)), (0, 0, 5000)):
            for device in pair:
                self.assertEqual((0, stroke), get_axis_position_limits(device, "z"))

    def test_paired_retraction_uses_feedback_and_waits_for_both_sides_in_all_modes(self):
        targets = ((100, 0), (200, 100), (500, 200))
        for code in STRATEGY_CODE_MAP:
            with self.subTest(code=code):
                proc = self.make_process(code, adjusting=False)
                proc.runtime_spray_config["spray_pos_tolerance"] = 20
                axes = proc.plc_data.AxisList
                axes[0].Pos, axes[39].Pos = 200, 492
                axes[5].Pos, axes[44].Pos = 1000, 2000
                axes[30].Pos, axes[69].Pos = 2792, 3492
                self.set_mode(proc, True)
                frame = self.submit(proc, targets)
                for (left, right), (left_z, right_z) in zip(((0, 39), (5, 44), (30, 69)), targets):
                    self.check_frame(proc, frame, {left: (left_z, 100), right: (right_z, 100)})
                    axes[left].Pos = left_z + 4
                    for _ in range(3):
                        frame = proc._axis_to_moving_frame()
                    self.check_frame(proc, frame, {right: (right_z, 100)})
                    axes[right].Pos = right_z
                    for _ in range(2):
                        self.check_frame(proc, proc._axis_to_moving_frame())
                    self.assertEqual(self.original, self.path.read_bytes())
                    frame = proc._axis_to_moving_frame()
                self.check_frame(proc, frame)
                self.assertEqual("completed", proc.base_planner.state.stage)
                for pair, (left_z, right_z) in zip(base_pairs(TomlLoader.load(self.path)), targets):
                    self.assertEqual((left_z + 4, right_z), tuple(device["safe_pos"][0] for device in pair))

    def test_retraction_never_crosses_actual_front_position_even_within_tolerance(self):
        proc = self.make_process(adjusting=False)
        proc.runtime_spray_config["spray_pos_tolerance"] = 20
        axes = proc.plc_data.AxisList
        for index in (0, 39, 5, 44, 30, 69):
            axes[index].Pos = 1000
        self.set_mode(proc, True)
        self.check_frame(proc, self.submit(proc, (0, 0, 0)), {0: (0, 100), 39: (0, 100)})
        axes[0].Pos, axes[39].Pos = 0, 4
        for _ in range(2):
            self.check_frame(proc, proc._axis_to_moving_frame(), {39: (0, 100)})
        self.check_frame(proc, proc._axis_to_moving_frame())
        self.assertEqual("failed", proc.base_planner.state.stage)
        self.assertIn("右侧侧面云雀", proc.base_planner.state.message)
        self.assertIn("4 mm", proc.base_planner.state.message)
        self.assertEqual(self.original, self.path.read_bytes())

    def test_old_full_strokes_are_limited_at_start_and_repaired_on_confirm_without_motion(self):
        proc = self.make_process()
        save_base_positions(self.path, proc.machine_config, (0, 0, 0))
        expected = TomlLoader.load(self.path)
        proc.machine_config = TomlLoader.load(self.path)
        for sn in ("0", "1", "4", "5"):
            proc.machine_config[sn]["max_limit_pos"][0] = 5000
        TomlLoader.save(proc.machine_config, self.path)
        constrain_spray_strokes(proc.machine_config)
        self.assertEqual((0, 0), get_axis_position_limits(proc.machine_config["1"], "z"))
        self.assertEqual(5000, TomlLoader.load(self.path)["1"]["max_limit_pos"][0])
        proc.frame_queue_manager.push_frame("left", AxisFrameData([FrameAxisData(1, 0, 0)]))
        self.check_frame(proc, self.submit(proc, (0, 0, 0)))
        self.assertEqual("rejected", proc.base_planner.state.stage)
        self.assertEqual(5000, TomlLoader.load(self.path)["1"]["max_limit_pos"][0])
        proc.frame_queue_manager.clear_frames("left")
        frame = self.submit(proc, (0, 0, 0))
        self.assertEqual(0, frame.Operate)
        self.check_frame(proc, frame)
        self.assertEqual("completed", proc.base_planner.state.stage)
        self.assertEqual(expected, TomlLoader.load(self.path))

    def test_exact_gap_example_waits_for_both_top_axes_and_keeps_inner_at_zero(self):
        proc = self.make_process()
        axes = proc.plc_data.AxisList
        self.check_frame(proc, self.submit(proc, (0, 1000, 3000)), {30: (3000, 100), 69: (3000, 100)})
        axes[30].Pos = 3000
        axes[69].Pos = 900
        self.check_frame(proc, proc._axis_to_moving_frame(), {69: (3000, 100)})
        axes[69].Pos = 3000
        self.check_frame(proc, proc._axis_to_moving_frame(), {5: (1000, 100), 44: (1000, 100)})
        axes[5].Pos = axes[44].Pos = 1000
        self.check_frame(proc, proc._axis_to_moving_frame())
        self.check_frame(proc, proc._axis_to_moving_frame())
        self.assertEqual("completed", proc.base_planner.state.stage)
        for pair, stroke in zip(base_pairs(TomlLoader.load(self.path)), (1000, 2000, 2000)):
            self.assertEqual((stroke, stroke), tuple(device["max_limit_pos"][0] for device in pair))

    def test_existing_1500_frame_queues_must_be_complete_and_empty_in_both_directions(self):
        proc = self.make_process()
        manager = proc.frame_queue_manager
        for direction in ("left", "right"):
            self.assertEqual(1500, len(manager.frame_stack[direction]))
            for offset in (0, 749, 1499):
                self.assertTrue(manager.replace_frame_range(direction, offset, AxisFrameData([FrameAxisData(0, 0, 1)])))
                self.assertIn("1500", proc.base_planner.snapshot(proc).ready_error)
                self.check_frame(proc, self.submit(proc))
                self.assertEqual("rejected", proc.base_planner.state.stage)
                self.assertTrue(manager.replace_frame_range(direction, offset, manager.create_empty_frame_for_direction(direction)))
                self.assertEqual("", proc.base_planner.snapshot(proc).ready_error)
        self.check_frame(proc, self.submit(proc), {30: (300, 100), 69: (300, 100)})
        self.assertTrue(proc.pulse_queue.empty())

    def test_missing_or_short_frame_queue_blocks_motion(self):
        proc = self.make_process()
        manager = proc.frame_queue_manager
        manager.frame_stack["right"].pop()
        self.check_frame(proc, self.submit(proc))
        self.assertEqual("rejected", proc.base_planner.state.stage)
        del manager.frame_stack["right"]
        self.check_frame(proc, self.submit(proc))
        self.assertEqual("rejected", proc.base_planner.state.stage)

    def test_disk_limit_changed_before_confirm_blocks_movement(self):
        proc = self.make_process()
        disk = TomlLoader.load(self.path)
        disk["2"]["max_limit_pos"][0] = 50
        TomlLoader.save(disk, self.path)
        self.check_frame(proc, self.submit(proc))
        self.assertEqual("rejected", proc.base_planner.state.stage)
        self.assertEqual(disk, TomlLoader.load(self.path))

    def test_loss_of_interlock_or_position_never_resumes_or_persists(self):
        for fault in ("enable", "x", "lidar", "workpiece", "stop", "disconnect", "timeout", "drift"):
            with self.subTest(fault=fault):
                proc = self.make_process()
                self.submit(proc)
                axes = proc.plc_data.AxisList
                axes[30].Pos = axes[69].Pos = 300
                proc._axis_to_moving_frame()
                if fault == "enable":
                    proc.device_enable_mask = 0
                elif fault == "x":
                    axes[77].Speed = 2
                elif fault == "lidar":
                    proc.lidar_status = 1
                elif fault == "workpiece":
                    proc.frame_queue_manager.push_frame("right", AxisFrameData([FrameAxisData(0, -1, 0)]))
                elif fault == "stop":
                    proc.manual_chain_shutdown.set()
                elif fault == "disconnect":
                    proc._mark_plc_disconnected()
                elif fault == "timeout":
                    proc.base_planner._deadline = 0
                else:
                    axes[69].Pos = 299
                self.check_frame(proc, proc._axis_to_moving_frame())
                self.assertEqual("failed", proc.base_planner.state.stage)
                proc.device_enable_mask = BASE_ENABLE_MASK
                self.check_frame(proc, self.submit(proc))
                self.assertEqual(self.original, self.path.read_bytes())

    def test_write_failure_is_latched_and_not_reported_as_success(self):
        proc = self.make_process()
        self.submit(proc, (0, 0, 1000))
        proc.plc_data.AxisList[30].Pos = proc.plc_data.AxisList[69].Pos = 1000
        proc._axis_to_moving_frame()
        proc._axis_to_moving_frame()
        with patch("model.motionplan.MotionBasePlanning.save_base_positions", side_effect=PermissionError("read only")):
            self.check_frame(proc, proc._axis_to_moving_frame())
        self.assertEqual("failed", proc.base_planner.state.stage)
        self.assertIn("保存失败", proc.base_planner.state.message)
        self.assertEqual(self.original, self.path.read_bytes())

    def test_all_modes_load_timeout_and_z_tolerance_from_spray_config(self):
        shutil.copytree("model/tomls", self.root, dirs_exist_ok=True)
        self.assertNotIn("base_move_timeout_s", TomlLoader.load(self.root / "ReadDataConfig.toml"))
        path = self.root / "SprayConfig.toml"
        spray = TomlLoader.load(path)
        spray["base_move_timeout_s"] = 731
        spray["spray_pos_tolerance"] = 7
        TomlLoader.save(spray, path)
        for code in STRATEGY_CODE_MAP:
            with self.subTest(code=code), patch("control.PlcCommunicationProcess.PlcManager"):
                proc = self.make_process(code, adjusting=False)
                proc._initialize_runtime_state()
                if code == 3:
                    proc.continuous_scan.update(proc.plc_data)
                self.set_mode(proc, True)
                self.assertEqual("ready", proc.base_planner.state.stage, proc.base_planner.state.message)
                self.assertEqual(731, proc.base_planner._move_timeout_s)
                self.assertEqual(7, proc.base_planner.state.position_tolerance)

    def test_invalid_z_tolerance_blocks_entry_before_any_motion(self):
        proc = self.make_process(adjusting=False)
        for value in (True, -1, "20", None, float("inf"), float("nan")):
            with self.subTest(value=value):
                proc.runtime_spray_config["spray_pos_tolerance"] = value
                self.assertIsNone(self.set_mode(proc, True))
                self.assertEqual(1, proc.device_enable_mask)
                self.assertFalse(proc.base_planner.state.exclusive)
                self.assertIn("spray_pos_tolerance", proc.base_planner.state.message)

    def test_timeout_uses_config_or_default_without_writing_after_expiry(self):
        for setting in (None, 1, MAX_BASE_TIMEOUT_S):
            with self.subTest(setting=setting):
                proc = self.make_process(adjusting=False)
                if setting is not None:
                    proc.runtime_spray_config["base_move_timeout_s"] = setting
                timeout = DEFAULT_BASE_TIMEOUT_S if setting is None else setting
                with patch("model.motionplan.MotionBasePlanning.time.monotonic", return_value=500.0) as clock:
                    self.set_mode(proc, True)
                    self.submit(proc)
                    proc.plc_data.AxisList[30].Pos = 300
                    clock.return_value = 500 + timeout - 0.1
                    self.check_frame(proc, proc._axis_to_moving_frame(), {69: (300, 100)})
                    clock.return_value = 500 + timeout + 0.1
                    frame = proc._axis_to_moving_frame()
                self.check_frame(proc, frame)
                self.assertEqual(0, frame.Operate)
                self.assertEqual("failed", proc.base_planner.state.stage)
                self.assertIn("顶底云雀到位超时", proc.base_planner.state.message)
                self.assertIn("左侧 300/300 mm，右侧 0/300 mm", proc.base_planner.state.message)
                self.assertIn(f"{timeout} 秒", proc.base_planner.state.message)
                self.assertEqual(self.original, self.path.read_bytes())

    def test_spray_timeout_ignores_legacy_overrides_and_restarts_for_each_group(self):
        proc = self.make_process(adjusting=False)
        axes = proc.plc_data.AxisList
        proc.read_data_config["base_move_timeout_s"] = 2
        proc.runtime_spray_config["base_move_timeout_s"] = 300
        proc.control_queue.put({"spray": {"base_move_timeout_s": 15}})
        proc._update_enable_value()
        self.assertEqual(300, proc.runtime_spray_config["base_move_timeout_s"])
        with patch("model.motionplan.MotionBasePlanning.time.monotonic", return_value=500.0) as clock:
            self.set_mode(proc, True)
            self.submit(proc, ((100, 50), (200, 100), (300, 200)), base_move_timeout_s=1)
            clock.return_value = 799.0
            axes[30].Pos, axes[69].Pos = 300, 200
            self.check_frame(proc, proc._axis_to_moving_frame(), {5: (200, 100), 44: (100, 100)})
            clock.return_value = 1098.0
            axes[5].Pos, axes[44].Pos = 200, 100
            self.check_frame(proc, proc._axis_to_moving_frame(), {0: (100, 100), 39: (50, 100)})
            clock.return_value = 1397.0
            axes[0].Pos = 100
            self.check_frame(proc, proc._axis_to_moving_frame(), {39: (50, 100)})
            clock.return_value = 1399.0
            self.check_frame(proc, proc._axis_to_moving_frame())
        self.assertEqual("failed", proc.base_planner.state.stage)
        self.assertIn("内翻转到位超时", proc.base_planner.state.message)
        self.assertIn("300 秒", proc.base_planner.state.message)
        self.assertEqual(self.original, self.path.read_bytes())

    def test_invalid_spray_timeouts_block_entry_before_x_or_z_move(self):
        proc = self.make_process(adjusting=False)
        proc.plc_data.AxisList[77].Pos = 60
        for timeout in (0, -1, True, 1.5, "500", None, MAX_BASE_TIMEOUT_S + 1):
            with self.subTest(timeout=timeout):
                proc.runtime_spray_config["base_move_timeout_s"] = timeout
                self.assertIsNone(self.set_mode(proc, True))
                self.assertEqual(1, proc.device_enable_mask)
                self.assertFalse(proc.base_planner.state.exclusive)
                self.assertIn("超时", proc.base_planner.state.message)
        self.assertEqual(self.original, self.path.read_bytes())

    def test_controller_queue_feedback_and_shutdown(self):
        proc = self.make_process(adjusting=False)
        proc.runtime_spray_config["base_move_timeout_s"] = 600
        runtime = PipelineRuntime()
        runtime.ui_status_queue = queue.Queue()
        proc.ui_status = UiStatusPublisher(runtime.ui_status_queue, "plc")
        runtime.control_queue = proc.control_queue
        runtime.plc_handler = proc
        self.enterContext(patch.object(proc, "is_alive", return_value=True))
        center = ControlCenter(runtime, runtime.strategy_name, send_control=runtime.send_control)
        with self.assertRaises(RuntimeError):
            center.move_bases((100, 200, 300))
        with patch.object(runtime, "start_pipeline"):
            center.start()
        runtime.running = True
        proc._publish_ui_status(True, force=True)
        center.poll_once()
        self.assertEqual(((0, 0),) * 3, center.build_ui_state().base.positions)
        targets = ((100, 80), (200, 140), (300, 180))
        with self.assertRaisesRegex(RuntimeError, "设备底座调整"):
            center.move_bases(targets)
        with self.assertRaisesRegex(RuntimeError, "总使能"):
            center.set_base_adjustment(True)
        center.set_device_enable_mask(1)
        for enabled in (True, False, True):
            mode_id = center.set_base_adjustment(enabled)
            self.assertTrue(center.base_mode_pending)
            with self.assertRaises(RuntimeError):
                center.move_bases(targets)
            with self.assertRaises(RuntimeError):
                center.set_manual_chain_control("forward")
            proc._update_enable_value()
            self.check_frame(proc, proc._axis_to_moving_frame())
            proc._publish_ui_status(True, force=True)
            center.poll_once()
            state = center.build_ui_state()
            self.assertEqual(mode_id, state.base.mode_request_id)
            self.assertFalse(center.base_mode_pending)
            self.assertEqual(enabled, state.base.adjusting)
            self.assertEqual(1, state.device_enable_mask)
            self.assertEqual(5 if enabled else 0, state.manual_chain_control)
            if enabled:
                with self.assertRaises(RuntimeError):
                    center.set_device_enable_mask(511)
                with self.assertRaises(RuntimeError):
                    center.set_manual_chain_control("forward")
                with self.assertRaises(RuntimeError):
                    center.set_manual_chain_control("close")
        self.assertTrue(proc.control_queue.empty())
        request_id = center.move_bases(targets)
        self.assertEqual(1, request_id)
        proc._update_enable_value()
        frame = proc._axis_to_moving_frame()
        self.check_frame(proc, frame, {30: (300, 100), 69: (180, 100)})
        self.assertEqual((AUTO_MODE_BIT | 1, 5, 0), (frame.Operate, frame.ChainControl, frame.ChainSpeed))
        proc.base_planner.record_sent(frame)
        self.assertEqual(600, proc.base_planner._move_timeout_s)
        proc.plc_data.AxisList[30].Speed, proc.plc_data.AxisList[69].Speed = 33, 64
        proc._publish_ui_status(True, force=True)
        center.poll_once()
        self.assertEqual(request_id, center.build_ui_state().base.request_id)
        self.assertEqual("moving", center.build_ui_state().base.stage)
        self.assertEqual(targets, center.build_ui_state().base.targets)
        self.assertEqual(((0, 0), (0, 0), (100, 100)), center.build_ui_state().base.speeds)
        with self.assertRaises(RuntimeError):
            center.move_bases((200, 300, 400))
        center.set_base_adjustment(False)
        proc._update_enable_value()
        self.check_frame(proc, proc._axis_to_moving_frame())
        proc._publish_ui_status(True, force=True)
        center.poll_once()
        self.assertEqual("failed", center.build_ui_state().base.stage)
        self.assertEqual(0, center.build_ui_state().device_enable_mask)
        with self.assertRaises(RuntimeError):
            center.set_manual_chain_control("forward")
        with self.assertRaises(RuntimeError):
            center.set_device_enable_mask(511)
        with self.assertRaises(RuntimeError):
            center.set_base_adjustment(True)
        with patch("control.PipelineRuntime.stop_pipeline", return_value=[]), patch.object(proc.manual_chain_shutdown, "set") as shutdown, \
                patch.object(proc.manual_chain_stop_sent, "wait", return_value=True) as wait:
            center.stop()
        shutdown.assert_called_once()
        wait.assert_called_once_with(timeout=3)
        self.assertFalse(center.build_ui_state().base.locked)

    def test_off_mode_displays_speeds_only_after_successful_plc_send(self):
        proc = self.make_process(adjusting=False)
        proc.plc = Mock()
        frame = SendMovingFrameData()
        frame.AxisList[5].Speed = 72
        proc.plc_data.AxisList[5].Speed = 45
        with patch("control.PlcCommunicationProcess.time.sleep", side_effect=[None, SystemExit, None]), patch("control.PlcCommunicationProcess.check_and_rotate_log"), \
                patch.object(proc, "_update_plc_data", return_value=True), patch.object(proc, "_process_pending_scan_data"), \
                patch.object(proc, "_axis_to_moving_frame", return_value=frame):
            with self.assertRaises(SystemExit):
                proc._run_main_loop()
            proc.plc.send_frame.assert_called_once_with(frame)
            self.assertEqual(((0, 0), (72, 0), (0, 0)), proc.base_planner.snapshot(proc).speeds)
            frame.AxisList[5].Speed = 120
            proc.plc.send_frame.side_effect = OSError("发送失败")
            with self.assertRaises(OSError):
                proc._run_main_loop()
            self.assertEqual(((0, 0), (72, 0), (0, 0)), proc.base_planner.snapshot(proc).speeds)
        proc._publish_ui_status(connected=False)
        self.assertEqual((), proc.base_planner.snapshot(proc).speeds)

    def test_stop_then_start_reloads_new_z_limits_in_the_same_runtime(self):
        shutil.copytree("model/tomls", self.root, dirs_exist_ok=True)
        path = self.root / "MachineConfig1.toml"
        save_base_positions(path, TomlLoader.load(path), (0, 0, 0))
        runtime = PipelineRuntime(config_dir=str(self.root))
        with patch("multiprocessing.Process.start"), patch("control.PipelineRuntime.manage_log_files"), patch("control.PipelineRuntime.stop_pipeline", return_value=[]), \
                patch("control.PipelineRuntime.PointCloudSaveService.from_config_file") as saver, patch("control.PlcCommunicationProcess.PlcManager"):
            saver.return_value.worker.is_alive.return_value = False
            runtime.start_pipeline()
            initial = runtime.plc_handler
            lidar = runtime.lidar_acquisition
            if initial is None or lidar is None:
                self.fail("启动后应同时创建 PLC 和激光采集进程")
            self.assertIsNotNone(initial.lidar_status_queue)
            self.assertIs(initial.lidar_status_queue, lidar.lidar_status_queue)
            initial._initialize_runtime_state()
            save_base_positions(initial.machine_config_path, initial.machine_config, (1000, 1000, 1000))
            self.assertEqual(0, initial.machine_config["0"]["safe_pos"][0])
            self.assertEqual([], runtime.stop_pipeline())
            runtime.start_pipeline()
            restarted = runtime.plc_handler
            if restarted is None:
                self.fail("重新启动后应创建 PLC 进程")
            self.assertIsNot(restarted.control_queue, initial.control_queue)
            restarted._initialize_runtime_state()
            self.assertEqual("idle", restarted.base_planner.state.stage)
            for pair, upper in zip(base_pairs(restarted.machine_config), (1000, 1000, 5000)):
                for device in pair:
                    self.assertEqual((1000, upper), get_axis_position_limits(device, "z"))
                    self.assertEqual(upper - 1000, device["max_limit_pos"][0])
            self.assertEqual([], runtime.stop_pipeline())
