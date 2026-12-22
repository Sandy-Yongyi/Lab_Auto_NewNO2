import queue
import shutil
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from acquisition_sdk import AxisFrameData, FrameAxisData, FrameQueueManager
from control.ControlCenter import ControlCenter
from control.PipelineRuntime import PipelineRuntime
from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.MovingFrameData import ReceiveMovingFrameData, SendMovingFrameData
from model.motionplan.BasePositionConfig import base_pairs, constrain_spray_strokes
from model.motionplan.MotionBasePlanning import BASE_ENABLE_MASK
from model.motionplan.continuous_bidirectional.ContinuousLidarScan import ContinuousLidarScan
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

    def make_process(self, code=1):
        self.path = self.root / f"MachineConfig{code}.toml"
        shutil.copyfile(Path("model/tomls") / self.path.name, self.path)
        self.original = self.path.read_bytes()
        proc = PlcCommunicationProcess(queue.Queue(), queue.Queue(), queue.Queue(), strategy_name=STRATEGY_CODE_MAP[code], config_dir=str(self.root))
        proc.machine_config = TomlLoader.load(proc.machine_config_path)
        proc._initialize_device_runtime_state(False)
        proc.plc_connected = True
        proc.plc_data = ReceiveMovingFrameData(Status=3, HeartBeat=591)
        proc.device_enable_mask = BASE_ENABLE_MASK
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
        return proc

    def submit(self, proc, targets=(100, 200, 300), **changes):
        request = dict(base_targets=targets, base_request_id=proc.base_planner.state.request_id + 1, plc_generation=0, requested_at=time.monotonic())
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

    def test_absent_aborted_and_malformed_requests_do_not_start_or_repeat_motion(self):
        proc = self.make_process()
        planner = proc.base_planner
        self.assertIsNone(planner.build_moving_frame(proc))
        planner.request({"base_targets": (100, 200, 300), "base_request_id": 1, "plc_generation": 0, "requested_at": time.monotonic()})
        planner.abort("取消待处理请求")
        self.assertIsNone(planner.build_moving_frame(proc))
        for changes in ({"base_request_id": None}, {"requested_at": None}, {"requested_at": "invalid"}, {"targets": None}):
            with self.subTest(changes=changes):
                frame = self.submit(proc, **changes)
                self.assertEqual(0, frame.Operate)
                self.check_frame(proc, frame)
                self.assertEqual("rejected", planner.state.stage)
                self.assertIsNone(planner.build_moving_frame(proc))
        self.assertEqual(self.original, self.path.read_bytes())

    def test_three_strategies_wait_for_each_pair_before_committing_and_lock_until_restart(self):
        for code in STRATEGY_CODE_MAP:
            with self.subTest(code=code):
                proc = self.make_process(code)
                axes = proc.plc_data.AxisList
                axes[1].Pos = 234
                axes[4].Pos = -36
                self.assertEqual("", proc.base_planner.snapshot(proc).ready_error)
                frame = self.submit(proc, (1700, 1000, 1200))
                self.assertEqual(0xEF, frame.Operate)
                self.assertEqual((1000, 1000, 1200), proc.base_planner.state.targets)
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

    def test_all_x_feedback_including_both_xy_machines_and_all_six_enables_are_required(self):
        proc = self.make_process()
        for cfg in proc.machine_config.values():
            for name, index in get_axis_map(cfg["type"], cfg["install_orietation"]).items():
                if name.startswith("x"):
                    with self.subTest(index=index):
                        proc.plc_data.AxisList[index].Pos = 1
                        self.check_frame(proc, self.submit(proc))
                        self.assertIn("安全位置", proc.base_planner.state.message)
                        proc.plc_data.AxisList[index].Pos = 0
        for bit in (0, 1, 2, 3, 5, 6, 7):
            proc.device_enable_mask = BASE_ENABLE_MASK ^ (1 << bit)
            self.check_frame(proc, self.submit(proc))
            self.assertEqual("rejected", proc.base_planner.state.stage)
        self.assertEqual(self.original, self.path.read_bytes())

    def test_base_enable_mask_does_not_change_acquisition_packets(self):
        for code in STRATEGY_CODE_MAP:
            proc = self.make_process(code)
            messages = []
            for enabled in (True, False):
                proc.device_enable_mask = BASE_ENABLE_MASK if enabled else 1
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
        for field, value in (("Status", 2), ("Status", 1), ("Operate", -32768), ("ChainSpeed", 40)):
            with patch.object(proc.plc_data, field, value):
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

    def test_reverse_adjustment_requires_safe_intermediate_positions(self):
        proc = self.make_process()
        for pair, stroke in zip(base_pairs(proc.machine_config), (0, 0, 4000)):
            for cfg in pair:
                cfg["safe_pos"][0] = 1000
                cfg["max_limit_pos"][0] = stroke
                proc.plc_data.AxisList[get_axis_map(cfg["type"], cfg["install_orietation"])["z"]].Pos = 1000
        TomlLoader.save(proc.machine_config, self.path)
        self.check_frame(proc, self.submit(proc, (0, 0, 0)))
        self.assertIn("越过", proc.base_planner.state.message)
        self.check_frame(proc, self.submit(proc, (0, 1000, 1000)))
        self.check_frame(proc, proc._axis_to_moving_frame(), {0: (0, 100), 39: (0, 100)})

    def test_old_full_strokes_are_limited_at_start_and_repaired_on_confirm_without_motion(self):
        proc = self.make_process()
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
        self.assertEqual(TomlLoader.load("model/tomls/MachineConfig1.toml"), TomlLoader.load(self.path))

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
                    proc.device_enable_mask = 1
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

    def test_controller_queue_feedback_and_shutdown(self):
        proc = self.make_process()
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
        request_id = center.move_bases((100, 200, 300))
        proc._update_enable_value()
        proc._axis_to_moving_frame()
        proc._publish_ui_status(True, force=True)
        center.poll_once()
        self.assertEqual(request_id, center.build_ui_state().base.request_id)
        self.assertEqual("moving", center.build_ui_state().base.stage)
        with self.assertRaises(RuntimeError):
            center.move_bases((200, 300, 400))
        with patch("control.PipelineRuntime.stop_pipeline", return_value=[]), patch.object(proc.manual_chain_shutdown, "set") as shutdown, \
                patch.object(proc.manual_chain_stop_sent, "wait", return_value=True) as wait:
            center.stop()
        shutdown.assert_called_once()
        wait.assert_called_once_with(timeout=3)
        self.assertFalse(center.build_ui_state().base.locked)

    def test_stop_then_start_reloads_new_z_limits_in_the_same_runtime(self):
        from model.motionplan.BasePositionConfig import save_base_positions

        shutil.copytree("model/tomls", self.root, dirs_exist_ok=True)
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
