import queue
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch


class UiTelemetryTests(unittest.TestCase):
    def test_manual_chain_commands_reach_plc_frame_and_require_stop_before_release(self):
        from control.PlcCommunicationProcess import PlcCommunicationProcess
        from model.MovingFrameData import SendMovingFrameData

        process = PlcCommunicationProcess(queue.Queue(), queue.Queue(), queue.Queue())
        process.simulation_mode = False
        process.plc_data = SimpleNamespace(ChainPulse=10, ChainSpeed=0, Status=3)
        for _ in range(5):
            process._record_manual_chain_feedback()
        process.frame_by_frame_motion_planner = Mock()
        process.frame_by_frame_motion_planner.build_moving_frame.side_effect = lambda _: SendMovingFrameData()

        def command(action, speed=0, generation=0):
            process.control_queue.put({"manual_chain_action": action, "manual_chain_speed": speed, "plc_generation": generation})
            process._update_enable_value()
            frame = process._axis_to_moving_frame()
            return frame.ChainControl, frame.ChainSpeed

        self.assertEqual((0, 0), command("forward", 25))
        self.assertEqual((5, 25), command("open"))
        self.assertEqual((1, 25), command("select_reverse"))
        self.assertEqual((5, 25), command("select_forward"))
        self.assertEqual((5, 25), command("set_speed", 101))
        self.assertEqual((7, 25), command("forward"))
        self.assertEqual((7, 25), command("set_speed", 7))
        self.assertEqual((7, 50), command("set_speed", 50))
        self.assertEqual((7, 50), command("close"))
        self.assertEqual((7, 50), command("reverse"))
        self.assertEqual((5, 50), command("stop"))
        self.assertEqual((5, 50), command("close"))
        for _ in range(5):
            process._record_manual_chain_feedback()
        self.assertEqual((0, 0), command("close"))
        self.assertEqual((0, 0), command("open", generation=1))
        self.assertEqual((5, 50), command("open"))
        self.assertEqual((5, 100), command("set_speed", 100))
        self.assertEqual((3, 100), command("reverse"))
        process.plc_data.Status = 2
        process._protect_manual_chain()
        self.assertEqual((1, 0), command("reverse", 100))
        process.plc_data.Status = 3
        process.plc_data.ChainSpeed = 10
        for _ in range(5):
            process._record_manual_chain_feedback()
        process._protect_manual_chain()
        self.assertEqual((1, 0), command("forward", 25))
        process.plc_data.ChainSpeed = 0
        process._record_manual_chain_feedback()
        process._protect_manual_chain()
        self.assertEqual((0, 0), command("forward", 25))
        process.plc_data.Status = 2
        self.assertEqual((0, 0), command("open"))
        process._publish_ui_status(connected=False)
        self.assertEqual((0, 0), command("stop"))

    def test_lidars_are_grouped_by_system_config_with_fresh_individual_counts(self):
        from control.ControlCenter import ControlCenter
        from control.PipelineRuntime import PipelineRuntime

        with TemporaryDirectory() as directory:
            config_dir = Path(directory)
            (config_dir / "ModeConfig.toml").write_text('strategy_name = 1\n', encoding="utf-8")
            (config_dir / "ReadDataConfig.toml").touch()
            (config_dir / "SystemConfig.toml").write_text(
                'left_lidar_ids = ["2", "1"]\nleft_upper_lidar_ids = ["5"]\nright_lidar_ids = ["4"]\ndown_lidar_ids = ["9"]\n', encoding="utf-8")
            (config_dir / "LidarConfig.toml").write_text(
                "[1]\nsame_origin_offset_y = 2600\n[2]\nsame_origin_offset_y = 1700\n[5]\nsame_origin_offset_y = 3800\n[4]\nsame_origin_offset_y = 1900\n"
                "[9]\nsame_origin_offset_y = 100\n", encoding="utf-8")
            runtime = PipelineRuntime(config_dir=str(config_dir))
        runtime.ui_status_queue = queue.Queue()
        runtime.lidar_acquisition = SimpleNamespace(is_alive=lambda: True)
        controller = ControlCenter(runtime, runtime.strategy_name)
        self.assertEqual(["5", "1", "2", "4", "9"], [row.lidar_id for row in controller.build_ui_state().lidars])
        runtime.ui_status_queue.put({"source": "lidar", "timestamp": 100, "connected": False, "status": 1,
                                     "lidar_samples": {"5": (0, 100), "1": (17, 100), "2": (4, 92), "9": (2, 100)}})
        with patch("control.PipelineRuntime.time.monotonic", return_value=101):
            controller.poll_once()
        rows = controller.build_ui_state().lidars
        self.assertEqual(["left", "left", "left", "right", "down"], [row.side for row in rows])
        self.assertEqual([3800, 2600, 1700, 1900, 100], [row.height_mm for row in rows])
        self.assertEqual([0, 17, None, None, 2], [row.occlusion_count for row in rows])
        with patch("control.PipelineRuntime.time.monotonic", return_value=107):
            controller.poll_once()
        self.assertTrue(all(row.occlusion_count is None for row in controller.build_ui_state().lidars))

    def test_lidar_feedback_omits_failed_samples_without_erasing_plc_counts(self):
        from acquisition_sdk._internal.lidar.LidarAcquisitionProcess import LidarAcquisitionProcess
        from model.utils.UiTelemetry import UiStatusPublisher

        output = queue.Queue()
        process = LidarAcquisitionProcess(queue.Queue(), queue.Queue(), queue.Queue(), {"left": ["1"], "right": ["2"]}, "model/tomls")
        process.ui_status = UiStatusPublisher(output, "lidar")
        lidar = Mock()
        lidar.scan.side_effect = [(None, 17, False), (None, 0, False), (None, 0, True), ConnectionResetError]
        process._read_lidar_sample(lidar, "1")
        process._read_lidar_sample(lidar, "2")
        process._publish_ui_status(1, force=True)
        self.assertEqual({"1": 17, "2": 0}, {key: sample[0] for key, sample in output.get_nowait()["lidar_samples"].items()})
        process._read_lidar_sample(lidar, "1")
        process._publish_ui_status(2, force=True)
        self.assertEqual(["2"], list(output.get_nowait()["lidar_samples"]))
        with self.assertRaises(ConnectionResetError):
            process._read_lidar_sample(lidar, "2")
        process._publish_ui_status(3, force=True)
        self.assertEqual({}, output.get_nowait()["lidar_samples"])
        self.assertEqual(17, process.lidar_occlusion_counts[0])

    def test_qt_alarm_snapshot_reports_lidar_fault_return_and_recovery(self):
        from control.PipelineRuntime import PipelineRuntime
        from control.PlcCommunicationProcess import PlcCommunicationProcess
        from model.utils.UiTelemetry import UiStatusPublisher

        runtime = PipelineRuntime()
        runtime.strategy_name = "frame_by_frame"
        runtime.ui_status_queue = queue.Queue()
        process = PlcCommunicationProcess(queue.Queue(), queue.Queue(), queue.Queue())
        runtime.plc_handler = process
        process.is_alive = lambda: True
        process.frame_queue_manager = Mock(active_directions=())
        process.ui_status = UiStatusPublisher(runtime.ui_status_queue, "plc")
        process.plc_data = SimpleNamespace(Status=3)

        def alarms(*, safe):
            unsafe_device_axes = () if safe else ((2, ("r2",)),)
            with patch.object(PlcCommunicationProcess, "_unsafe_device_axes", return_value=unsafe_device_axes):
                process._publish_ui_status(connected=True, force=True)
            snapshot = runtime.poll()
            self.assertEqual(unsafe_device_axes, snapshot["unsafe_device_axes"])
            return snapshot["alarms"]

        self.assertEqual((), alarms(safe=True))
        process._update_lidar_status(1)
        self.assertEqual(("激光有遮挡，设备正在回安全位置。",), alarms(safe=False))
        process.lidar_fault_return_pending = False
        self.assertEqual(("激光有遮挡，设备已回到安全位置。",), alarms(safe=True))

        process._update_lidar_status(2)
        self.assertEqual(("激光异常，设备正在回安全位置。",), alarms(safe=False))
        process.lidar_fault_return_pending = True
        process._update_lidar_status(0)
        self.assertEqual(("激光已恢复正常，设备正在回安全位置。",), alarms(safe=False))
        process.lidar_fault_return_pending = False
        self.assertEqual(("激光已恢复正常，正在确认工件通过。",), alarms(safe=True))
        process.lidar_recovery_required = False
        self.assertEqual((), alarms(safe=True))

    def test_servo_only_uses_status_bit_zero_and_mode_comes_from_worker(self):
        from control.PipelineRuntime import PipelineRuntime
        runtime = PipelineRuntime()
        runtime.strategy_name = "frame_by_frame"
        runtime.ui_status_queue = queue.Queue()
        runtime.plc_handler = Mock(is_alive=Mock(return_value=True))
        for status, healthy, auto in ((0, False, True), (1, True, True), (2, False, False), (3, True, False)):
            with self.subTest(status=status):
                runtime.ui_status_queue.put({"source": "plc", "timestamp": 100, "connected": True, "plc_status": status, "pc_auto_mode": auto})
                with patch("control.PipelineRuntime.time.monotonic", return_value=101):
                    snapshot = runtime.poll()
                    servo = snapshot["devices"][2]
                self.assertEqual(healthy, servo.online)
                self.assertEqual("正常" if healthy else "异常", servo.detail)
                self.assertIs(auto, snapshot["pc_auto_mode"])
        runtime.strategy_name = "continuous_bidirectional"
        with patch("control.PipelineRuntime.time.monotonic", return_value=101):
            self.assertEqual("正常", runtime.poll()["devices"][2].detail)
        with patch("control.PipelineRuntime.time.monotonic", return_value=110):
            servo = runtime.poll()["devices"][2]
        self.assertFalse(servo.online)
        self.assertEqual("等待 PLC", servo.detail)

    def test_publisher_throttles_and_never_waits_for_a_full_queue(self):
        from model.utils.UiTelemetry import UiStatusPublisher
        output = queue.Queue(maxsize=1)
        publisher = UiStatusPublisher(output, "plc")
        with patch("model.utils.UiTelemetry.time.monotonic", return_value=10):
            publisher.publish(connected=True)
            publisher.publish(connected=False)
        self.assertEqual(1, output.qsize())
        with patch("model.utils.UiTelemetry.time.monotonic", return_value=11):
            publisher.publish(connected=False)  # Full queue is harmless.
        self.assertTrue(output.get_nowait()["connected"])

    def test_runtime_requires_fresh_feedback_even_when_workers_are_alive(self):
        from control.PipelineRuntime import PipelineRuntime
        from model.telemetry.UiState import TaskState
        runtime = PipelineRuntime()
        runtime.ui_status_queue = queue.Queue()
        runtime.plc_handler = Mock(is_alive=Mock(return_value=True))
        runtime.lidar_acquisition = SimpleNamespace(is_alive=lambda: True)
        self.assertFalse(runtime.poll()["devices"][0].online)
        task = TaskState(name="当前工件", stage="外侧前喷")
        runtime.ui_status_queue.put({"source": "plc", "timestamp": 100, "connected": True, "pulse": 18229, "motion": "moving_forward", "task": task})
        runtime.ui_status_queue.put({"source": "lidar", "timestamp": 100, "connected": True, "status": 0})
        with patch("control.PipelineRuntime.time.monotonic", return_value=101):
            snapshot = runtime.poll()
        self.assertTrue(snapshot["devices"][0].online)
        self.assertTrue(snapshot["devices"][1].online)
        self.assertFalse(snapshot["devices"][2].online)  # Servo ready has no defined feedback yet.
        self.assertEqual(18229, snapshot["chain_position"])
        self.assertEqual(task, snapshot["task"])
        with patch("control.PipelineRuntime.time.monotonic", return_value=110):
            stale = runtime.poll()
            self.assertFalse(stale["devices"][0].online)
            self.assertEqual((), stale["task"].gun_plans)
            self.assertNotEqual(task.stage, stale["task"].stage)

    def test_plc_successful_scan_publishes_actual_pulse(self):
        from control.PlcCommunicationProcess import PlcCommunicationProcess
        from model.utils.UiTelemetry import UiStatusPublisher
        output = queue.Queue()
        process = PlcCommunicationProcess(queue.Queue(), queue.Queue(), queue.Queue())
        process.ui_status = UiStatusPublisher(output, "plc")
        process.plc = SimpleNamespace(scan=lambda _: SimpleNamespace(ChainPulse=18229, Status=3, AxisList=[]))
        process.connection_type = 1
        process._update_chain_status = Mock()
        self.assertTrue(process._update_plc_data())
        message = output.get_nowait()
        self.assertTrue(message["connected"])
        self.assertEqual(18229, message["pulse"])
        self.assertEqual(3, message["plc_status"])

    def test_lidar_feedback_distinguishes_healthy_and_failed_scan(self):
        from acquisition_sdk._internal.lidar.LidarAcquisitionProcess import LidarAcquisitionProcess
        from model.utils.UiTelemetry import UiStatusPublisher
        output = queue.Queue()
        state = Mock(ui_status=UiStatusPublisher(output, "lidar"), active_directions=["left"], lidar_disconnected=False)
        LidarAcquisitionProcess._publish_ui_status(state, 0, force=True)
        self.assertTrue(output.get_nowait()["connected"])
        LidarAcquisitionProcess._publish_ui_status(state, 3, force=True)
        self.assertFalse(output.get_nowait()["connected"])
