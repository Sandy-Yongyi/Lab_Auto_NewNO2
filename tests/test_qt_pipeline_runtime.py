import unittest
from unittest.mock import patch


class PipelineRuntimeTests(unittest.TestCase):
    def test_strategies_share_parameters_and_keep_their_machine_files(self):
        import shutil
        import tempfile
        from pathlib import Path

        from control.PipelineRuntime import PipelineRuntime
        from model.motionplan.complete_workpiece.MotionCompleteWorkpiecePlanning import MotionCompleteWorkpiecePlanning
        from model.motionplan.frame_by_frame.MotionFrameByFramePlanning import MotionFrameByFramePlanning
        from model.utils.MachineConfigUtil import get_machine_config_path
        from model.utils.StrategyUtil import STRATEGY_CODE_MAP
        from model.utils.TomlLoader import TomlLoader

        source = Path(__file__).resolve().parents[1] / "model" / "tomls"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "tomls"
            shutil.copytree(source, root)
            read_config_path = str(root / "ReadDataConfig.toml")
            TomlLoader.save({"lidar_scan_speed": 10}, read_config_path)
            TomlLoader.save({"spray_pos_tolerance": 11}, str(root / "SprayConfig.toml"))
            for code, strategy in STRATEGY_CODE_MAP.items():
                TomlLoader.save({"strategy_name": code}, str(root / "ModeConfig.toml"))
                runtime = PipelineRuntime(config_dir=str(root))
                self.assertEqual(strategy, runtime.strategy_name)
                self.assertEqual(9 + code, runtime.chain_speed)
                self.assertEqual(root / f"MachineConfig{code}.toml", Path(get_machine_config_path(str(root), strategy)))
                runtime.configuration_service.save_chain_speed(10 + code)

            self.assertEqual(13, TomlLoader.load(read_config_path)["lidar_scan_speed"])
            self.assertEqual(11, MotionFrameByFramePlanning(config_dir=root).motion_to_target.tolerance)
            self.assertEqual(11, MotionCompleteWorkpiecePlanning(config_dir=root).motion_to_target.tolerance)

    def test_invalid_machine_configuration_is_rejected_before_any_worker_starts(self):
        import shutil
        import tempfile
        from pathlib import Path
        from control.PipelineRuntime import PipelineRuntime

        with tempfile.TemporaryDirectory() as directory:
            config_dir = Path(directory) / "tomls"
            shutil.copytree(Path(__file__).resolve().parents[1] / "model" / "tomls", config_dir)
            (config_dir / "ModeConfig.toml").write_text('strategy_name = 2\nspray_mode = 0\n', encoding="utf-8")
            (config_dir / "MachineConfig2.toml").write_text('[1]\nx_pos_speed = 300\nx_pos_speed = 500\n', encoding="utf-8")
            runtime = PipelineRuntime(str(config_dir))
            with patch("control.DataProcessingProcess.DataProcessingProcess"), \
                    patch("control.PipelineRuntime.manage_log_files"), \
                    patch("control.PipelineRuntime.PointCloudSaveService.from_config_file") as create_saver, \
                    patch("control.PipelineRuntime.LidarAcquisitionProcess") as create_lidar, \
                    patch("control.PipelineRuntime.PlcCommunicationProcess.create") as create_plc:
                with self.assertRaisesRegex(ValueError, "MachineConfig2.toml"):
                    runtime.start_pipeline()
            create_saver.assert_not_called()
            create_lidar.assert_not_called()
            create_plc.assert_not_called()
        self.assertFalse(runtime.running)
        self.assertEqual([], runtime.processes)

    def test_shutdown_retains_live_workers_and_shared_service(self):
        from control.PipelineRuntime import PipelineRuntime

        class StuckProcess:
            def is_alive(self):
                return True

        runtime = PipelineRuntime()
        process = StuckProcess()
        runtime.processes = [process]
        runtime.running = True
        with patch("control.PipelineRuntime.stop_pipeline", return_value=[]):
            errors = runtime.stop_pipeline()
        self.assertTrue(errors)
        self.assertEqual([process], runtime.processes)
        with self.assertRaisesRegex(RuntimeError, "禁止重新启动"):
            runtime.start_pipeline()

    def test_runtime_loads_existing_production_configuration_without_starting_workers(self):
        from control.PipelineRuntime import PipelineRuntime

        runtime = PipelineRuntime()

        self.assertIn(runtime.strategy_name, {"continuous_bidirectional", "frame_by_frame", "complete_workpiece"})
        self.assertGreater(runtime.chain_speed, 0)
        self.assertEqual([], runtime.processes)
        self.assertIsNotNone(runtime.control_queue)
        devices = runtime.poll()["devices"]
        self.assertEqual(("PLC", "激光", "伺服"), tuple(device.name for device in devices))
        self.assertFalse(any(device.online for device in devices))

    def test_qt_application_builder_connects_runtime_to_control_center(self):
        from control.PipelineRuntime import PipelineRuntime
        from model.runtime.qt_main import build_controller

        controller = build_controller()

        assert isinstance(controller._runtime, PipelineRuntime)
        self.assertEqual(controller.build_ui_state().chain_speed, controller._runtime.chain_speed)

    def test_control_center_exposes_existing_password_policy(self):
        from model.runtime.qt_main import build_controller

        controller = build_controller()

        self.assertIsInstance(controller.is_password_required(), bool)
        self.assertFalse(controller.verify_password("definitely-not-the-password"))
