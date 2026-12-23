import shutil
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from control.ControlCenter import ControlCenter
from control.PipelineRuntime import PipelineRuntime
from model.preprogram.PreProgramRepository import PreProgramRepository
from model.utils.StrategyUtil import is_preprogram_enabled


class PreProgramModeTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.config = self.root / "model" / "tomls"
        shutil.copytree(Path(__file__).resolve().parents[1] / "model" / "tomls", self.config)
        self.mode_file = self.config / "ModeConfig.toml"
        self.mode_file.write_text("strategy_name = 2\ncomplete_workpiece_motio = 2\n", encoding="utf-8")
        (self.config / "ProcessConfig.toml").write_text("find_boundary_type = 2\n", encoding="utf-8")
        self.database = self.root / "data" / "PreProgram.db"

    def test_only_strategy_two_reads_integer_motion_mode(self):
        for code in (1, 3):
            self.mode_file.write_text(f'strategy_name = {code}\ncomplete_workpiece_motio = "invalid"\n', encoding="utf-8")
            runtime = PipelineRuntime(str(self.config))
            self.assertFalse(runtime.preprogram_enabled)
            self.assertIsNone(runtime.preprogram_repository)
        self.mode_file.write_text("strategy_name = 2\n", encoding="utf-8")
        self.assertFalse(PipelineRuntime(str(self.config)).preprogram_enabled)
        self.assertFalse(is_preprogram_enabled("complete_workpiece", {"complete_workpiece_motio": 1}))
        self.assertFalse(self.database.exists())
        for invalid in (True, 0, 3, "2", 2.0):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "complete_workpiece_motio"):
                is_preprogram_enabled("complete_workpiece", {"complete_workpiece_motio": invalid})

    def test_save_is_visible_to_editor_but_only_a_new_application_loads_the_snapshot(self):
        initial = {"common": {"speed": 1}, "steps": [{"step_number": 1}]}
        edited = {"common": {"speed": 2}, "steps": [{"step_number": 1}]}
        PreProgramRepository(self.database).save_program(7, 3, initial)
        runtime = PipelineRuntime(str(self.config))
        controller = ControlCenter(runtime, runtime.strategy_name)
        self.assertTrue(controller.preprogram_enabled)
        repository = controller.preprogram_repository
        assert repository is not None
        repository.save_program(7, 3, edited)
        self.assertEqual(edited, repository.load_program(7, 3))
        self.assertEqual(initial, controller.preprogram_snapshot[7][3])
        self.assertEqual(initial, runtime.preprogram_snapshot[7][3])
        self.assertEqual(edited, PipelineRuntime(str(self.config)).preprogram_snapshot[7][3])

    def test_restarting_txt_preview_keeps_launch_snapshot(self):
        path = self.root / "sample.txt"
        path.write_text("0 0 0\n", encoding="utf-8")
        runtime = PipelineRuntime(str(self.config), control_type=3, data_path=str(path))
        self.assertFalse(self.database.exists())
        PreProgramRepository(self.database).save_program(0, 1, {"common": {}, "steps": []})
        with patch("multiprocessing.Process.start"), patch("control.PipelineRuntime.stop_pipeline", return_value=[]):
            for _ in range(2):
                runtime.start_pipeline()
                self.assertEqual({}, runtime.preprogram_snapshot)
                self.assertEqual([], runtime.stop_pipeline())

    def test_preprogram_requires_common_origin_auto_partition_and_restart_for_mode_changes(self):
        custom = self.root / "config"
        shutil.copytree(self.config, custom)
        runtime = PipelineRuntime(str(custom))
        self.assertTrue((custom / "data" / "PreProgram.db").exists())
        self.assertFalse(self.database.exists())
        read_data = custom / "ReadDataConfig.toml"
        self.assertEqual(2, runtime._load_start_mode()["complete_workpiece_motio"])
        for origin in ("2", '"1"', "true"):
            read_data.write_text(f"translate_data_origin = {origin}\n", encoding="utf-8")
            with self.subTest(origin=origin), self.assertRaisesRegex(ValueError, "translate_data_origin"):
                runtime.start_pipeline()
        read_data.write_text("translate_data_origin = 1\n", encoding="utf-8")
        (custom / "ProcessConfig.toml").write_text("find_boundary_type = 1\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "find_boundary_type"):
            runtime.start_pipeline()
        (custom / "ModeConfig.toml").write_text("strategy_name = 2\ncomplete_workpiece_motio = 1\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "重新启动软件"):
            runtime.start_pipeline()
        self.assertEqual([], runtime.processes)

    def test_txt_replay_shares_startup_snapshot_with_plc_and_profiles_with_partition_worker(self):
        path = self.root / "combined_example.txt"
        path.write_text("0 0 0\n", encoding="utf-8")
        repo = PreProgramRepository(self.database)
        repo.save_program(2, 1, {"common": {"x": 10}, "steps": []})
        runtime = PipelineRuntime(str(self.config), control_type=1, data_path=str(path))
        repo.save_program(2, 1, {"common": {"x": 20}, "steps": []})
        with patch("multiprocessing.Process.start"), patch("control.PipelineRuntime.manage_log_files"), patch("control.PipelineRuntime.stop_pipeline", return_value=[]):
            for _ in range(2):
                runtime.start_pipeline()
                assert runtime.plc_handler is not None and runtime.plc_handler.preprogram_snapshot is not None
                assert runtime.data_processor is not None and runtime.data_processor.cabinet_recognizer is not None
                self.assertEqual(10, runtime.plc_handler.preprogram_snapshot[2][1]["common"]["x"])
                self.assertIn(1, runtime.data_processor.cabinet_recognizer.profiles)
                self.assertEqual([], runtime.stop_pipeline())

    def test_invalid_machine_and_flat_reference_rejected_before_workers_start(self):
        from model.utils.TomlLoader import TomlLoader

        runtime = PipelineRuntime(str(self.config))
        read_data = str(self.config / "ReadDataConfig.toml")
        with patch("multiprocessing.Process.start") as start:
            TomlLoader.save({"workpiece_origin_reference_x": 0}, read_data)
            with self.assertRaisesRegex(ValueError, "workpiece_origin_reference_x"):
                runtime.start_pipeline()
            TomlLoader.save({"workpiece_origin_reference_x": 3950}, read_data)
            machine_path = self.config / "MachineConfig2.toml"
            config = machine_path.read_text(encoding="utf-8")
            machine_path.write_text(config.replace("spray_num = 8", "spray_num = 7", 1), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "SN 1 喷枪数量"):
                runtime.start_pipeline()
            start.assert_not_called()
