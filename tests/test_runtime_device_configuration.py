import os
import queue
import shutil
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from acquisition_sdk._internal.formats.complete_workpiece.BlockDataFormat import BlockData, OutsideData
from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.MovingFrameData import ReceiveMovingFrameData
from model.motionplan.complete_workpiece.MotionCompleteWorkpiecePlanning import MotionCompleteWorkpiecePlanning
from model.motionplan.frame_by_frame.MotionFrameByFramePlanning import MotionFrameByFramePlanning
from model.motionplan.motionutil.MachineAxisMap import get_axis_index
from model.telemetry.UiState import BaseState, UiState
from model.utils.MachineConfigUtil import MACHINE_CONFIG_FILE_BY_STRATEGY
from model.utils.QueueUtil import FaultOnFullQueue
from model.utils.TomlLoader import TomlLoader


class RuntimeDeviceConfigurationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PySide6.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        for name in (*MACHINE_CONFIG_FILE_BY_STRATEGY.values(), "SprayConfig.toml", "ReadDataConfig.toml", "SystemConfig.toml", "ProcessConfig.toml"):
            shutil.copyfile(Path("model/tomls") / name, self.root / name)

    def make_running_page(self, strategy):
        from view.pages import DeviceConfigurationPage

        control_queue = FaultOnFullQueue(32, "control", None)
        self.addCleanup(control_queue.close)
        controller = SimpleNamespace(strategy_name=strategy, running=True, config_dir=str(self.root), control_queue=control_queue)
        proc = PlcCommunicationProcess(queue.Queue(), None, control_queue, strategy_name=strategy, config_dir=str(self.root))
        proc.machine_config = TomlLoader.load(proc.machine_config_path)
        proc._initialize_device_runtime_state(return_to_safe=False)
        proc.plc_data = ReceiveMovingFrameData(Status=3)
        proc.pc_auto_mode = True
        proc.device_enable_mask = 0x1FF
        page = DeviceConfigurationPage(controller)
        self.addCleanup(page.close)
        state = UiState(strategy_name=strategy, running=True, pc_auto_mode=True, device_enable_mask=proc.device_enable_mask)
        page.apply_state(state)
        return page, proc, state

    def wait_for_update(self, proc):
        deadline = time.monotonic() + 2
        while proc.control_queue.empty() and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertFalse(proc.control_queue.empty())

    def test_all_enabled_devices_keep_edits_across_refresh_and_save_to_the_running_process(self):
        from PySide6.QtTest import QTest

        for strategy in MACHINE_CONFIG_FILE_BY_STRATEGY:
            page, proc, state = self.make_running_page(strategy)
            self.assertEqual(8, len(page.device_buttons))
            for sn, button in page.device_buttons.items():
                with self.subTest(strategy=strategy, sn=sn):
                    button.click()
                    field = page.fields["x_pos_speed"]
                    self.assertFalse(field.isReadOnly())
                    limit = proc.machine_config[str(sn)]["max_limit_pos"]
                    field.selectAll()
                    QTest.keyClicks(field, "450")
                    page.apply_state(state)
                    self.assertEqual("450", field.text())
                    self.assertTrue(proc.control_queue.empty())
                    page.save_button.click()
                    self.assertIn("已保存", page.save_result.text())
                    self.wait_for_update(proc)
                    proc._update_enable_value()
                    self.assertEqual(450, TomlLoader.load(proc.machine_config_path)[str(sn)]["x_pos_speed"])
                    self.assertEqual(450, proc.runtime_machine_config[sn]["x_pos_speed"])
                    self.assertIs(limit, proc.machine_config[str(sn)]["max_limit_pos"])

    def test_base_lock_only_blocks_saving_and_offline_save_skips_the_old_queue(self):
        page, proc, _ = self.make_running_page("frame_by_frame")
        page.apply_state(UiState("frame_by_frame", running=True, base=BaseState(stage="moving")))
        self.assertFalse(page.fields["x_pos_speed"].isReadOnly())
        page.fields["x_pos_speed"].setText("410")
        self.assertFalse(page.save_button.isEnabled())
        page._save_device()
        self.assertTrue(proc.control_queue.empty())
        page.apply_state(UiState("frame_by_frame", running=False))
        page.save_button.click()
        self.assertIn("下次启动", page.save_result.text())
        self.assertEqual(410, TomlLoader.load(proc.machine_config_path)["0"]["x_pos_speed"])
        self.assertTrue(proc.control_queue.empty())

    def test_failed_notification_distinguishes_file_save_from_online_update(self):
        page, proc, _ = self.make_running_page("frame_by_frame")
        page.fields["x_pos_speed"].setText("410")
        with patch.object(proc.control_queue, "put", side_effect=queue.Full("队列已满")):
            page.save_button.click()
        self.assertIn("在线更新失败", page.save_result.text())
        self.assertEqual(410, TomlLoader.load(proc.machine_config_path)["0"]["x_pos_speed"])
        self.assertTrue(proc.control_queue.empty())

    def test_next_frame_uses_new_parameters_on_an_active_device(self):
        page, proc, _ = self.make_running_page("frame_by_frame")
        proc.device_enable_mask = 5
        proc.frame_queue_manager = proc._create_frame_queue_manager()
        planner = MotionFrameByFramePlanning()
        page.device_buttons[1].click()
        page.fields["x_pos_speed"].setText("410")
        with patch.object(planner.xn_side_planner, "auto_xn_side_move", return_value=({}, False, False)) as move:
            planner.build_moving_frame(proc)
            self.assertEqual(500, move.call_args.args[1]["x_pos_speed"])
            page.save_button.click()
            self.assertIn("下一帧", page.save_result.text())
            self.wait_for_update(proc)
            proc._update_enable_value()
            planner.build_moving_frame(proc)
            self.assertEqual(410, move.call_args.args[1]["x_pos_speed"])

    def test_complete_workpiece_keeps_both_parameter_sets_until_next_workpiece(self):
        page, proc, _ = self.make_running_page("complete_workpiece")
        proc.device_enable_mask = 5
        proc.frame_queue_manager = proc._create_frame_queue_manager()
        planner = MotionCompleteWorkpiecePlanning()
        packet = {"left": {"stop_pulse": 20, "data": BlockData(outside_data=[OutsideData(outside_y_min=700)])}}
        proc.raw_data_queue.put(packet)
        proc._process_workpiece_data()
        page.device_buttons[1].click()
        page.fields["x_pos_speed"].setText("410")
        page.flat_fields["x_pos_speed"].setText("210")
        page.save_button.click()
        self.assertIn("新入队", page.save_result.text())
        self.wait_for_update(proc)
        proc.raw_data_queue.put(packet)
        with patch.object(proc, "_update_plc_data", return_value=True), patch("control.PlcCommunicationProcess.check_and_rotate_log"), \
                patch.object(proc, "_axis_to_moving_frame", side_effect=SystemExit), self.assertRaises(SystemExit):
            proc._run_main_loop()
        proc._handle_config_update(1, {"x_pos_speed": 420})
        proc.last_operate_state, proc.device_enable_mask = 5, 1
        with patch.object(planner.motion_to_target, "move_to_origin_safe", return_value=({}, True)) as retract:
            planner.build_moving_frame(proc)
            self.assertEqual(420, retract.call_args.args[1]["x_pos_speed"])
        proc.device_enable_mask = 5
        with patch.object(planner.xn_side_planner, "auto_xn_side_machine_move", return_value=({}, True, False)) as move:
            for regular, flat in ((500, 250), (410, 210)):
                planner.build_moving_frame(proc)
                for cfg in ("machine_cfg", "runtime_cfg"):
                    self.assertEqual(regular, move.call_args.kwargs[cfg]["x_pos_speed"])
                    self.assertEqual(flat, move.call_args.kwargs[cfg]["flat"]["x_pos_speed"])

    def test_early_flat_handoff_and_skipped_cabinet_prepare_the_next_piece_using_its_parameters(self):
        _, proc, _ = self.make_running_page("complete_workpiece")
        proc.frame_queue_manager = proc._create_frame_queue_manager()
        side = MotionCompleteWorkpiecePlanning().xn_side_planner
        side.flat_handoff_distance = 1000
        block = BlockData(fifo_frame_pos=2000, outside_data=[OutsideData(outside_y_min=700)])
        for speed in (250, 210):
            proc._handle_config_update(1, {"flat": {"x_pos_speed": speed}})
            proc.raw_data_queue.put({"left": {"stop_pulse": 20, "data": block}})
            proc._process_workpiece_data()
        frames = proc.frame_queue_manager.queues["left"][1]
        first = frames[0]
        ctx = side._build_context(first["machine_cfg"], first["runtime_cfg"]["flat"], proc.plc_data, block, "flat")
        # 平板交接以 Z 轴已到达本机绝对喷涂位置为前提。
        proc.plc_data.AxisList[get_axis_index("xn_side", "left", "z")].Pos = side._get_mode_z_target(ctx)
        with patch.object(side, "_resolve_spray_mode", return_value="flat"), patch.object(side, "_state_wait_flat_handoff", return_value=None) as handoff, \
                patch.object(side, "_build_safe_axes_for_z_target", return_value=({}, False)) as prepare:
            side._try_flat_handoff(ctx, frames)
            side._wait_missed_cabinet_clear(ctx, first["runtime_cfg"], frames)
            for call in (handoff, prepare):
                self.assertEqual(210, call.call_args.args[0]["runtime_cfg"]["x_pos_speed"])
