import os
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


class FakeController:
    def __init__(self):
        self.start_calls = 0
        self.stop_calls = 0

    def start(self):
        self.start_calls += 1

    def stop(self):
        self.stop_calls += 1


class IndustrialMainWindowTests(unittest.TestCase):
    def test_native_title_bar_shows_icon_and_configured_date(self):
        from view.main_window import IndustrialMainWindow

        window = IndustrialMainWindow(FakeController(), release_date="2026-12-09")

        self.assertFalse(window.windowIcon().isNull())
        self.assertEqual("JOIHEY · 智能喷涂控制中心 · 2026-12-09", window.windowTitle())
        window.close()

    def test_manual_chain_defaults_and_keeps_stop_available(self):
        from dataclasses import replace
        from unittest.mock import Mock

        from model.telemetry.UiState import DeviceState, UiState
        from view.pages import DeviceControlPage

        controller = Mock()
        page = DeviceControlPage(controller)
        page.resize(850, 540)
        page.show()
        self.app.processEvents()
        chain = page.chain_control_panel
        devices = (DeviceState("PLC", True), DeviceState("伺服", True))
        state = UiState("frame_by_frame", running=True, devices=devices, pc_auto_mode=True, plc_connection_generation=0, chain_stopped=True)
        page.apply_state(state)
        self.assertEqual((0.5, 6.0, 1.5), (chain.speed.minimum(), chain.speed.maximum(), chain.speed.value()))
        self.assertEqual("", chain.speed.suffix())
        self.assertEqual(chain.speed.ButtonSymbols.NoButtons, chain.speed.buttonSymbols())
        for width in (850, 620, 1020):
            page.resize(width, 540)
            self.app.processEvents()
            for reference, button in ((page.device_buttons[0], chain.direction_buttons), (page.device_buttons[4], chain.motion_buttons)):
                self.assertLessEqual(abs(reference.width() - button.width()), 1)
                self.assertLessEqual(abs(reference.mapTo(page, reference.rect().topLeft()).x() - button.mapTo(page, button.rect().topLeft()).x()), 1)
            self.assertEqual(chain.direction_buttons.width(), chain.forward_button.width() + chain.reverse_button.width())
            self.assertLessEqual(abs(chain.forward_button.width() - chain.reverse_button.width()), 1)
            self.assertEqual(chain.close_button.size(), chain.confirm_speed_button.size())
            self.assertEqual(chain.close_button.mapTo(page, chain.close_button.rect().topLeft()).x(),
                             chain.confirm_speed_button.mapTo(page, chain.confirm_speed_button.rect().topLeft()).x())
            self.assertEqual(chain.authority_label.mapTo(page, chain.authority_label.rect().topLeft()).x(),
                             chain.sent_speed_hint.mapTo(page, chain.sent_speed_hint.rect().topLeft()).x())
        self.assertFalse(chain.sent_speed_hint.wordWrap())
        self.assertFalse(chain.forward_button.isEnabled())
        self.assertTrue(chain.close_button.isChecked())
        self.assertTrue(chain.forward_button.isChecked())
        self.assertTrue(chain.stop_button.isChecked())
        with patch("view.pages.authorize", return_value=True):
            chain.open_button.click()
            controller.set_manual_chain_control.assert_called_once_with("open", 0)
            page.apply_state(replace(state, manual_chain_control=5, manual_chain_sent_speed=25))
            self.assertTrue(chain.open_button.isChecked())
            self.assertFalse(chain.close_button.isChecked())
            self.assertEqual("当前下发链速为 1.50 m/min", chain.sent_speed_hint.text())
            self.assertTrue(chain.run_button.isEnabled())
            chain.forward_button.click()
            self.assertTrue(chain.forward_button.isChecked())
            chain.reverse_button.click()
            controller.set_manual_chain_control.assert_called_with("select_reverse", 0)
            self.assertFalse(chain.forward_button.isChecked())
            self.assertTrue(chain.reverse_button.isChecked())
            chain.run_button.click()
            controller.set_manual_chain_control.assert_called_with("reverse", 0)
        running_state = replace(state, manual_chain_control=3, chain_stopped=False, manual_chain_sent_speed=25)
        page.apply_state(running_state)
        self.assertFalse(chain.close_button.isEnabled())
        self.assertFalse(chain.forward_button.isEnabled())
        self.assertFalse(chain.stop_button.isChecked())
        self.assertTrue(chain.run_button.isChecked())
        self.assertTrue(chain.speed.isEnabled())
        self.assertFalse(chain.confirm_speed_button.isEnabled())
        controller.set_manual_chain_control.reset_mock()
        chain.speed.setValue(0.5)
        self.assertEqual(8, chain._speed_mm_s())
        chain.speed.setValue(0.51)
        self.assertEqual(9, chain._speed_mm_s())
        chain.speed.setValue(6.0)
        self.assertEqual(100, chain._speed_mm_s())
        chain.speed.setValue(3.0)
        self.assertEqual("当前下发链速为 1.50 m/min", chain.sent_speed_hint.text())
        controller.set_manual_chain_control.assert_not_called()
        with patch("view.pages.authorize", return_value=True):
            chain.confirm_speed_button.click()
        controller.set_manual_chain_control.assert_called_once_with("set_speed", 50)
        self.assertEqual("当前下发链速为 1.50 m/min", chain.sent_speed_hint.text())
        page.apply_state(replace(running_state, manual_chain_set_speed=50, manual_chain_sent_speed=50))
        self.assertEqual("当前下发链速为 3.00 m/min", chain.sent_speed_hint.text())
        chain.stop_button.click()
        controller.set_manual_chain_control.assert_called_with("stop", 0)
        page.apply_state(replace(state, manual_chain_control=1, chain_stopped=False))
        self.assertFalse(chain.close_button.isEnabled())
        page.apply_state(replace(state, manual_chain_control=1))
        self.assertTrue(chain.close_button.isEnabled())
        page.apply_state(replace(state, devices=(devices[0], DeviceState("伺服", False))))
        self.assertFalse(chain.open_button.isEnabled())

    def test_all_pages_refresh_even_when_hidden(self):
        from model.telemetry.UiState import UiState
        from view.main_window import IndustrialMainWindow
        window = IndustrialMainWindow(FakeController())
        state = UiState(strategy_name='frame_by_frame', chain_position=987)
        with patch.object(window.realtime_page, 'apply_state') as realtime, \
                patch.object(window.device_control_page, 'apply_state') as devices, \
                patch.object(window.base_control_page, 'apply_state') as bases, \
                patch.object(window.configuration_page, 'apply_state') as config:
            window.apply_state(state)
            realtime.assert_called_once_with(state)
            devices.assert_called_once_with(state)
            bases.assert_called_once_with(state)
            config.assert_called_once_with(state)
            window.navigation.setCurrentRow(2)
            config.assert_called_once_with(state)
            window.apply_state(state)
            self.assertEqual(2, realtime.call_count)
            self.assertEqual(2, devices.call_count)
            self.assertEqual(2, config.call_count)

    def test_startup_error_is_displayed_without_escaping_qt_slot(self):
        from view.main_window import IndustrialMainWindow

        controller = FakeController()
        window = IndustrialMainWindow(controller)
        with patch.object(controller, "start", side_effect=RuntimeError("PLC unavailable")):
            window.realtime_page._start()
        self.assertIn("PLC unavailable", window.realtime_page.chain_status.text())

    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication

        cls.app = QApplication.instance() or QApplication([])

    def test_main_window_exposes_all_workspace_routes(self):
        from view.main_window import IndustrialMainWindow

        window = IndustrialMainWindow(controller=FakeController())
        self.assertEqual(window.route_names(), ("realtime", "device_control", "configuration", "lidar_status", "base_control"))
        window.navigation.setCurrentRow(4)
        self.assertIs(window.workspace.currentWidget(), window.base_control_page)

    def test_base_move_has_direct_safe_stop_and_locks_parameter_save(self):
        from model.telemetry.UiState import BaseState, UiState
        from view.main_window import IndustrialMainWindow

        controller = FakeController()
        window = IndustrialMainWindow(controller)
        window.navigation.setCurrentRow(4)
        window.apply_state(UiState("frame_by_frame", running=True, base=BaseState(stage="moving", message="等待左右到位")))
        self.assertEqual("等待左右到位", window.system_status.text())
        self.assertFalse(window.configuration_page.save_button.isEnabled())
        self.assertFalse(window.base_control_page.stop_button.isHidden())
        window.base_control_page.stop_button.click()
        self.assertEqual(1, controller.stop_calls)

    def test_restart_prompt_survives_navigation_after_a_base_move(self):
        from model.telemetry.UiState import BaseState, UiState
        from view.main_window import IndustrialMainWindow

        window = IndustrialMainWindow(FakeController())
        self.addCleanup(window.close)
        for stage in ("completed", "failed"):
            window.apply_state(UiState("frame_by_frame", running=True, base=BaseState(stage=stage)))
            for index in (4, 1, 0):
                window.navigation.setCurrentRow(index)
                self.assertIn("重启软件", window.system_status.text())
                self.assertIn("已锁定", window.system_status.text())
                self.assertFalse(window.device_control_page.enable_button.isEnabled())

    def test_lidar_status_page_displays_counts_and_waiting_feedback(self):
        from PySide6.QtWidgets import QLabel
        from model.telemetry.UiState import LidarState, UiState
        from view.main_window import IndustrialMainWindow

        window = IndustrialMainWindow(FakeController())
        window.navigation.setCurrentRow(3)
        self.assertIs(window.workspace.currentWidget(), window.lidar_status_page)
        window.apply_state(UiState(strategy_name="frame_by_frame", lidars=(
            LidarState("1", "left", 3800, 23), LidarState("2", "left", 1700, 0), LidarState("4", "right", None),
        )))
        labels = [label.text() for label in window.lidar_status_page.findChildren(QLabel)]
        for label in ("左侧激光", "右侧激光", "激光 1", "3800 mm", "23 点", "0 点", "待反馈"):
            self.assertIn(label, labels)
        self.assertLess(labels.index("激光 1"), labels.index("激光 2"))
        window.apply_state(UiState(strategy_name="frame_by_frame", lidars=(
            LidarState("1", "left", 3800, 0), LidarState("2", "left", 1700, 71), LidarState("4", "right", None),
        )))
        labels = [label.text() for label in window.lidar_status_page.findChildren(QLabel)]
        self.assertIn("71 点", labels)
        self.assertNotIn("23 点", labels)

    def test_running_state_keeps_stop_enabled(self):
        from model.telemetry.UiState import UiState
        from view.main_window import IndustrialMainWindow

        window = IndustrialMainWindow(controller=FakeController())
        window.apply_state(UiState.empty("complete_workpiece").__class__(strategy_name="complete_workpiece", running=True))
        self.assertTrue(window.realtime_page.stop_button.isEnabled())

    def test_workspace_pages_accept_runtime_state_and_expose_inline_configuration(self):
        from model.telemetry.UiState import TaskState, UiState
        from view.main_window import IndustrialMainWindow

        window = IndustrialMainWindow(controller=FakeController())
        state = UiState(strategy_name="complete_workpiece", chain_speed=31, chain_speed_mm_s=25, chain_position=12345, task=TaskState("柜体自动喷涂", "xn_side 分枪", 75, 6, 8),)
        window.apply_state(state)

        self.assertIn("1.50 m/min", window.realtime_page.scan_speed.text())
        self.assertIn("12345", window.realtime_page.chain_position.text())
        self.assertIn("xn_side", window.realtime_page.task_stage.text())
        self.assertEqual(5, window.workspace.count())
        self.assertEqual(["实时控制", "设备控制", "设备配置", "激光状态", "底座控制"], [window.navigation.item(i).text() for i in range(window.navigation.count())])
        for name in ("acquisition_page", "tasks_page", "logs_page"):
            self.assertFalse(hasattr(window, name))
        window.navigation.setCurrentRow(2)
        self.assertIs(window.workspace.currentWidget(), window.configuration_page)
        self.assertIsNotNone(window.configuration_page.tabs)

    def test_header_status_follows_runtime_state(self):
        from model.telemetry.UiState import UiState
        from view.main_window import IndustrialMainWindow

        window = IndustrialMainWindow(controller=FakeController())
        window.apply_state(UiState(strategy_name="complete_workpiece", running=True, chain_status="运行中"))

        self.assertIn("运行中", window.system_status.text())

    def test_device_badges_keep_device_names_when_feedback_updates(self):
        from model.telemetry.UiState import DeviceState, UiState
        from view.main_window import IndustrialMainWindow
        window = IndustrialMainWindow(FakeController())
        window.apply_state(UiState(strategy_name="complete_workpiece", devices=(
            DeviceState("PLC", False, "未连接"), DeviceState("激光", False, "未连接"), DeviceState("伺服", False, "待确认"))))
        self.assertIn("PLC", window.realtime_page.plc_badge.text())
        self.assertIn("激光", window.realtime_page.lidar_badge.text())
        self.assertIn("伺服", window.realtime_page.servo_badge.text())

    def test_close_waits_for_safe_stop_and_then_closes(self):
        from model.telemetry.UiState import UiState
        from PySide6.QtGui import QCloseEvent
        from view.main_window import IndustrialMainWindow

        controller = FakeController()
        window = IndustrialMainWindow(controller)
        window.apply_state(UiState(strategy_name="complete_workpiece", running=True))
        event = QCloseEvent()
        window.closeEvent(event)
        self.assertFalse(event.isAccepted())
        self.assertEqual(1, controller.stop_calls)
        window.closeEvent(QCloseEvent())
        self.assertEqual(1, controller.stop_calls)
        window.apply_state(UiState(strategy_name="complete_workpiece"))
        self.app.processEvents()
        event = QCloseEvent()
        window.closeEvent(event)
        self.assertTrue(event.isAccepted())
