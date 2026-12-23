import os
import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

from model.telemetry.UiState import BaseState, DeviceState, UiState

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


class AdjustmentModeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication

        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        from view.pages import DeviceControlPage

        self.controller = SimpleNamespace(strategy_name="frame_by_frame", control_type=2, set_base_adjustment=Mock(side_effect=[1, 2]))
        self.controller.set_pc_auto_mode = Mock(side_effect=[1, 2])
        self.controller.set_cleaning_mode = Mock(side_effect=[1, 2])
        self.controller.set_device_enable_mask = Mock()
        self.controller.set_manual_chain_control = Mock()
        self.page = DeviceControlPage(self.controller)
        self.addCleanup(self.page.close)
        self.button = self.page.base_adjustment_button
        self.chain = self.page.chain_control_panel
        devices = (DeviceState("PLC", True), DeviceState("伺服", True))
        self.idle = UiState("frame_by_frame", running=True, devices=devices, pc_auto_mode=True, plc_connection_generation=1, device_enable_mask=1, chain_stopped=True)
        self.ready = replace(self.idle, base=BaseState(adjusting=True, mode_request_id=1, stage="ready"), manual_chain_control=1)
        self.cleaning = replace(self.idle, cleaning_mode=True, manual_chain_control=1, mode_request_id=1)
        self.page.apply_state(self.idle)

    def test_mode_switch_order_and_layout_fit_minimum_window(self):
        from view.main_window import IndustrialMainWindow

        window = IndustrialMainWindow(self.controller)
        self.addCleanup(window.close)
        window.navigation.setCurrentRow(1)
        window.resize(1200, 760)
        window.show()
        window.apply_state(self.ready)
        self.app.processEvents()
        page = window.device_control_page
        switches = (page.auto_mode_button, page.enable_button, page.cleaning_mode_button, page.base_adjustment_button)
        buttons = (*switches, *page.device_buttons, page.chain_control_panel.run_button, page.chain_control_panel.stop_button)
        standard_height = window.realtime_page.start_button.sizeHint().height()
        button_sizes = [button.size() for button in buttons]
        self.assertTrue(all(size.height() == standard_height for size in button_sizes))
        self.assertEqual(0, page.device_scroll.verticalScrollBar().maximum())
        self.assertEqual(["自动模式", "设备总使能", "清理模式", "设备底座调整"], [button.text() for button in switches])
        for button, below in zip(switches, (*switches[1:], page.device_buttons[0])):
            self.assertEqual(button.x(), below.x())
            self.assertEqual(button.width(), below.width())
            self.assertLess(button.geometry().bottom(), below.y())
        self.assertTrue(page.rect().contains(page.chain_control_panel.geometry()))
        self.assertLessEqual(page.minimumSizeHint().height(), page.height())
        window.apply_state(replace(self.cleaning, cleaning_error="链条未停止", alarms=("链条未停止",)))
        self.app.processEvents()
        self.assertLessEqual(page.minimumSizeHint().height(), page.height())
        self.assertEqual(button_sizes, [button.size() for button in buttons])
        self.assertTrue(page.rect().contains(page.chain_control_panel.geometry()))
        for button in switches:
            self.assertGreaterEqual(button.height(), button.minimumSizeHint().height())

    def test_jog_defaults_to_disabled_master_until_auto_is_confirmed(self):
        jog = replace(self.idle, pc_auto_mode=False, device_enable_mask=0)
        self.page.apply_state(jog)
        button = self.page.auto_mode_button
        self.assertEqual("点动模式", button.text())
        self.assertFalse(button.isChecked())
        button.click()
        self.controller.set_pc_auto_mode.assert_called_once_with(True)
        self.assertFalse(button.isEnabled())
        self.assertFalse(self.page.enable_button.isEnabled())
        self.assertFalse(self.chain.open_button.isEnabled())
        auto = replace(jog, pc_auto_mode=True, mode_request_id=1)
        self.page.apply_state(auto)
        self.assertEqual("自动模式", button.text())
        self.assertTrue(button.isChecked())
        self.assertTrue(self.page.enable_button.isEnabled())
        self.page.apply_state(replace(auto, device_enable_mask=1))
        self.assertFalse(button.isEnabled())
        self.page.apply_state(auto)
        button.click()
        self.controller.set_pc_auto_mode.assert_called_with(False)
        self.page.apply_state(replace(jog, devices=()))
        self.assertFalse(button.isEnabled())

    def test_cleaning_requires_auto_enable_empty_data_and_confirmed_chain_stop(self):
        button = self.page.cleaning_mode_button
        moving = ({"chain_stopped": False}, {"chain_stopped": None}, {"manual_chain_control": 3})
        for changes in (*moving, {"device_enable_mask": 0}, {"pc_auto_mode": False}, {"plc_connection_generation": None}):
            self.page.apply_state(replace(self.idle, **changes))
            self.assertFalse(button.isEnabled(), changes)
            self.assertFalse(self.button.isEnabled(), changes)
        self.page.apply_state(replace(self.idle, cleaning_error="队列中有工件"))
        self.assertFalse(button.isEnabled())
        self.assertIn("队列中有工件", self.page.cleaning_hint.text())
        self.page.apply_state(replace(self.idle, all_devices_safe=True))
        self.assertIn("全部 X 轴", self.page.cleaning_hint.text())
        self.assertIn("最大限位", self.page.cleaning_hint.text())
        self.assertIn("其余轴保持", self.page.cleaning_hint.text())
        button.click()
        self.controller.set_cleaning_mode.assert_called_once_with(True)
        self.assertFalse(button.isChecked())
        self.assertFalse(button.isEnabled())
        self.assertFalse(self.chain.open_button.isChecked())
        self.assertFalse(self.chain.run_button.isEnabled())
        self.assertFalse(self.button.isEnabled())
        self.assertFalse(self.page.enable_button.isEnabled())
        self.assertFalse(self.page.device_buttons[0].isEnabled())
        self.page.apply_state(self.cleaning)
        self.assertTrue(button.isChecked())
        self.assertFalse(self.button.isEnabled())
        self.assertIn("最大限位", self.page.cleaning_hint.text())
        self.assertIn("其余轴保持", self.page.cleaning_hint.text())
        self.page.apply_state(replace(self.cleaning, cleaning_error="链条未停止", manual_chain_control=3, chain_stopped=False))
        self.assertIn("链条未停止", self.page.cleaning_hint.text())
        self.assertTrue(all(not device.isEnabled() for device in self.page.device_buttons))
        self.assertFalse(self.page.device_buttons[0].isChecked())
        self.controller.set_device_enable_mask.assert_not_called()
        self.chain.stop_button.click()
        self.controller.set_manual_chain_control.assert_called_once_with("stop", 0)
        button.click()
        self.assertEqual([call(True), call(False)], self.controller.set_cleaning_mode.call_args_list)
        self.page.apply_state(self.cleaning)
        self.assertFalse(self.page.device_buttons[0].isEnabled())
        self.page.apply_state(replace(self.idle, mode_request_id=2))
        self.assertTrue(self.page.device_buttons[0].isEnabled())
        self.assertTrue(self.button.isEnabled())

    def test_cleaning_and_adjustment_keep_only_master_enable_and_hold_chain_stopped(self):
        for state in (self.cleaning, self.ready):
            with self.subTest(state=state):
                self.page.apply_state(replace(self.idle, device_enable_mask=511))
                self.assertTrue(all(device.isChecked() for device in self.page.device_buttons))
                self.page.apply_state(state)
                self.assertTrue(self.page.auto_mode_button.isChecked())
                self.assertFalse(self.page.auto_mode_button.isEnabled())
                self.assertTrue(self.page.enable_button.isChecked())
                self.assertFalse(self.page.enable_button.isEnabled())
                self.assertIn("自动规划已暂停", self.page.enable_hint.text())
                self.assertTrue(all(not device.isChecked() and not device.isEnabled() for device in self.page.device_buttons))
                self.assertTrue(self.chain.open_button.isChecked())
                self.assertTrue(self.chain.stop_button.isChecked())
                self.assertFalse(self.chain.speed.isEnabled())
                chain = self.chain
                for button in (chain.open_button, chain.close_button, chain.forward_button, chain.reverse_button, chain.run_button, chain.confirm_speed_button):
                    self.assertFalse(button.isEnabled())
                    button.click()
                self.page.device_buttons[0].click()
                self.controller.set_device_enable_mask.assert_not_called()
                self.controller.set_manual_chain_control.assert_not_called()

    def test_cleaning_close_ack_keeps_modes_locked_until_x_axes_stop_at_safety(self):
        self.page.apply_state(replace(self.idle, device_enable_mask=511))
        button = self.page.cleaning_mode_button
        button.click()
        self.page.apply_state(self.cleaning)
        button.click()
        self.page.apply_state(self.cleaning)
        self.assertIn("等待模式切换确认", self.page.cleaning_hint.text())
        self.assertFalse(button.isEnabled())
        self.page.apply_state(replace(self.cleaning, cleaning_returning=True, mode_request_id=2))
        self.assertFalse(self.page._mode_timeout.isActive())
        self.assertIn("收回中", self.page.cleaning_hint.text())
        self.assertIn("安全位", self.page.cleaning_hint.text())
        self.assertIn("停稳", self.page.cleaning_hint.text())
        self.assertIn("其余轴保持", self.page.cleaning_hint.text())
        for switch in (button, self.page.auto_mode_button, self.page.enable_button):
            self.assertTrue(switch.isChecked())
            self.assertFalse(switch.isEnabled())
            switch.click()
        self.assertFalse(self.button.isEnabled())
        self.assertFalse(self.chain.close_button.isEnabled())
        self.assertFalse(self.chain.run_button.isEnabled())
        self.assertTrue(all(not device.isEnabled() and not device.isChecked() for device in self.page.device_buttons))
        self.assertEqual([call(True), call(False)], self.controller.set_cleaning_mode.call_args_list)
        self.page.apply_state(replace(self.idle, mode_request_id=2, cleaning_return_complete=True))
        self.assertFalse(button.isChecked())
        self.assertTrue(button.isEnabled())
        self.assertEqual("全部 X 轴收回完成，清理模式已关闭", self.page.cleaning_hint.text())
        self.assertTrue(self.page.enable_button.isChecked())
        self.assertTrue(all(device.isEnabled() and not device.isChecked() for device in self.page.device_buttons))
        self.controller.set_device_enable_mask.assert_not_called()

    def test_completed_retraction_does_not_require_an_intermediate_frame_or_override_interlocks(self):
        completed = replace(self.idle, cleaning_return_complete=True)
        self.page.apply_state(completed)
        self.assertIn("收回完成", self.page.cleaning_hint.text())
        for changes in ({"chain_stopped": False}, {"cleaning_error": "队列中有工件"}, {"base": self.ready.base}, {"device_enable_mask": 0}, {"devices": ()}):
            self.page.apply_state(replace(completed, **changes))
            self.assertFalse(self.page.cleaning_mode_button.isEnabled())
            self.assertNotIn("收回完成", self.page.cleaning_hint.text())
        self.page.apply_state(completed)
        self.page.cleaning_mode_button.click()
        self.controller.set_cleaning_mode.assert_called_once_with(True)
        self.assertNotIn("收回完成", self.page.cleaning_hint.text())

    def test_interrupted_retraction_requires_manual_close(self):
        button = self.page.cleaning_mode_button
        self.controller.set_cleaning_mode = Mock(return_value=2)
        self.page.apply_state(replace(self.cleaning, cleaning_returning=True))
        self.assertFalse(button.isEnabled())
        self.page.apply_state(replace(self.cleaning, cleaning_error="链条未停止"))
        self.assertTrue(button.isChecked())
        self.assertTrue(button.isEnabled())
        self.assertIn("请关闭清理模式", self.page.cleaning_hint.text())
        self.assertFalse(self.page.enable_button.isEnabled())
        self.assertFalse(self.page.auto_mode_button.isEnabled())
        self.assertFalse(self.chain.close_button.isEnabled())
        button.click()
        self.controller.set_cleaning_mode.assert_called_once_with(False)
        self.assertFalse(button.isEnabled())
        self.page.apply_state(replace(self.idle, mode_request_id=2))
        self.assertFalse(button.isChecked())
        self.assertNotIn("收回完成", self.page.cleaning_hint.text())
        self.assertTrue(all(not device.isChecked() for device in self.page.device_buttons))

    def test_stale_mode_confirmation_is_ignored_until_rejection_or_reconnection(self):
        self.page.cleaning_mode_button.click()
        self.page.apply_state(replace(self.idle, base=BaseState(mode_request_id=1)))
        self.assertFalse(self.page.device_buttons[0].isEnabled())
        self.page.apply_state(replace(self.idle, mode_request_id=1, cleaning_error="存在工件数据"))
        self.assertFalse(self.page.cleaning_mode_button.isChecked())
        self.assertTrue(self.page.device_buttons[0].isEnabled())
        self.page.apply_state(replace(self.idle, mode_request_id=1))
        self.page.cleaning_mode_button.click()
        self.page.apply_state(replace(self.idle, plc_connection_generation=2, pc_auto_mode=False, device_enable_mask=0))
        self.assertTrue(self.page.auto_mode_button.isEnabled())

    def test_mode_authorization_cannot_survive_reconnection(self):
        for button, state in ((self.page.auto_mode_button, replace(self.idle, device_enable_mask=0, pc_auto_mode=False)), (self.page.cleaning_mode_button, self.idle)):
            self.page.apply_state(state)
            with patch("view.pages.authorize", return_value=False):
                button.click()
            self.assertFalse(button.isChecked())

            def reconnect(*_):
                self.page.apply_state(replace(state, plc_connection_generation=2))
                return True

            with patch("view.pages.authorize", side_effect=reconnect):
                button.click()
        self.controller.set_pc_auto_mode.assert_not_called()
        self.controller.set_cleaning_mode.assert_not_called()

    def test_requires_live_master_auto_and_authorization_in_same_connection(self):
        for changes in ({"devices": ()}, {"running": False}, {"stopping": True}, {"device_enable_mask": 0}, {"pc_auto_mode": False}, {"plc_connection_generation": None}):
            self.page.apply_state(replace(self.idle, **changes))
            self.assertFalse(self.button.isEnabled())
        for control_type in (1, 3):
            self.controller.control_type = control_type
            self.page.apply_state(self.idle)
            self.assertFalse(self.button.isEnabled())
        self.controller.control_type = 2
        self.page.apply_state(self.idle)
        with patch("view.pages.authorize", return_value=False):
            self.button.click()
        self.assertFalse(self.button.isChecked())

        def reconnect(*_):
            self.page.apply_state(replace(self.idle, plc_connection_generation=2))
            return True

        with patch("view.pages.authorize", side_effect=reconnect):
            self.button.click()
        self.controller.set_base_adjustment.assert_not_called()

    def test_pending_and_adjusting_block_device_and_chain_commands_until_close_ack(self):
        self.page.apply_state(replace(self.idle, manual_chain_control=5))
        self.assertTrue(self.chain.run_button.isEnabled())
        self.button.click()
        self.assertFalse(self.button.isChecked())
        self.assertFalse(self.button.isEnabled())
        self.assertFalse(self.page.cleaning_mode_button.isEnabled())
        self.assertFalse(self.chain.run_button.isEnabled())
        self.assertFalse(self.chain.close_button.isEnabled())
        self.page.apply_state(self.idle)
        self.assertFalse(self.chain.open_button.isChecked())
        self.assertFalse(self.chain.open_button.isEnabled())
        self.assertFalse(self.page.device_buttons[0].isEnabled())
        self.page.apply_state(replace(self.ready, manual_chain_control=5))
        self.assertTrue(self.button.isChecked())
        self.assertTrue(self.button.isEnabled())
        self.assertFalse(self.page.cleaning_mode_button.isEnabled())
        self.assertFalse(self.page.enable_button.isEnabled())
        self.assertTrue(all(not b.isChecked() and not b.isEnabled() for b in self.page.device_buttons))
        self.assertFalse(self.chain.run_button.isEnabled())
        self.assertFalse(self.chain.speed.isEnabled())
        self.assertFalse(self.chain.forward_button.isEnabled())
        self.assertFalse(self.chain.close_button.isEnabled())
        self.page.device_buttons[1].click()
        self.chain.run_button.click()
        self.controller.set_device_enable_mask.assert_not_called()
        self.controller.set_manual_chain_control.assert_not_called()
        self.button.click()
        self.assertEqual([call(True), call(False)], self.controller.set_base_adjustment.call_args_list)
        self.page.apply_state(self.ready)
        self.assertFalse(self.button.isEnabled())
        self.page.apply_state(replace(self.idle, base=BaseState(mode_request_id=2)))
        self.assertFalse(self.button.isChecked())
        self.assertTrue(self.page.device_buttons[0].isEnabled())
        self.assertTrue(self.chain.open_button.isEnabled())

    def test_timeout_locks_until_ack_and_rejection_leaves_devices_unchanged(self):
        self.button.click()
        self.page._mode_timeout.stop()
        self.page._mode_timeout.timeout.emit()
        self.assertIn("超时", self.page.base_hint.text())
        self.assertFalse(self.button.isEnabled())
        self.assertFalse(self.chain.open_button.isEnabled())
        self.page.apply_state(replace(self.idle, base=BaseState(mode_request_id=1, message="请先停止链条")))
        self.assertIn("停止链条", self.page.base_hint.text())
        self.assertTrue(self.button.isEnabled())
        self.assertFalse(self.button.isChecked())
        self.assertTrue(all(not b.isChecked() for b in self.page.device_buttons))

    def test_motion_can_be_stopped_but_finished_state_requires_restart(self):
        state = replace(self.ready, manual_chain_control=3, chain_stopped=False, base=replace(self.ready.base, stage="moving", message="底座移动中"))
        self.page.apply_state(state)
        self.chain.stop_button.click()
        self.controller.set_manual_chain_control.assert_called_once_with("stop", 0)
        with patch("view.pages.authorize", return_value=False) as auth:
            self.button.click()
            auth.assert_not_called()
        self.controller.set_base_adjustment.assert_called_once_with(False)
        for stage in ("completed", "failed"):
            self.page.apply_state(replace(self.idle, base=BaseState(stage=stage, message="需重启软件")))
            self.assertIn("重启", self.page.enable_hint.text())
            self.assertIn("重启", self.page.base_hint.text())
            self.assertFalse(self.button.isEnabled())
            self.assertTrue(all(not b.isEnabled() for b in self.page.device_buttons))
            self.assertFalse(self.page.enable_button.isEnabled())
            self.assertFalse(self.chain.open_button.isEnabled())
            self.assertFalse(self.chain.run_button.isEnabled())
        self.page.apply_state(UiState.empty("frame_by_frame"))
        self.page.apply_state(self.idle)
        self.assertTrue(self.button.isEnabled())

    def test_config_edits_remain_local_until_mode_exits(self):
        from view.pages import DeviceConfigurationPage

        page = DeviceConfigurationPage(self.controller)
        self.addCleanup(page.close)
        page.apply_state(self.idle)
        page.fields["x_pos_speed"].setText("425")
        self.controller.base_mode_pending = True
        page.apply_state(self.idle)
        self.assertFalse(page.save_button.isEnabled())
        self.controller.base_mode_pending = False
        page.apply_state(self.ready)
        self.assertFalse(page.save_button.isEnabled())
        self.assertFalse(page.fields["x_pos_speed"].isReadOnly())
        page.apply_state(self.idle)
        self.assertTrue(page.save_button.isEnabled())
        self.assertEqual("425", page.fields["x_pos_speed"].text())
