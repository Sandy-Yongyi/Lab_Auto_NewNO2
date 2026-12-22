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
        self.controller.set_device_enable_mask = Mock()
        self.controller.set_manual_chain_control = Mock()
        self.page = DeviceControlPage(self.controller)
        self.addCleanup(self.page.close)
        self.button = self.page.base_adjustment_button
        self.chain = self.page.chain_control_panel
        devices = (DeviceState("PLC", True), DeviceState("伺服", True))
        self.idle = UiState("frame_by_frame", running=True, devices=devices, pc_auto_mode=True, plc_connection_generation=1, device_enable_mask=1, chain_stopped=True)
        self.ready = replace(self.idle, base=BaseState(adjusting=True, mode_request_id=1, stage="ready"), device_enable_mask=511)
        self.page.apply_state(self.idle)

    def test_switch_is_below_master_and_layout_fits_minimum_window(self):
        from view.main_window import IndustrialMainWindow

        window = IndustrialMainWindow(self.controller)
        self.addCleanup(window.close)
        window.navigation.setCurrentRow(1)
        window.resize(1200, 760)
        window.show()
        window.apply_state(self.ready)
        self.app.processEvents()
        page = window.device_control_page
        button = page.base_adjustment_button
        self.assertEqual("设备底座调整", button.text())
        self.assertEqual(page.enable_button.x(), button.x())
        self.assertEqual(page.enable_button.width(), button.width())
        self.assertLess(page.enable_button.geometry().bottom(), button.y())
        self.assertLess(button.geometry().bottom(), page.device_buttons[0].y())
        self.assertTrue(page.rect().contains(page.chain_control_panel.geometry()))
        self.assertLessEqual(page.minimumSizeHint().height(), page.height())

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
        self.assertFalse(self.chain.run_button.isEnabled())
        self.page.apply_state(self.idle)
        self.assertFalse(self.chain.open_button.isEnabled())
        self.assertFalse(self.page.device_buttons[0].isEnabled())
        self.page.apply_state(replace(self.ready, manual_chain_control=5))
        self.assertTrue(self.button.isChecked())
        self.assertTrue(self.button.isEnabled())
        self.assertFalse(self.page.enable_button.isEnabled())
        self.assertTrue(all(b.isChecked() and not b.isEnabled() for b in self.page.device_buttons))
        self.assertFalse(self.chain.run_button.isEnabled())
        self.assertFalse(self.chain.speed.isEnabled())
        self.assertFalse(self.chain.forward_button.isEnabled())
        self.assertTrue(self.chain.close_button.isEnabled())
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
