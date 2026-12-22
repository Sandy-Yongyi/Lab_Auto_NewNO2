import os
import queue
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from model.telemetry.UiState import UiState
from model.utils.MachineConfigUtil import MACHINE_CONFIG_FILE_BY_STRATEGY
from model.utils.TomlLoader import TomlLoader

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


class DeviceDraftTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication

        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        from view.pages import DeviceConfigurationPage

        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        for name in (*MACHINE_CONFIG_FILE_BY_STRATEGY.values(), "SprayConfig.toml"):
            (self.root / name).write_bytes((Path("model/tomls") / name).read_bytes())
        self.messages = queue.Queue()
        self.page = DeviceConfigurationPage(SimpleNamespace(strategy_name="frame_by_frame", config_dir=directory.name, control_queue=self.messages))
        self.addCleanup(self.page.close)
        self._enable("frame_by_frame")

    def _enable(self, strategy):
        self.page.apply_state(UiState(strategy_name=strategy, running=True, pc_auto_mode=True, device_enable_mask=511))
        self.page.device_buttons[1].click()

    def test_enabled_device_keeps_typing_on_refresh_and_reselection(self):
        from PySide6.QtTest import QTest

        field = self.page.fields["x_pos_speed"]
        field.selectAll()
        QTest.keyClicks(field, "321")
        self._enable("frame_by_frame")
        self.assertIs(field, self.page.fields["x_pos_speed"])
        self.assertEqual("321", field.text())
        self.assertIn("未保存", self.page.parameter_title.text())
        self.assertTrue(self.page.device_buttons[1].isChecked())
        self.page.device_buttons[5].click()
        self.page.fields["x_pos_speed"].setText("418")
        self.page.device_buttons[1].click()
        self.assertEqual("321", self.page.fields["x_pos_speed"].text())
        self.assertTrue(self.messages.empty())
        self.page.save_button.click()
        self.assertNotIn("未保存", self.page.parameter_title.text())
        message = self.messages.get_nowait()["machine"]
        self.assertEqual((1, 321), (message["sn"], message["x_pos_speed"]))
        self.page.device_buttons[5].click()
        self.assertEqual("418", self.page.fields["x_pos_speed"].text())
        self.assertTrue(self.messages.empty())

    def test_refresh_restores_only_unsaved_fields_and_save_clears_draft(self):
        path = self.root / "MachineConfig1.toml"
        self.page.fields["x_pos_speed"].setText("321")
        self.page.device_buttons[5].click()
        config = TomlLoader.load(path)
        config["1"]["y_pos_speed"] = 234
        TomlLoader.save(config, path)
        self.page.device_buttons[1].click()
        self.assertEqual("321", self.page.fields["x_pos_speed"].text())
        self.assertEqual("234", self.page.fields["y_pos_speed"].text())
        self.page.save_button.click()
        self.assertEqual(321, TomlLoader.load(path)["1"]["x_pos_speed"])
        self.page.device_buttons[5].click()
        config["1"]["x_pos_speed"] = 417
        TomlLoader.save(config, path)
        self.page.device_buttons[1].click()
        self.assertEqual("417", self.page.fields["x_pos_speed"].text())

    def test_flat_and_cabinet_drafts_survive_mode_switch_and_denied_save(self):
        self.page.fields["x_pos_speed"].setText("312")
        self._enable("complete_workpiece")
        self.page.fields["x_pos_speed"].setText("214")
        self.page.tabs.setCurrentIndex(1)
        self.page.flat_fields["x_pos_speed"].setText("298")
        with patch("view.pages.authorize", return_value=False):
            self.page.save_button.click()
        self._enable("frame_by_frame")
        self.assertEqual("312", self.page.fields["x_pos_speed"].text())
        self._enable("complete_workpiece")
        self.assertEqual(1, self.page.tabs.currentIndex())
        self.assertEqual("214", self.page.fields["x_pos_speed"].text())
        self.assertEqual("298", self.page.flat_fields["x_pos_speed"].text())
        self.assertTrue(self.messages.empty())

    def test_invalid_input_and_spray_selection_survive_device_switch(self):
        self.page.device_buttons[2].click()
        selector = self.page.spray_selector
        selector.boxes["out_up"].click()
        selector.boxes["in_up"].click()
        self.page.fields["x_pos_speed"].clear()
        self.page.save_button.click()
        self.assertIn("保存失败", self.page.save_result.text())
        self.page.device_buttons[6].click()
        self.assertEqual(["out_up", "out_down"], selector.selected_functions())
        self.page.device_buttons[2].click()
        self.assertEqual("", self.page.fields["x_pos_speed"].text())
        self.assertEqual(["in_up", "out_down"], selector.selected_functions())
        self.assertTrue(self.messages.empty())

    def test_offsets_are_not_silently_replaced_with_defaults_on_save(self):
        path = self.root / "MachineConfig1.toml"
        initial = path.read_bytes()
        for text in ("0", "-10"):
            self.page.fields["out_front_x_offset"].setText(text)
            self.page.save_button.click()
            self.assertIn("外侧前X轴偏移", self.page.save_result.text())
            self.assertIn("正整数", self.page.save_result.text())
            self.assertEqual(text, self.page.fields["out_front_x_offset"].text())
            self.assertEqual(initial, path.read_bytes())
            self.assertTrue(self.messages.empty())
