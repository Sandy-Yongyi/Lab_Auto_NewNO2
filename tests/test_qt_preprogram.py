import os
import shutil
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from control.ControlCenter import ControlCenter
from control.PipelineRuntime import PipelineRuntime
from model.preprogram.ProgramParameters import cabinet_numbers
from model.utils.TomlLoader import TomlLoader


os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


class PreprogramPageTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication

        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.config = root / "model" / "tomls"
        shutil.copytree(Path(__file__).resolve().parents[1] / "model" / "tomls", self.config)
        (self.config / "ModeConfig.toml").write_text("strategy_name = 2\ncomplete_workpiece_motio = 2\nrequire_password = false\n", encoding="utf-8")
        self.cabinets = self.config / "CabinetTypeConfig.toml"
        self.cabinets.write_text("[[cabinet_types]]\ntype = 3\n[[cabinet_types]]\ntype = 7\nenabled = false\n[[cabinet_types]]\ntype = 15\n", encoding="utf-8")

    def window(self, control_type=2):
        from view.main_window import IndustrialMainWindow

        runtime = PipelineRuntime(str(self.config), control_type=control_type, data_path=str(self.config))
        controller = ControlCenter(runtime, runtime.strategy_name)
        window = IndustrialMainWindow(controller)
        self.addCleanup(window.deleteLater)
        window.navigation.setCurrentRow(window.navigation.count() - 1)
        return window

    def test_preprogram_replaces_device_configuration_and_keeps_navigation_in_sync(self):
        window = self.window()
        assert window.preprogram_page is not None
        self.assertIsNone(window.configuration_page)
        self.assertEqual(("realtime", "device_control", "lidar_status", "base_control", "preprogram"), window.route_names())
        pages = (window.realtime_page, window.device_control_page, window.lidar_status_page, window.base_control_page, window.preprogram_page)
        self.assertEqual(len(pages), window.navigation.count())
        self.assertEqual(len(pages), window.workspace.count())
        for row, label in enumerate(("实时控制", "设备控制", "激光状态", "底座控制", "预编程配置")):
            item = window.navigation.item(row)
            assert item is not None
            self.assertEqual(label, item.text())
            window.navigation.setCurrentRow(row)
            self.assertIs(pages[row], window.workspace.currentWidget())
        window.apply_state(window._last_state)
        self.assertTrue(window.realtime_page.start_button.isEnabled())
        self.assertIn("启动预编程喷涂", window.realtime_page.start_button.text())

    def test_automatic_mode_keeps_device_configuration(self):
        (self.config / "ModeConfig.toml").write_text("strategy_name = 2\ncomplete_workpiece_motio = 1\n", encoding="utf-8")
        auto = self.window()
        self.assertEqual(("realtime", "device_control", "configuration", "lidar_status", "base_control"), auto.route_names())
        self.assertIsNone(auto.preprogram_page)
        assert auto.configuration_page is not None
        auto.navigation.setCurrentRow(2)
        self.assertIs(auto.configuration_page, auto.workspace.currentWidget())
        self.assertTrue(auto.configuration_page.fields)
        self.assertTrue(auto.realtime_page.start_button.isEnabled())

    def test_matching_number_reciprocating_speed_and_separate_units_for_each_axis(self):
        from PySide6.QtWidgets import QGridLayout, QLabel

        page = self.window().preprogram_page
        assert page is not None and page.editor is not None
        editor = page.editor
        labels = [label.text() for label in page.findChildren(QLabel)]
        self.assertIn("工件匹配序号", labels)
        self.assertEqual("工件匹配序号", page.program_number.accessibleName())
        self.assertIn("往复速度 (mm/s)", labels)
        self.assertIn("往复速度 (°/s)", labels)
        self.assertEqual("R 往复速度", editor.inputs["speed_r"].accessibleName())
        common = editor.form.widget(0)
        assert common is not None
        grid = common.findChild(QGridLayout)
        assert grid is not None
        for row, prefix in enumerate(editor.parameters.groups, 1):
            unit = "°" if prefix == "r" else "mm"
            for col, key, expected in ((1, "standby_position", unit), (3, "locate_speed", f"{unit}/s")):
                field = grid.itemAtPosition(row, col)
                suffix = grid.itemAtPosition(row, col + 1)
                assert field is not None and suffix is not None
                self.assertIs(editor.common_fields[f"{prefix}_{key}"], field.widget())
                label = suffix.widget()
                assert isinstance(label, QLabel)
                self.assertEqual(expected, label.text())

    def test_all_eight_machine_profiles_round_trip_edits_by_sn_and_enabled_cabinet_id(self):
        window = self.window()
        page = window.preprogram_page
        assert page is not None
        self.assertEqual([3, 15], [page.program_number.itemData(i) for i in range(page.program_number.count())])
        machines = TomlLoader.load(self.config / "MachineConfig2.toml")
        self.assertEqual(8, page.device.count())
        for sn in range(8):
            with self.subTest(sn=sn):
                page.device.setCurrentIndex(page.device.findData(sn))
                editor = page.editor
                assert editor is not None
                machine = machines[str(sn)]
                self.assertEqual(13, editor.sections.count())
                for axis in machine["axis_type"]:
                    if axis != "z":
                        self.assertIn(f"{axis.upper()}_start", editor.inputs)
                        self.assertIn(f"{axis.upper()}_end", editor.inputs)
                self.assertEqual("z" in machine["axis_type"], "z_standby_position" in editor.common_fields)
                self.assertEqual(machine["spray_num"], sum(key.startswith("gun_") for key in editor.buttons))
                editor.sections.setCurrentRow(12)
                editor.buttons["spray_enable"].click()
                editor.buttons[f"gun_{machine['spray_num']}"].click()
                editor.inputs["start"].setText("9100")
                editor.inputs["end"].setText(str(9100 + sn))
                editor.sections.setCurrentRow(0)
                editor.common_fields["x_locate_speed"].setText(str(200 + sn))
                page.save_button.click()
                self.assertEqual("待重启生效", page.status.text(), page.message.text())
        self.assertEqual({}, window.controller.preprogram_snapshot)
        page.program_number.setCurrentIndex(1)
        self.assertEqual("新程序", page.status.text())
        page.save_button.click()
        page.program_number.setCurrentIndex(0)
        assert page.editor is not None
        page.editor.sections.setCurrentRow(12)
        self.assertEqual("9107", page.editor.inputs["end"].text())
        restarted = self.window()
        assert restarted.preprogram_page is not None
        self.assertEqual("启动时已加载", restarted.preprogram_page.status.text())
        startup = restarted.controller.preprogram_snapshot
        for sn in range(8):
            self.assertEqual(200 + sn, startup[sn][3]["common"]["x_locate_speed"])
            self.assertEqual(9100 + sn, startup[sn][3]["steps"][11]["inputs"]["end"])
            self.assertFalse(startup[sn][3]["steps"][0]["buttons"]["spray_enable"])
            self.assertTrue(startup[sn][3]["steps"][11]["buttons"]["spray_enable"])
        self.assertEqual(0, startup[7][15]["steps"][11]["inputs"]["end"])

    def test_invalid_edits_cannot_replace_program_and_focus_returns_to_first_error(self):
        page = self.window().preprogram_page
        assert page is not None
        editor = page.editor
        assert editor is not None
        editor.buttons["track_enable"].click()
        editor.buttons["slow_return_enable"].click()
        self.assertFalse(editor.buttons["track_enable"].isChecked())
        editor.inputs["R2_start"].setText("-100")
        self.assertTrue(page.save_program())
        saved = page.repository.load_program(0, 3)
        self.assertEqual(-100, saved["steps"][0]["inputs"]["R2_start"])
        editor.sections.setCurrentRow(7)
        editor.inputs["R1_end"].setText("-181")
        editor.sections.setCurrentRow(0)
        self.assertFalse(page.save_program())
        self.assertEqual(7, editor.sections.currentRow())
        self.assertIn("R1", page.message.text())
        self.assertEqual("-181", editor.inputs["R1_end"].text())
        editor.inputs["R1_end"].setText("0")
        editor.common_fields["x_locate_speed"].setText("501")
        self.assertFalse(page.save_program())
        self.assertEqual(0, editor.sections.currentRow())
        self.assertEqual(saved, page.repository.load_program(0, 3))

    def test_save_on_switch_uses_original_device_and_outdated_limits_can_be_corrected_after_restart(self):
        from PySide6.QtCore import QTimer
        from PySide6.QtWidgets import QApplication, QMessageBox

        page = self.window().preprogram_page
        assert page is not None and page.editor is not None
        page.editor.inputs["end"].setText("7400")

        def save_changes():
            dialog = QApplication.activeModalWidget()
            assert isinstance(dialog, QMessageBox)
            next(button for button in dialog.buttons() if button.text() == "保存").click()

        QTimer.singleShot(0, save_changes)
        page.device.setCurrentIndex(4)
        self.assertEqual(4, page.device.currentData())
        self.assertIsNone(page.repository.load_program(4, 3))
        saved = page.repository.load_program(0, 3)
        self.assertEqual(7400, saved["steps"][0]["inputs"]["end"])
        saved["common"]["z_standby_position"] = 0
        page.repository.save_program(0, 3, saved)
        reopened = self.window().preprogram_page
        assert reopened is not None and reopened.editor is not None
        self.assertEqual(0, reopened.editor.sections.currentRow())
        self.assertIn("Z 待机位置", reopened.message.text())
        self.assertFalse(reopened.save_program())
        reopened.editor.common_fields["z_standby_position"].setText("104")
        self.assertTrue(reopened.save_program())

    def test_cancel_switch_or_authorization_preserves_draft_and_preview_is_read_only(self):
        window = self.window()
        page = window.preprogram_page
        assert page is not None and page.editor is not None
        page.editor.inputs["end"].setText("7200")
        with patch.object(page, "confirm_changes", return_value=False):
            page.program_number.setCurrentIndex(1)
            page.device.setCurrentIndex(5)
            self.assertFalse(window.close())
        self.assertEqual((0, 3), (page.device.currentData(), page.program_number.currentData()))
        self.assertEqual("7200", page.editor.inputs["end"].text())
        with patch("view.preprogram_page.authorize", return_value=False):
            self.assertFalse(page.save_program())
        self.assertEqual({}, page.repository.load_all())
        self.assertTrue(page.save_program())
        preview = self.window(control_type=3).preprogram_page
        assert preview is not None and preview.editor is not None
        self.assertFalse(preview.editor.form.isEnabled())
        self.assertFalse(preview.save_button.isEnabled())
        self.assertFalse(preview.save_program())
        self.assertEqual("7200", preview.editor.inputs["end"].text())

    def test_empty_or_duplicate_program_numbers_do_not_allow_saving(self):
        self.cabinets.write_text("[[cabinet_types]]\ntype = 4\nenabled = false\n", encoding="utf-8")
        page = self.window().preprogram_page
        assert page is not None
        self.assertFalse(page.save_button.isEnabled())
        self.assertIn("没有启用", page.message.text())
        self.cabinets.write_text("[[cabinet_types]]\ntype = 4\n[[cabinet_types]]\ntype = 4\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "重复"):
            cabinet_numbers(self.config)
