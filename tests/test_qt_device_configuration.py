import os
import queue
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


class DeviceConfigurationTests(unittest.TestCase):
    def test_selecting_device_restores_white_parameter_hint_after_save(self):
        from view import theme
        page = self.make_page()
        with patch("model.utils.MachineConfiguration.save_machine_config_from_ui"):
            page._save_device()
        self.assertIn(theme.GREEN, page.save_result.styleSheet())
        config = {key: int(field.text()) for key, field in page.fields.items()}
        config["type"] = "xn_side"
        with patch("model.utils.MachineConfiguration.load_machine_config_for_ui", return_value=config):
            page.device_buttons[7].click()
        self.assertEqual("参数可直接修改，点击保存才生效", page.save_result.text())
        self.assertIn("#ffffff", page.save_result.styleSheet())

    def test_parameter_inputs_resize_without_horizontal_scroll(self):
        from PySide6.QtCore import Qt
        from PySide6.QtWidgets import QLabel
        from view.pages import DeviceConfigurationPage
        from view.theme import build_industrial_stylesheet
        page = DeviceConfigurationPage(SimpleNamespace(strategy_name="frame_by_frame"))
        page.setStyleSheet(build_industrial_stylesheet())
        self.addCleanup(page.close)
        widths = []
        for width in (800, 1200, 1600):
            page.resize(width, 760)
            page.show()
            self.app.processEvents()
            area = page.tabs.widget(0)
            self.assertEqual(Qt.ScrollBarPolicy.ScrollBarAlwaysOff, area.horizontalScrollBarPolicy())
            self.assertEqual(0, area.horizontalScrollBar().maximum())
            for caption in area.widget().findChildren(QLabel):
                self.assertFalse(caption.wordWrap())
                self.assertGreaterEqual(caption.width(), caption.sizeHint().width())
            for field in page.fields.values():
                self.assertLessEqual(field.geometry().right(), area.viewport().width())
            widths.append(next(iter(page.fields.values())).width())
        self.assertLess(widths[0], widths[1])
        self.assertLess(widths[1], widths[2])
        self.assertEqual("参数可直接修改，点击保存才生效", page.save_result.text())

    def test_strategy_one_buttons_match_control_names_and_read_machineconfig_one(self):
        from view.pages import DeviceConfigurationPage, DeviceControlPage
        from model.utils.MachineConfiguration import _get_toml_path
        from PySide6.QtWidgets import QComboBox
        self.assertEqual('MachineConfig1.toml', Path(_get_toml_path('frame_by_frame')).name)
        page = DeviceConfigurationPage(SimpleNamespace(strategy_name='frame_by_frame'))
        self.assertEqual([], page.findChildren(QComboBox))
        self.assertEqual(list(range(8)), list(page.device_buttons))
        for sn, name in enumerate(DeviceControlPage.DEVICE_NAMES):
            self.assertEqual(name, page.device_buttons[sn].text())
            page.device_buttons[sn].click()
            self.assertEqual(sn, page._loaded_sn)
            self.assertEqual('frame_by_frame', page._loaded_strategy)
            if sn in (3, 7):
                self.assertEqual(
                    ["out_z_front_offset", "out_z_after_offset", "out_front_x_offset", "x_pos_speed",
                     "out_up_y_offset", "out_down_y_offset", "y_recip_speed", "y_pos_speed"],
                    list(page.fields),
                )
            expected = list(page.fields)
            self.assertTrue(expected)
            scroller = page.tabs.widget(0)
            self.assertEqual(len(expected) + 1, scroller.widget().layout().rowCount())
            self.assertIs(page.device_grid.itemAtPosition(sn, 0).widget(), page.device_buttons[sn])
            self.assertTrue(scroller.widgetResizable())
            self.assertEqual(1, sum(b.isChecked() for b in page.device_buttons.values()))
            self.assertEqual(f'{name}设备参数', page.parameter_title.text())
            self.assertIn('background: #0d6174', page.device_buttons[sn].styleSheet())
            self.assertTrue(all(not b.styleSheet() for key, b in page.device_buttons.items() if key != sn))
        with patch('model.utils.MachineConfiguration.save_machine_config_from_ui') as save:
            page._save_device()
        self.assertEqual(7, save.call_args.args[0])
        self.assertEqual('frame_by_frame', save.call_args.kwargs['strategy_name'])

    def test_device_fields_and_tabs_follow_strategy(self):
        from view.MachineConfigSchema import IN_ROTATE_PARAM_KEYS, XN_SIDE_PARAM_KEYS, XN_UPDOWN_PARAM_KEYS, XY_SERVO_PARAM_KEYS
        from view.pages import DeviceConfigurationPage

        strategies = ("frame_by_frame", "complete_workpiece", "continuous_bidirectional")
        for mode, strategy in enumerate(strategies, 1):
            page = DeviceConfigurationPage(SimpleNamespace(strategy_name=strategy))
            self.addCleanup(page.close)
            expected_fields = (IN_ROTATE_PARAM_KEYS, XN_SIDE_PARAM_KEYS[mode], XN_UPDOWN_PARAM_KEYS[mode], XY_SERVO_PARAM_KEYS)
            for sn, fields in enumerate(expected_fields * 2):
                with self.subTest(strategy=strategy, sn=sn):
                    page.device_buttons[sn].click()
                    self.assertEqual(fields, list(page.fields))
                    self.assertTrue(all(field.text().strip() for field in page.fields.values()))
                    tabs = [page.tabs.tabText(i) for i in range(page.tabs.count())]
                    if mode == 2 and sn in (1, 5):
                        self.assertEqual(["柜体参数", "平板参数"], tabs)
                        self.assertEqual(XN_SIDE_PARAM_KEYS["2.flat"], list(page.flat_fields))
                    else:
                        self.assertEqual(["参数"], tabs)
                        self.assertFalse(page.flat_fields)

    def test_frame_side_motion_fields_save_independently_for_both_devices(self):
        from model.utils.TomlLoader import TomlLoader
        from view.pages import DeviceConfigurationPage

        values = {"tracking": 1, "y_move_min": 0, "y_move_max": 400, "outside_total_cycles": 2, "front_status_offset": 0, "after_status_offset": 120}
        with tempfile.TemporaryDirectory() as directory:
            for name in ("MachineConfig1.toml", "SprayConfig.toml"):
                (Path(directory) / name).write_bytes((Path("model/tomls") / name).read_bytes())
            controller = SimpleNamespace(strategy_name="frame_by_frame", config_dir=directory, control_queue=queue.Queue())
            page = DeviceConfigurationPage(controller)
            self.addCleanup(page.close)
            for sn in (1, 5):
                page.device_buttons[sn].click()
                for key, value in values.items():
                    page.fields[key].setText(str(value))
                page._save_device()
                saved = TomlLoader.load(str(Path(directory) / "MachineConfig1.toml"))[str(sn)]
                update = controller.control_queue.get_nowait()["machine"]
                self.assertEqual(sn, update["sn"])
                for key, value in values.items():
                    self.assertEqual(value, saved[key])
                    self.assertEqual(value, update[key])

    def test_top_bottom_functions_require_exactly_two_in_height_order(self):
        from itertools import combinations
        from model.utils.MachineConfigUtil import resolve_spray_functions

        for low, high in combinations(("out_down", "in_down", "in_up", "out_up"), 2):
            self.assertEqual((low, high), resolve_spray_functions([high, low]))
            self.assertEqual((low, high), resolve_spray_functions([low, high]))
        for invalid in (None, "out_up", [], ["in_up"], ["in_up", "in_up"], ["in_up", "other"], ["out_up", "out_down", "in_up"]):
            with self.subTest(value=invalid), self.assertRaises(ValueError):
                resolve_spray_functions(invalid)

    def test_top_bottom_selector_keeps_two_options_and_supports_cancel_and_read_only(self):
        from model.telemetry.UiState import UiState
        from view.pages import DeviceConfigurationPage

        page = DeviceConfigurationPage(SimpleNamespace(strategy_name="frame_by_frame"))
        self.addCleanup(page.close)
        selector = page.spray_selector
        self.assertTrue(selector.isHidden())
        page.device_buttons[2].click()
        self.assertFalse(selector.isHidden())
        self.assertEqual(["外顶", "内顶", "内底", "外底"], [box.text() for box in selector.boxes.values()])
        self.assertNotIn("in_z_front_offset", page.fields)
        self.assertNotIn("in_z_after_offset", page.fields)
        self.assertNotIn("z_back_speed", page.fields)
        selector.boxes["in_up"].click()
        self.assertEqual(["out_up", "out_down"], selector.selected_functions())
        selector.boxes["out_up"].click()
        self.assertEqual(2, sum(box.isChecked() for box in selector.boxes.values()))
        with patch("model.utils.MachineConfiguration.save_machine_config_from_ui") as save:
            page._save_device()
            save.assert_not_called()
        selector.boxes["out_up"].click()
        self.assertEqual(["out_up", "out_down"], selector.selected_functions())
        page.apply_state(UiState(strategy_name="frame_by_frame", stopping=True))
        self.assertFalse(selector.isEnabled())
        page.apply_state(UiState.empty("frame_by_frame"))
        self.assertTrue(selector.isEnabled())
        page.controller.preview_mode = True
        page.device_buttons[6].click()
        self.assertFalse(selector.isEnabled())
        page.device_buttons[1].click()
        self.assertTrue(selector.isHidden())

    def test_top_bottom_selection_saves_per_device_and_strategy_and_updates_runtime(self):
        from control.PlcCommunicationProcess import PlcCommunicationProcess
        from model.utils.MachineConfigUtil import MACHINE_CONFIG_FILE_BY_STRATEGY
        from model.utils.TomlLoader import TomlLoader
        from view.pages import DeviceConfigurationPage

        with tempfile.TemporaryDirectory() as directory:
            for name in (*MACHINE_CONFIG_FILE_BY_STRATEGY.values(), "SprayConfig.toml"):
                (Path(directory) / name).write_bytes((Path("model/tomls") / name).read_bytes())
            for strategy, name in MACHINE_CONFIG_FILE_BY_STRATEGY.items():
                with self.subTest(strategy=strategy):
                    path = str(Path(directory) / name)
                    controller = SimpleNamespace(strategy_name=strategy, config_dir=directory, control_queue=queue.Queue())
                    proc = PlcCommunicationProcess(None, None, controller.control_queue, strategy_name=strategy, config_dir=directory)
                    proc.machine_config = TomlLoader.load(path)
                    proc._initialize_device_runtime_state(return_to_safe=False)
                    page = DeviceConfigurationPage(controller)
                    self.addCleanup(page.close)
                    selector = page.spray_selector
                    for sn, old, new, expected in ((2, "out_up", "in_up", ["in_up", "out_down"]), (6, "out_down", "in_down", ["out_up", "in_down"])):
                        page.device_buttons[sn].click()
                        self.assertEqual(["out_up", "out_down"], selector.selected_functions())
                        selector.boxes[old].click()
                        selector.boxes[new].click()
                        self.assertEqual(expected, selector.selected_functions())
                        self.assertEqual(["out_up", "out_down"], proc.runtime_machine_config[sn]["spray_functions"])
                        self.assertTrue(controller.control_queue.empty())
                        page._save_device()
                        self.assertEqual(expected, TomlLoader.load(path)[str(sn)]["spray_functions"])
                        proc._update_enable_value()
                        self.assertEqual(expected, proc.runtime_machine_config[sn]["spray_functions"])
                    page.device_buttons[2].click()
                    self.assertEqual(["in_up", "out_down"], selector.selected_functions())

    def test_invalid_top_bottom_selection_cannot_overwrite_saved_or_running_config(self):
        from control.PlcCommunicationProcess import PlcCommunicationProcess
        from model.utils.MachineConfiguration import save_machine_config_from_ui

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "MachineConfig1.toml"
            path.write_bytes(Path("model/tomls/MachineConfig1.toml").read_bytes())
            original = path.read_bytes()
            invalid = {"spray_functions": ["out_down", "out_down"], "x_pos_speed": 80}
            proc = PlcCommunicationProcess(None, None, queue.Queue(), config_dir=directory)
            with self.assertRaises(ValueError):
                save_machine_config_from_ui(2, invalid, proc.control_queue, config_dir=directory)
            self.assertEqual(original, path.read_bytes())
            self.assertTrue(proc.control_queue.empty())
            with self.assertRaises(ValueError):
                proc._handle_config_update(2, invalid)
            self.assertEqual({}, proc.machine_config)
            self.assertEqual({}, proc.runtime_machine_config)

    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication([])

    def make_page(self, preview=False, password_required=False):
        from view.pages import DeviceConfigurationPage
        from view.MachineConfigSchema import PARAM_LABELS
        controller = SimpleNamespace(strategy_name="complete_workpiece", preview_mode=preview, is_password_required=lambda: password_required)
        config = {**dict.fromkeys(PARAM_LABELS, 100), "type": "xn_side", "spray_num": 6, "install_orietation": "left",
                  "x_pos_speed": 300, "out_front_x_offset": 100,
                  "flat": {"x_pos_speed": 200, "z_spray_position": 500}}
        with patch("model.utils.MachineConfiguration.list_machine_devices", return_value=[(1, "xn_side"), (7, "xn_side")]), \
                patch("model.utils.MachineConfiguration.load_machine_config_for_ui", return_value=config):
            return DeviceConfigurationPage(controller)

    def test_flat_changes_and_real_device_sn_are_in_save_payload(self):
        page = self.make_page()
        self.assertNotIn("install_orietation", page.fields)
        self.assertNotIn("spray_num", page.fields)
        page.fields["x_pos_speed"].setText("320")
        page.flat_fields["x_pos_speed"].setText("240")
        with patch("model.utils.MachineConfiguration.save_machine_config_from_ui") as save:
            page._save_device()
        self.assertEqual(1, save.call_args.args[0])
        self.assertEqual(320, save.call_args.args[1]["x_pos_speed"])
        self.assertEqual(240, save.call_args.args[1]["flat"]["x_pos_speed"])
        self.assertEqual("100", page.flat_fields["out_front_x_offset"].text())

    def test_preview_blocks_direct_save_calls_and_keeps_readonly_message(self):
        page = self.make_page(preview=True)
        with patch("model.utils.MachineConfiguration.save_machine_config_from_ui") as save:
            page._save_device()
        save.assert_not_called()
        self.assertFalse(page.save_button.isEnabled())
        self.assertIn("只读", page.save_result.text())

    def test_both_tabs_persist_to_toml_and_notify_same_device(self):
        from model.utils.TomlLoader import TomlLoader
        page = self.make_page()
        page.fields["x_pos_speed"].setText("320")
        page.flat_fields["x_pos_speed"].setText("240")
        page.controller.control_queue = queue.Queue()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "MachineConfig.toml"
            path.write_text('[1]\ntype = "xn_side"\nx_pos_speed = 300\n[1.flat]\nx_pos_speed = 200\nz_spray_position = 430\nin_z_front_offset = 230\n', encoding="utf-8")
            with patch("model.utils.MachineConfiguration._get_toml_path", return_value=str(path)), \
                    patch("model.utils.MachineConfiguration._get_param_range_rules", return_value={}):
                page._save_device()
            saved = TomlLoader.load(str(path))["1"]
        self.assertEqual(320, saved["x_pos_speed"])
        self.assertEqual(240, saved["flat"]["x_pos_speed"])
        message = page.controller.control_queue.get_nowait()["machine"]
        self.assertEqual(1, message["sn"])
        self.assertEqual(240, message["flat"]["x_pos_speed"])
        self.assertEqual(430, saved["flat"]["z_spray_position"])
        self.assertEqual(230, saved["flat"]["in_z_front_offset"])
        self.assertEqual(saved["flat"], message["flat"])

    def test_device_list_uses_sn_from_toml_not_combobox_index(self):
        from model.utils.MachineConfiguration import list_machine_devices
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "MachineConfig.toml"
            path.write_text('[7]\ntype = "xn_side"\n[1]\ntype = "out_lift"\n', encoding="utf-8")
            with patch("model.utils.MachineConfiguration._get_toml_path", return_value=str(path)):
                devices = list_machine_devices("frame_by_frame")
        self.assertEqual([(1, "out_lift"), (7, "xn_side")], devices)

    def test_reload_recovers_device_list_after_configuration_is_repaired(self):
        from view.pages import DeviceConfigurationPage
        controller = SimpleNamespace(strategy_name="frame_by_frame")
        with patch("model.utils.MachineConfiguration.list_machine_devices", side_effect=ValueError("duplicate key")):
            page = DeviceConfigurationPage(controller)
        self.assertEqual({}, page.device_buttons)
        self.assertFalse(page.save_button.isEnabled())

        config = {"type": "H2D_XYservo", "out_z_front_offset": 150, "out_z_after_offset": 200}
        with patch("model.utils.MachineConfiguration.list_machine_devices", return_value=[(9, "H2D_XYservo")]), \
                patch("model.utils.MachineConfiguration.load_machine_config_for_ui", return_value=config):
            page._reload_devices()
        self.assertEqual(9, page.selected_device_sn)
        self.assertEqual("150", page.fields["out_z_front_offset"].text())
        self.assertTrue(page.save_button.isEnabled())

    def test_protected_configuration_authorizes_only_on_save(self):
        with patch("view.pages.authorize") as auth:
            page = self.make_page(password_required=True)
            page.fields["x_pos_speed"].setText("350")
            auth.assert_not_called()
        self.assertFalse(page.fields["x_pos_speed"].isReadOnly())
        self.assertTrue(page.save_button.isEnabled())
        self.assertFalse(hasattr(page, "edit_button"))
        self.assertFalse(hasattr(page, "reload_button"))
        self.assertEqual("柜体参数", page.tabs.tabText(0))
        with patch("model.utils.MachineConfiguration.save_machine_config_from_ui") as save, \
                patch("view.pages.authorize", return_value=False) as auth:
            page.save_button.click()
            auth.assert_called_once()
            save.assert_not_called()
        self.assertEqual("350", page.fields["x_pos_speed"].text())
        with patch("model.utils.MachineConfiguration.save_machine_config_from_ui") as save, \
                patch("view.pages.authorize", return_value=True):
            page.save_button.click()
            self.assertEqual(350, save.call_args.args[1]["x_pos_speed"])

    def test_shutdown_during_save_authorization_does_not_save(self):
        from model.telemetry.UiState import UiState
        page = self.make_page(password_required=True)

        def shutdown_during_prompt(*_):
            page.apply_state(UiState(strategy_name="complete_workpiece", stopping=True))
            return True
        with patch("view.pages.authorize", side_effect=shutdown_during_prompt), \
                patch("model.utils.MachineConfiguration.save_machine_config_from_ui") as save:
            page._save_device()
            save.assert_not_called()
        self.assertTrue(page.fields["x_pos_speed"].isReadOnly())
        page.apply_state(UiState.empty("complete_workpiece"))
        self.assertFalse(page.fields["x_pos_speed"].isReadOnly())

    def test_unprotected_configuration_is_editable_again_after_stop(self):
        from model.telemetry.UiState import UiState
        page = self.make_page()
        page.apply_state(UiState(strategy_name="complete_workpiece", stopping=True))
        self.assertTrue(page.fields["x_pos_speed"].isReadOnly())
        page.apply_state(UiState.empty("complete_workpiece"))
        self.assertFalse(page.fields["x_pos_speed"].isReadOnly())
