import os
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from model.telemetry.UiState import BaseState, UiState
from model.utils.MachineConfigUtil import get_machine_config_path
from model.utils.TomlLoader import TomlLoader

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


class BaseControlPageTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication

        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        from view.base_control_page import BaseControlPage

        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.controller = SimpleNamespace(config_dir=directory.name, strategy_name="frame_by_frame", move_bases=Mock(return_value=1))
        self.config = TomlLoader.load(get_machine_config_path("model/tomls", self.controller.strategy_name))
        self._write_config()
        self.page = BaseControlPage(self.controller)
        self.addCleanup(self.page.close)
        self.base = BaseState(positions=((0, 0), (0, 0), (0, 0)), adjusting=True, mode_request_id=1, stage="ready")
        self.state = UiState("frame_by_frame", running=True, base=self.base)

    def _write_config(self, start=0):
        import tomlkit

        for sn in (0, 1, 2, 4, 5, 6):
            device = self.config[str(sn)]
            device["safe_pos"][0] = start
            device["max_limit_pos"][0] = 5000 - start if sn in (2, 6) else 0
            device["z_position"] = 2000 + 500 * (sn % 4)
        path = get_machine_config_path(self.controller.config_dir, self.controller.strategy_name)
        Path(path).write_text(tomlkit.dumps(self.config), encoding="utf-8")

    def _feedback(self, **changes):
        self.page.apply_state(replace(self.state, base=replace(self.base, **changes)))

    def _readings(self, side, device):
        return tuple(label.text() for label in self.page.diagram.sides[side].readings[device])

    def _visible_markers(self, markers: tuple[int | None, ...]) -> tuple[int, int, int]:
        inner, side, top = markers
        if inner is None or side is None or top is None:
            self.fail(f"Expected all three Z markers to be visible, got {markers}")
        return inner, side, top

    def test_adjustment_off_only_shows_positions_and_sent_speeds(self):
        page = self.page
        self._feedback(adjusting=False, stage="idle", positions=((0, 100), (100, 200), (300, 800)), speeds=((0, 30), (60, 90), (0, None)))
        self.assertIn("设备底座调整", page.status.text())
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertTrue(all(not editor.isEnabled() and not editor.text() for editor in page.inputs))
        self.assertEqual(("800", "3800", "4200"), self._readings(1, 2))
        left, right = page.diagram.sides
        self.assertIn("下发速度", left.speeds[0].accessibleName())
        self.assertIn("发送至 PLC", right.speeds[0].toolTip())
        self.assertEqual("0 mm/s", left.speeds[0].text())
        self.assertEqual("90 mm/s", right.speeds[1].text())
        self.assertEqual("—", right.speeds[2].text())
        self._feedback(adjusting=False, stage="idle", positions=((None, 0), (0, 0), (0, 0)), speeds=((130, 0), (0, 0), (0, 0)))
        self.assertEqual("130 mm/s", left.speeds[0].text())
        with patch("view.base_control_page.authorize") as authorize:
            page._confirm()
            authorize.assert_not_called()
        self.controller.move_bases.assert_not_called()

    def test_close_request_blocks_confirmation_before_feedback_on_page_switch(self):
        self._feedback()
        self.page.inputs[2].setText("1200")
        self.assertTrue(self.page.confirm_button.isEnabled())
        self.controller.base_mode_pending = True
        self.page.show()
        self.app.processEvents()
        self.assertFalse(self.page.confirm_button.isEnabled())
        self.assertFalse(self.page.inputs[2].isEnabled())
        self.assertIn("等待 PLC", self.page.status.text())
        self.page.confirm_button.click()
        self.controller.move_bases.assert_not_called()

    def test_preparation_and_point_cloud_block_z_without_losing_drafts(self):
        page = self.page
        self._feedback(stage="preparing")
        page.inputs[2].setText("1000")
        self.assertIn("X 轴", page.status.text())
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertFalse(page.stop_button.isHidden())
        self._feedback(ready_error="点云队列中有工件")
        self.assertIn("点云", page.status.text())
        self.assertFalse(page.confirm_button.isEnabled())
        self._feedback()
        self.assertEqual("1000", page.inputs[2].text())
        self.assertTrue(page.confirm_button.isEnabled())
        self.controller.move_bases.assert_not_called()

    def test_closing_mode_clears_pending_move_and_reopening_requires_new_confirmation(self):
        page = self.page
        self._feedback()
        page.inputs[2].setText("1000")
        with patch("view.base_control_page.authorize", return_value=True):
            page.confirm_button.click()
        self.assertTrue(page._timeout.isActive())
        self._feedback(adjusting=False, mode_request_id=2, stage="idle")
        self.assertFalse(page._timeout.isActive())
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertFalse(page.inputs[2].isEnabled())
        self._feedback(mode_request_id=3)
        self.assertEqual("0", page.inputs[2].text())
        self.assertFalse(page.confirm_button.isEnabled())
        page.inputs[2].setText("900")
        self.assertTrue(page.confirm_button.isEnabled())
        self.controller.move_bases.assert_called_once()

    def test_blocked_preparation_reports_cause_and_requires_reopening(self):
        page = self.page
        self._feedback(stage="preparing")
        page.inputs[2].setText("1000")
        self._feedback(stage="blocked", message="底座准备中止，点云队列中有工件。请重新开启设备底座调整。")
        self.assertFalse(page.inputs[2].isEnabled())
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertIn("有工件", page.status.text())
        self._feedback(mode_request_id=3)
        self.assertTrue(page.inputs[2].isEnabled())
        self.assertEqual("0", page.inputs[2].text())
        self.controller.move_bases.assert_not_called()

    def test_reentering_adjustment_during_authorization_cancels_even_identical_targets(self):
        page = self.page
        self._feedback()
        page.inputs[2].setText("1000")

        def reenter(*_):
            self._feedback(mode_request_id=3)
            page.inputs[2].setText("1000")
            return True

        with patch("view.base_control_page.authorize", side_effect=reenter):
            page.confirm_button.click()
        self.controller.move_bases.assert_not_called()

    def test_tab_moves_across_z_targets_from_left_to_right(self):
        from PySide6.QtCore import Qt
        from PySide6.QtTest import QTest

        self._feedback()
        self.page.show()
        self.app.processEvents()
        editors = [self.page.inputs[i] for i in (2, 1, 0, 5, 4, 3)]
        editors[0].setText("1000")
        editors[0].setFocus()
        for first, second in zip(editors, [*editors[1:], self.page.confirm_button]):
            QTest.keyClick(first, Qt.Key.Key_Tab)
            self.assertTrue(second.hasFocus())

    def test_two_shared_rails_follow_each_side_independently_with_laser_on_right(self):
        page = self.page
        page.resize(910, 670)
        page.show()
        self.app.processEvents()
        left, right = page.diagram.sides
        self.assertLess(left.geometry().bottom(), right.geometry().top())
        self.assertEqual(left.laser_x, right.laser_x)
        self.assertEqual((None,) * 3, left.marker_x)
        self._feedback()
        initial = self._visible_markers(left.marker_x)
        self.assertEqual(initial, right.marker_x)
        self.assertLess(initial[2], initial[1])
        self.assertLess(initial[1], initial[0])
        self.assertLess(initial[0], left.laser_x)
        self.assertEqual(("0", "3000", "5000"), self._readings(0, 2))
        self.assertEqual(("0", "2500", "0"), self._readings(1, 1))
        for editor, value in zip(page.inputs, ("1000", "1600", "3500", "300", "800", "2600")):
            editor.setText(value)
        self.assertEqual(initial, left.marker_x)
        self.assertEqual(initial, right.marker_x)
        self.assertLess(page.inputs[2].x(), page.inputs[1].x())
        self.assertLess(page.inputs[1].x(), page.inputs[0].x())
        with patch("view.base_control_page.authorize", return_value=True):
            page.confirm_button.click()
        targets = ((1000, 300), (1600, 800), (3500, 2600))
        self.controller.move_bases.assert_called_once_with(targets)
        self.assertEqual(initial, left.marker_x)
        self._feedback(request_id=1, stage="moving", positions=((0, 0), (0, 0), (2700, 2100)), targets=targets, speeds=((0, 0), (0, 0), (100, 85)))
        left_top = self._visible_markers(left.marker_x)[2]
        right_top = self._visible_markers(right.marker_x)[2]
        self.assertLess(left_top, right_top)
        self.assertLess(right_top, initial[2])
        self.assertEqual(initial[:2], left.marker_x[:2])
        self.assertEqual(initial[:2], right.marker_x[:2])
        self.assertEqual(("2700", "5700", "2300"), self._readings(0, 2))
        self.assertEqual(("2100", "5100", "2900"), self._readings(1, 2))
        self.assertEqual(("0", "2500", "2700"), self._readings(0, 1))
        self.assertEqual(("0", "2500", "2100"), self._readings(1, 1))
        self.assertEqual((3000, 4100, 6500), left.targets)
        self.assertEqual((2300, 3300, 5600), right.targets)
        self.assertEqual("100 mm/s", left.speeds[2].text())
        self.assertEqual("85 mm/s", right.speeds[2].text())
        self._feedback(positions=((None, 0), (0, 0), (0, 0)))
        self.assertIsNone(left.marker_x[0])
        self.assertEqual(initial, right.marker_x)
        self.assertEqual(("—",) * 3, self._readings(0, 0))
        page.apply_state(UiState.empty(self.state.strategy_name))
        self.assertEqual((None,) * 3, right.marker_x)
        self.assertEqual((), left.targets)
        self.assertEqual("—", right.speeds[2].text())

    def test_speed_updates_without_position_change_or_overwriting_draft(self):
        left, right = self.page.diagram.sides
        self._feedback(speeds=((0, 0), (0, 0), (0, 0)))
        self.assertEqual("0 mm/s", right.speeds[1].text())
        right.inputs[2].setText("2560")
        self._feedback(speeds=((0, 0), (32, -47), (0, None)))
        self.assertEqual("32 mm/s", left.speeds[1].text())
        self.assertEqual("-47 mm/s", right.speeds[1].text())
        self.assertEqual("—", right.speeds[2].text())
        self.assertEqual("2560", right.inputs[2].text())
        self.assertEqual("0", left.inputs[2].text())
        self.controller.move_bases.assert_not_called()

    def test_saved_targets_load_without_a_timeout_control_or_override(self):
        from PySide6.QtWidgets import QLabel, QSpinBox
        from model.motionplan.BasePositionConfig import save_base_positions

        path = get_machine_config_path(self.controller.config_dir, self.controller.strategy_name)
        targets = ((100, 50), (200, 150), (3100, 2250))
        save_base_positions(path, self.config, targets)
        self._feedback(positions=targets)
        self.assertEqual(["100", "200", "3100", "50", "150", "2250"], [editor.text() for editor in self.page.inputs])
        self.assertFalse(self.page.findChildren(QSpinBox))
        self.assertFalse(any("每组超时" in label.text() for label in self.page.findChildren(QLabel)))
        self.assertFalse(self.page.confirm_button.isEnabled())
        self.page.inputs[5].setText("2400")
        with patch("view.base_control_page.authorize", return_value=True):
            self.page.confirm_button.click()
        self.controller.move_bases.assert_called_once_with(((100, 50), (200, 150), (3100, 2400)))

    def test_available_travel_uses_same_side_feedback_even_before_saving(self):
        self._feedback(positions=((0, 500), (1000, 500), (3000, 5000)))
        self.assertEqual(("1000", "2000", "2000"), tuple(self._readings(0, group)[2] for group in range(3)))
        self.assertEqual(("0", "4500", "0"), tuple(self._readings(1, group)[2] for group in range(3)))
        self._feedback(positions=((0, 500), (None, 500), (3000, None)))
        self.assertEqual(("0", "2000", "—"), self._readings(0, 0))
        self.assertEqual(("—", "—", "2000"), tuple(self._readings(0, group)[2] for group in range(3)))
        self.assertEqual(("0", "—", "—"), tuple(self._readings(1, group)[2] for group in range(3)))
        self.assertFalse(self.page.confirm_button.isEnabled())

    def test_rail_endpoints_and_labels_stay_aligned_on_resize(self):
        self.page.show()
        for width in (760, 910, 1400):
            self.page.resize(width, 690)
            self.app.processEvents()
            for z in (0, 2500, 5000):
                self._feedback(positions=((z, z),) * 3)
                for side in self.page.diagram.sides:
                    top = self._visible_markers(side.marker_x)[2]
                    self.assertGreaterEqual(top, side.start_x)
                    self.assertEqual(side.start_x == top, z == 5000)
                    self.assertLess(side.names[2].geometry().right(), side.names[1].x())
                    self.assertLess(side.names[1].geometry().right(), side.names[0].x())
                    for editor, labels, speed in zip(side.inputs, side.readings, side.speeds):
                        self.assertGreater(editor.y(), labels[0].geometry().bottom())
                        self.assertLess(editor.geometry().bottom(), labels[1].y())
                        self.assertLess(labels[1].geometry().bottom(), labels[2].y())
                        self.assertEqual(labels[0].geometry().center().x(), editor.geometry().center().x())
                        self.assertEqual(labels[0].width(), editor.width())
                        self.assertLess(editor.geometry().right(), speed.x())
                        self.assertTrue(side.rect().contains(speed.geometry()))
                    for i in (1, 2):
                        self.assertLess(side.speeds[i].geometry().right(), side.inputs[i - 1].x())
                    for name, labels in zip(side.names, side.readings):
                        for label in labels:
                            self.assertTrue(side.rect().contains(label.geometry()))
                            self.assertAlmostEqual(name.geometry().center().x(), label.geometry().center().x(), delta=1)

    def test_edit_is_a_preview_until_authorized_confirmation_and_feedback(self):
        page = self.page
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertIn("请先启动", page.status.text())
        page.apply_state(self.state)
        page.resize(910, 670)
        page.show()
        self.app.processEvents()
        for editor, value in zip(page.inputs, ("1000", "1000", "1000", "200", "600", "1500")):
            editor.setText(value)
        self.assertIn("左 1000 / 1000 / 1000", page.preview_hint.text())
        self.assertIn("右 1500 / 600 / 200", page.preview_hint.text())
        self.assertEqual(("0", "2000", "0"), self._readings(0, 0))
        self.assertEqual((), page.diagram.targets)
        self.assertEqual(self.base.positions, page.diagram.positions)
        with patch("view.base_control_page.authorize", return_value=False):
            page.confirm_button.click()
        self.controller.move_bases.assert_not_called()
        with patch("view.base_control_page.authorize", return_value=True):
            page.confirm_button.click()
            page.apply_state(self.state)
            page.confirm_button.click()
        targets = ((1000, 200), (1000, 600), (1000, 1500))
        self.controller.move_bases.assert_called_once_with(targets)
        self.assertFalse(page.confirm_button.isEnabled())
        positions = ((0, 0), (0, 0), (800, 900))
        self._feedback(request_id=1, stage="moving", positions=positions, targets=targets, message="顶底云雀移动中")
        self.app.processEvents()
        self.assertEqual(positions, page.diagram.positions)
        self.assertEqual(targets, page.diagram.targets)
        self.assertEqual(["1000", "1000", "1000", "200", "600", "1500"], [editor.text() for editor in page.inputs])
        self.assertEqual(("800", "3800", "4200"), self._readings(0, 2))
        self.assertEqual(("900", "3900", "4100"), self._readings(1, 2))
        self.assertIn("顶底云雀移动中", page.status.text())
        self.assertFalse(page.confirm_button.isEnabled())
        self._feedback(request_id=1, stage="moving", positions=targets, targets=targets)
        self._feedback(request_id=1, stage="completed", adjusting=False, positions=targets, targets=targets, message="底座调整完成，必须重启软件，请安全停止后重新启动自动喷涂。")
        self.assertEqual(("1000", "3000", "0"), self._readings(0, 0))
        self.assertEqual(("1000", "4000", "4000"), self._readings(0, 2))
        self.assertIn("重新启动", page.status.text())
        self.assertIn("必须重启软件", page.status.text())
        self.assertIn("下次启动时重新读取", page.hint.text())
        self.assertFalse(page.stop_button.isHidden())
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertFalse(any(editor.isEnabled() for editor in page.inputs))

    def test_invalid_order_rejects_both_sides_before_authorization_and_can_be_corrected(self):
        page = self.page
        positions = ((1000, 0), (1000, 0), (1000, 0))
        self._feedback(positions=positions)
        invalid = ("0", "2000", "200", "100", "300", "500")
        for editor, value in zip(page.inputs, invalid):
            editor.setText(value)
        self.assertIn("左 200 / 2000 / 0", page.preview_hint.text())
        with patch("view.base_control_page.authorize", return_value=True) as authorize:
            self.assertTrue(page.confirm_button.isEnabled())
            page.confirm_button.click()
            self._feedback(positions=positions)
            self.assertIn("左侧目标 Z 不符合", page.status.text())
            self.assertIn("侧面云雀 2000", page.status.text())
            self.assertIn("顶底云雀 200", page.status.text())
            self.assertNotIn("重启", page.status.text())
            self.assertEqual(invalid, tuple(editor.text() for editor in page.inputs))
            self.assertEqual(positions, page.diagram.positions)
            self.assertEqual((), page.diagram.targets)
            self.assertFalse(page._timeout.isActive())
            self.assertTrue(all(editor.isEnabled() for editor in page.inputs))
            authorize.assert_not_called()
            self.controller.move_bases.assert_not_called()
            page.inputs[2].setText("3000")
            self.assertNotIn("不符合", page.status.text())
            page.confirm_button.click()
            authorize.assert_called_once()
        self.controller.move_bases.assert_called_once_with(((0, 100), (2000, 300), (3000, 500)))

    def test_retraction_of_both_rails_is_authorized_and_sent_as_one_request(self):
        page = self.page
        self._feedback(positions=((200, 492), (1000, 2000), (2792, 3492)))
        for editor, value in zip(page.inputs, ("100", "200", "500", "0", "100", "200")):
            editor.setText(value)
        with patch("view.base_control_page.authorize", return_value=True) as authorize:
            page.confirm_button.click()
            authorize.assert_called_once()
        self.controller.move_bases.assert_called_once_with(((100, 0), (200, 100), (500, 200)))
        self.assertTrue(page._timeout.isActive())

    def test_right_rail_order_and_incompatible_directions_rejected_before_any_command(self):
        page = self.page
        self._feedback(positions=((0, 500), (0, 900), (0, 1500)))
        for editor, value in zip(page.inputs, ("0", "1000", "2000", "600", "200", "1500")):
            editor.setText(value)
        with patch("view.base_control_page.authorize") as authorize:
            page.confirm_button.click()
            self.assertIn("右侧目标 Z 不符合", page.status.text())
            self.assertIn("内翻转 600", page.status.text())
            page.inputs[3].setText("0")
            page.confirm_button.click()
            self.assertIn("右侧需先移动内翻转", page.status.text())
            self.assertIn("左侧需先移动顶底云雀", page.status.text())
            authorize.assert_not_called()
        self.controller.move_bases.assert_not_called()

    def test_position_change_during_authorization_rechecks_path(self):
        self._feedback()
        self.page.inputs[2].setText("2000")
        self.page.inputs[4].setText("1000")
        self.page.inputs[5].setText("2000")

        def changed(*_):
            self._feedback(positions=((100, 0), (100, 0), (200, 0)))
            return True

        with patch("view.base_control_page.authorize", side_effect=changed):
            self.page.confirm_button.click()
        self.assertIn("左侧需先移动内翻转", self.page.status.text())
        self.assertIn("右侧需先移动顶底云雀", self.page.status.text())
        self.controller.move_bases.assert_not_called()

    def test_unchanged_settings_use_the_reported_position_tolerance(self):
        self._write_config(start=100)
        positions = ((95, 100), (100, 101), (102, 105))
        self._feedback(positions=positions, position_tolerance=5)
        self.assertEqual("底座已在目标公差内，配置一致，无需调整", self.page.status.text())
        self.assertFalse(self.page.confirm_button.isEnabled())
        self._feedback(positions=positions, position_tolerance=4.5)
        self.assertTrue(self.page.confirm_button.isEnabled())
        self._feedback(positions=(*positions[:2], (102, None)), position_tolerance=5)
        self.assertIn("等待左右底座位置反馈", self.page.status.text())
        self.assertFalse(self.page.confirm_button.isEnabled())
        self._feedback(positions=positions, position_tolerance=5)
        self.page.inputs[2].setText("101")
        self.assertTrue(self.page.confirm_button.isEnabled())
        self.controller.move_bases.assert_not_called()

    def test_invalid_targets_interlocks_and_lost_feedback_block_submission(self):
        page = self.page
        self._feedback()
        self.assertIn("无需调整", page.status.text())
        self.assertFalse(page.confirm_button.isEnabled())
        page.inputs[2].setText("500")
        self.assertTrue(page.confirm_button.isEnabled())
        self._feedback(ready_error="左侧二维 X 轴未回安全位")
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertIn("未回安全位", page.status.text())
        self._feedback(positions=((None, 0), (0, 0), (0, 0)))
        self.assertEqual(("—",) * 3, self._readings(0, 0))
        self.assertFalse(page.confirm_button.isEnabled())
        self._feedback()
        for editor in (page.inputs[1], page.inputs[4]):
            for text in ("", "-1", "12.5", "5001"):
                editor.setText(text)
                self.assertFalse(page.confirm_button.isEnabled())
            editor.setText("0")
            self.assertTrue(page.confirm_button.isEnabled())
        self.controller.move_bases.assert_not_called()

    def test_rejected_request_is_editable_but_failure_locks_until_restart(self):
        page = self.page
        self._feedback()
        page.inputs[2].setText("800")
        self.controller.move_bases.side_effect = RuntimeError("PLC 未连接")
        page.confirm_button.click()
        self.assertIn("PLC 未连接", page.status.text())
        self.controller.move_bases.side_effect = None
        page.confirm_button.click()
        self._feedback(request_id=1, stage="rejected", message="有工件")
        self.assertTrue(page.confirm_button.isEnabled())
        self.assertIn("有工件", page.status.text())
        self._feedback(request_id=2, stage="failed", adjusting=False, message="调整中断，请核对实际位置和配置，安全停止后重新启动软件。")
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertIn("调整中断", page.status.text())
        self.assertIn("重新启动软件", page.status.text())
        self._write_config(start=1000)
        page.apply_state(UiState.empty(self.state.strategy_name))
        self._feedback(positions=((1000, 1000),) * 3)
        self.assertEqual(["1000"] * 6, [editor.text() for editor in page.inputs])
        self.assertEqual(("1000", "3000", "0"), self._readings(0, 0))
        self.assertTrue(page.inputs[0].isEnabled())

    def test_strategy_change_reloads_config_and_reports_missing_file(self):
        page = self.page
        self._feedback()
        for strategy in ("complete_workpiece", "continuous_bidirectional"):
            self.controller.strategy_name = strategy
            self._write_config(start=800)
            page.apply_state(replace(self.state, strategy_name=strategy))
            self.assertEqual("800", page.inputs[0].text())
        self.controller.config_dir = str(Path(self.controller.config_dir) / "missing")
        page.apply_state(self.state)
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertIn("无法加载底座配置", page.status.text())
