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
        self.base = BaseState(positions=((0, 0), (0, 0), (0, 0)))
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

    def test_tab_moves_across_z_targets_from_left_to_right(self):
        from PySide6.QtCore import Qt
        from PySide6.QtTest import QTest

        self._feedback()
        self.page.show()
        self.app.processEvents()
        inner, side, top = self.page.inputs
        top.setFocus()
        QTest.keyClick(top, Qt.Key.Key_Tab)
        self.assertTrue(side.hasFocus())
        QTest.keyClick(side, Qt.Key.Key_Tab)
        self.assertTrue(inner.hasFocus())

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
        for editor, value in zip(page.inputs, ("1000", "1600", "3500")):
            editor.setText(value)
        self.assertEqual(initial, left.marker_x)
        self.assertEqual(initial, right.marker_x)
        self.assertLess(page.inputs[2].x(), page.inputs[1].x())
        self.assertLess(page.inputs[1].x(), page.inputs[0].x())
        with patch("view.base_control_page.authorize", return_value=True):
            page.confirm_button.click()
        self.controller.move_bases.assert_called_once_with((1000, 1600, 3500))
        self.assertEqual(initial, left.marker_x)
        self._feedback(request_id=1, stage="moving", positions=((0, 0), (0, 0), (2700, 2100)), targets=(1000, 1600, 3500))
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
        self._feedback(positions=((None, 0), (0, 0), (0, 0)))
        self.assertIsNone(left.marker_x[0])
        self.assertEqual(initial, right.marker_x)
        self.assertEqual(("—",) * 3, self._readings(0, 0))
        page.apply_state(UiState.empty(self.state.strategy_name))
        self.assertEqual((None,) * 3, right.marker_x)
        self.assertEqual((), left.targets)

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
        for width in (910, 1400):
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
        for editor, value in zip(page.inputs, ("1200", "1100", "1000")):
            editor.setText(value)
        self.assertEqual(["1000"] * 3, [label.text() for label in page.previews])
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
        self.controller.move_bases.assert_called_once_with((1000, 1000, 1000))
        self.assertFalse(page.confirm_button.isEnabled())
        positions = ((0, 0), (0, 0), (800, 900))
        self._feedback(request_id=1, stage="moving", positions=positions, targets=(1000,) * 3, message="顶底云雀移动中")
        self.app.processEvents()
        self.assertEqual(positions, page.diagram.positions)
        self.assertEqual((1000,) * 3, page.diagram.targets)
        self.assertEqual(("800", "3800", "4200"), self._readings(0, 2))
        self.assertEqual(("900", "3900", "4100"), self._readings(1, 2))
        self.assertIn("顶底云雀移动中", page.status.text())
        self.assertFalse(page.confirm_button.isEnabled())
        self._feedback(request_id=1, stage="completed", positions=((1000, 1000),) * 3, targets=(1000,) * 3, message="请停止后重新启动")
        self.assertEqual(("1000", "3000", "0"), self._readings(0, 0))
        self.assertEqual(("1000", "4000", "4000"), self._readings(0, 2))
        self.assertIn("重新启动", page.status.text())
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertFalse(any(editor.isEnabled() for editor in page.inputs))

    def test_invalid_targets_interlocks_and_lost_feedback_block_submission(self):
        page = self.page
        self._feedback()
        page.inputs[0].setText("500")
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
        for text in ("", "-1", "12.5", "5001"):
            page.inputs[1].setText(text)
            self.assertFalse(page.confirm_button.isEnabled())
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
        self._feedback(request_id=2, stage="failed", message="调整中断")
        self.assertFalse(page.confirm_button.isEnabled())
        self.assertIn("调整中断", page.status.text())
        self._write_config(start=1000)
        page.apply_state(UiState.empty(self.state.strategy_name))
        self._feedback(positions=((1000, 1000),) * 3)
        self.assertEqual(["1000"] * 3, [editor.text() for editor in page.inputs])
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
