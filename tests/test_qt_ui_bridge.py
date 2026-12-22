import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


class FakeController:
    def __init__(self):
        self.calls = 0
        self.polls = 0

    def poll_once(self):
        self.polls += 1

    def build_ui_state(self):
        from model.telemetry.UiState import UiState

        self.calls += 1
        return UiState.empty("complete_workpiece")


class QtUiBridgeTests(unittest.TestCase):
    def test_default_refresh_interval_is_one_second(self):
        from view.QtUiBridge import QtUiBridge
        bridge = QtUiBridge(FakeController())
        bridge.start()
        self.assertEqual(1000, bridge._timer.interval())
        bridge.stop()

    def test_visible_base_page_uses_faster_polling_and_restores_configured_interval(self):
        from view.main_window import IndustrialMainWindow
        from view.QtUiBridge import QtUiBridge

        controller = FakeController()
        bridge = QtUiBridge(controller)
        window = IndustrialMainWindow(controller, bridge)
        self.addCleanup(window.close)
        window.navigation.setCurrentRow(4)
        window.show()
        self.assertFalse(bridge._timer.isActive())
        for interval in (1000, 750, 100):
            bridge.start(interval)
            self.assertEqual(min(interval, 200), bridge._timer.interval())
            window.navigation.setCurrentRow(3)
            self.assertEqual(interval, bridge._timer.interval())
            window.navigation.setCurrentRow(4)
            self.assertEqual(min(interval, 200), bridge._timer.interval())
            window.hide()
            self.assertEqual(interval, bridge._timer.interval())
            bridge.stop()
            window.show()
            self.assertFalse(bridge._timer.isActive())
        self.assertEqual(0, controller.polls)

    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication

        cls.app = QApplication.instance() or QApplication([])

    def test_poll_once_emits_controller_snapshot(self):
        from view.QtUiBridge import QtUiBridge

        controller = FakeController()
        bridge = QtUiBridge(controller)
        received = []
        bridge.state_changed.connect(received.append)

        bridge.poll_once()

        self.assertEqual(controller.polls, 1)
        self.assertEqual(controller.calls, 1)
        self.assertEqual(received[-1].strategy_name, "complete_workpiece")
