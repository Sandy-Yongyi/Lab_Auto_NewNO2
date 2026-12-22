"""Thread-safe Qt polling bridge for an existing control controller."""

from PySide6.QtCore import QEvent, QObject, QTimer, Signal

from model.telemetry.UiState import UiState


class QtUiBridge(QObject):
    state_changed = Signal(object)
    error_raised = Signal(str, str)

    def __init__(self, controller, parent=None):
        super().__init__(parent)
        self.controller = controller
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.poll_once)
        self._base_visible = False
        self._interval_ms = 1000

    def start(self, interval_ms: int = 1000) -> None:
        self._interval_ms = interval_ms
        self._timer.start(self._poll_interval())

    def _poll_interval(self) -> int:
        return min(self._interval_ms, 200) if self._base_visible else self._interval_ms

    def track_base_visibility(self, page) -> None:
        page.installEventFilter(self)

    def eventFilter(self, watched, event) -> bool:
        """仅在底座页可见时跟随 PLC 遥测的 200 ms 周期，切页不启动定时器。"""
        if event.type() in (QEvent.Type.Show, QEvent.Type.Hide):
            self._base_visible = event.type() == QEvent.Type.Show
            if self._timer.isActive():
                self._timer.setInterval(self._poll_interval())
        return super().eventFilter(watched, event)

    def stop(self) -> None:
        self._timer.stop()

    def poll_once(self) -> None:
        try:
            poll_runtime = getattr(self.controller, "poll_once", None)
            if callable(poll_runtime):
                poll_runtime()
            state = self.controller.build_ui_state()
            if not isinstance(state, UiState):
                raise TypeError("build_ui_state must return UiState")
            self.state_changed.emit(state)
        except Exception as exc:
            self.error_raised.emit("界面状态更新失败", str(exc))
