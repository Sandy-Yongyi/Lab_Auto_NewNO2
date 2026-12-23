from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QTimer, Qt
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QListWidget, QMainWindow, QScrollArea, QStackedWidget, QVBoxLayout, QWidget

from model.runtime.app_bootstrap import application_directory
from model.telemetry.UiState import UiState
from view.QtUiBridge import QtUiBridge
from view.base_control_page import BaseControlPage
from view.pages import DeviceConfigurationPage, RealtimeControlPage, DeviceControlPage
from view.preprogram_page import PreprogramPage
from view.lidar_status_page import LidarStatusPage
from view.theme import CYAN, DANGER_BACKGROUND, DANGER_LINE, MUTED, build_industrial_stylesheet, ui_px
from view.auth import authorize


class IndustrialMainWindow(QMainWindow):
    TITLE = "JOIHEY · 智能喷涂控制中心"

    def __init__(self, controller, bridge: QtUiBridge | None = None, parent=None, *, release_date=None):
        super().__init__(parent)
        self.controller = controller
        self.bridge = bridge
        self._last_state = UiState.empty(getattr(controller, "strategy_name", "complete_workpiece"))
        self._close_pending = False
        self._close_authorized = False
        self._last_header = None
        self._last_alarm_text = None
        self.setWindowTitle(f"{self.TITLE} · {release_date}" if release_date else self.TITLE)
        icon_path = Path("data") / "picture" / "junhe.ico"
        for root in (application_directory(), Path(__file__).resolve().parents[2]):
            candidate = root / icon_path
            if candidate.is_file():
                self.setWindowIcon(QIcon(str(candidate)))
                break
        control_type = getattr(controller, "control_type", 2)
        if control_type in (1, 3):
            self.setWindowTitle(self.windowTitle() + (" · 开发调试：TXT 联调 PLC" if control_type == 1 else " · 开发调试：只画图"))
        self.setMinimumSize(1200, 760)
        self.setStyleSheet(build_industrial_stylesheet())
        self._build_ui()
        if bridge is not None and hasattr(bridge, "state_changed"):
            bridge.state_changed.connect(self.apply_state)
        if bridge is not None and hasattr(bridge, "error_raised"):
            bridge.error_raised.connect(self._show_bridge_error)

    def _build_ui(self) -> None:
        root = QWidget(self)
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(ui_px(12), ui_px(10), ui_px(12), ui_px(12))
        layout.setSpacing(ui_px(10))

        header = QHBoxLayout()
        brand = QLabel(f"◆  {self.TITLE}")
        brand.setStyleSheet(f"font-weight: 700; font-size: {ui_px(17)}px; color: {CYAN};")
        header.addWidget(brand)
        header.addStretch(1)
        self.system_status = QLabel("● 系统待机")
        self.system_status.setStyleSheet(f"color: {MUTED};")
        header.addWidget(self.system_status)
        layout.addLayout(header)
        self.alarm_banner = QLabel()
        self.alarm_banner.setTextFormat(Qt.TextFormat.PlainText)
        self.alarm_banner.setWordWrap(True)
        self.alarm_banner.setStyleSheet(f"background: {DANGER_BACKGROUND}; color: #ffd8da; border: 1px solid {DANGER_LINE}; border-radius: {ui_px(6)}px; padding: {ui_px(10)}px;")
        self.alarm_banner.hide()
        self.alarm_scroll = QScrollArea()
        self.alarm_scroll.setWidgetResizable(True)
        self.alarm_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.alarm_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.alarm_scroll.setMaximumHeight(ui_px(120))
        self.alarm_scroll.setWidget(self.alarm_banner)
        self.alarm_scroll.hide()
        layout.addWidget(self.alarm_scroll)

        content = QHBoxLayout()
        self.navigation = QListWidget()
        self.navigation.setFixedWidth(ui_px(190))
        self.navigation.currentRowChanged.connect(self._change_page)
        content.addWidget(self.navigation)

        self.workspace = QStackedWidget()
        self.realtime_page = RealtimeControlPage(self.controller)
        self.device_control_page = DeviceControlPage(self.controller)
        self.lidar_status_page = LidarStatusPage()
        self.base_control_page = BaseControlPage(self.controller)
        if self.bridge is not None and hasattr(self.bridge, "track_base_visibility"):
            self.bridge.track_base_visibility(self.base_control_page)
        self.base_control_page.stop_button.clicked.connect(self.realtime_page.stop_button.click)
        pages: list[tuple[str, str, QWidget]] = [("realtime", "实时控制", self.realtime_page), ("device_control", "设备控制", self.device_control_page)]
        preprogram = getattr(self.controller, "preprogram_enabled", False) is True
        self.configuration_page = None
        self.preprogram_page = None
        if not preprogram:
            self.configuration_page = DeviceConfigurationPage(self.controller)
            pages.append(("configuration", "设备配置", self.configuration_page))
        pages.append(("lidar_status", "激光状态", self.lidar_status_page))
        pages.append(("base_control", "底座控制", self.base_control_page))
        if preprogram:
            self.preprogram_page = PreprogramPage(self.controller)
            pages.append(("preprogram", "预编程配置", self.preprogram_page))
        self._routes = tuple(name for name, _, _ in pages)
        for _, label, page in pages:
            self.navigation.addItem(label)
            self.workspace.addWidget(page)
        content.addWidget(self.workspace, 1)
        layout.addLayout(content, 1)
        self.navigation.setCurrentRow(0)

    def route_names(self) -> tuple[str, ...]:
        return self._routes

    def _change_page(self, index: int) -> None:
        if index >= 0:
            self.workspace.setCurrentIndex(index)

    def apply_state(self, state: UiState) -> None:
        self._last_state = state
        self._set_alarm_text("\n".join(dict.fromkeys(state.alarms)))
        header = (("● 系统停止中", "#ffb351") if state.stopping else (f"● {state.chain_status}", "#2bd49d") if state.running else ("● 系统待机", MUTED))
        if state.running and state.base.finished:
            outcome = "调整完成" if state.base.stage == "completed" else "调整中止"
            header = (f"底座{outcome}，设备和链条已锁定。请安全停止后重启软件", "#ffb351")
        elif state.running and state.base.stage in ("moving", "preparing"):
            header = (state.base.message, CYAN)
        if header != self._last_header:
            self.system_status.setText(header[0])
            self.system_status.setStyleSheet(f"color: {header[1]};")
            self._last_header = header
        self.realtime_page.apply_state(state)
        self.device_control_page.apply_state(state)
        if self.configuration_page is not None:
            self.configuration_page.apply_state(state)
        self.lidar_status_page.apply_state(state)
        self.base_control_page.apply_state(state)
        if self._close_pending and not state.running and not state.stopping:
            QTimer.singleShot(0, self.close)

    def _set_alarm_text(self, text: str) -> None:
        if text == self._last_alarm_text:
            return
        self._last_alarm_text = text
        self.alarm_banner.setText(text)
        self.alarm_banner.setVisible(bool(text))
        self.alarm_scroll.setVisible(bool(text))

    def _show_bridge_error(self, title: str, detail: str) -> None:
        lines = tuple(self._last_state.alarms) + (f"{title}：{detail}",)
        self._set_alarm_text("\n".join(dict.fromkeys(lines)))

    def closeEvent(self, a0) -> None:
        event = a0
        if event is None:
            return
        if not self._close_authorized:
            if self.preprogram_page is not None and not self.preprogram_page.confirm_changes():
                event.ignore()
                return
            if not authorize(self, self.controller):
                event.ignore()
                return
            self._close_authorized = True
        state = self._last_state
        if state.running or state.stopping:
            event.ignore()
            if not self._close_pending:
                self._close_pending = True
                self.system_status.setText("● 正在安全停止，完成后关闭窗口")
                if state.running:
                    try:
                        self.controller.stop()
                    except Exception as exc:
                        self._close_pending = False
                        self._close_authorized = False
                        self.system_status.setText(f"● 停止失败：{exc}")
            return
        if self.bridge is not None:
            self.bridge.stop()
        self.realtime_page.point_cloud_view.release_gl_resources()
        event.accept()
