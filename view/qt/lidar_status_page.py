from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGridLayout, QLabel, QScrollArea, QVBoxLayout, QWidget

from model.telemetry.UiState import UiState
from view.qt import theme
from view.qt.widgets import Panel


class LidarStatusPage(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self._layout_key = None
        self._counts: dict[str, QLabel] = {}
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        body = QWidget()
        self._sections = QGridLayout(body)
        self._sections.setContentsMargins(0, 0, 0, 0)
        self._sections.setSpacing(theme.ui_px(10))
        self._sections.setColumnStretch(0, 1)
        self._sections.setColumnStretch(1, 1)
        self._sections.setAlignment(Qt.AlignmentFlag.AlignTop)
        scroll.setWidget(body)
        root.addWidget(scroll)
        self.apply_state(UiState.empty("frame_by_frame"))

    def apply_state(self, state: UiState) -> None:
        layout_key = tuple((lidar.lidar_id, lidar.side, lidar.height_mm) for lidar in state.lidars)
        if layout_key != self._layout_key:
            self._rebuild_sections(layout_key)
            self._layout_key = layout_key
        for lidar in state.lidars:
            text = "待反馈" if lidar.occlusion_count is None else f"{lidar.occlusion_count:,} 点"
            label = self._counts[lidar.lidar_id]
            if label.text() != text:
                label.setText(text)

    def _rebuild_sections(self, layout_key) -> None:
        while self._sections.count():
            item = self._sections.takeAt(0)
            if item is None:
                continue
            widget = item.widget()
            if widget is not None:
                widget.hide()
                widget.deleteLater()
        self._counts.clear()
        for side, title, row, col, width in (("left", "左侧激光", 0, 0, 1), ("right", "右侧激光", 0, 1, 1), ("down", "底部激光", 1, 0, 2)):
            sensors = [(lidar_id, height) for lidar_id, group, height in layout_key if group == side]
            if side == "down" and not sensors:
                continue
            panel = Panel(title)
            self._sections.addWidget(panel, row, col, 1, width, Qt.AlignmentFlag.AlignTop)
            if not sensors:
                panel.content_layout.addWidget(QLabel("未配置激光"))
                continue
            grid = QGridLayout()
            grid.setHorizontalSpacing(theme.ui_px(16))
            grid.setVerticalSpacing(theme.ui_px(10))
            grid.setColumnStretch(0, 1)
            panel.content_layout.addLayout(grid)
            for column, heading in enumerate(("激光", "安装高度", "遮挡点数")):
                grid.addWidget(QLabel(heading), 0, column)
            for index, (lidar_id, height) in enumerate(sensors, 1):
                grid.addWidget(QLabel(f"激光 {lidar_id}"), index, 0)
                grid.addWidget(QLabel("—" if height is None else f"{height:g} mm"), index, 1)
                count = QLabel("待反馈")
                grid.addWidget(count, index, 2)
                self._counts[lidar_id] = count
