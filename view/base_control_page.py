"""左右底座共用目标，示意图只显示 PLC 反馈及已确认的运动目标。"""

from PySide6.QtCore import QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QGridLayout, QHBoxLayout, QLabel, QLineEdit, QScrollArea, QSizePolicy, QVBoxLayout, QWidget

from model.motionplan.BasePositionConfig import base_pairs, base_settings_match, normalize_targets, rail_ends, remaining_z
from model.runtime.app_bootstrap import application_directory
from model.telemetry.UiState import UiState
from model.utils.MachineConfigUtil import get_machine_config_path
from model.utils.TomlLoader import TomlLoader
from view import theme
from view.auth import authorize
from view.theme import ui_px
from view.widgets import ControlButton, Panel


NAMES = ("内翻转", "侧面云雀", "顶底云雀")
SIDE_COLORS = (theme.CYAN, theme.ORANGE)
BasePairs = tuple[tuple[dict, dict], ...]
BasePositions = tuple[tuple[int | None, int | None], ...]
NO_FEEDBACK: BasePositions = ((None, None),) * 3


class SideRail(Panel):
    """一侧三台设备共用同一距离轴。只错开文字，滑块保持实测位置。"""

    def __init__(self, side: int):
        super().__init__()
        self.side = side
        self.color = SIDE_COLORS[side]
        self.setMinimumSize(ui_px(500), ui_px(168))
        self.devices: tuple[dict, ...] = ()
        self.maximum = 1
        self.distances: tuple[int | None, ...] = (None,) * 3
        self.targets: tuple[int, ...] = ()
        self.names, self.readings = [], []
        for name in NAMES:
            title = QLabel(name, self)
            title.setAlignment(Qt.AlignmentFlag.AlignCenter)
            title.setStyleSheet("font-weight: 700;")
            self.names.append(title)
            values = [QLabel("—", self) for _ in range(3)]
            for value in values:
                value.setAlignment(Qt.AlignmentFlag.AlignCenter)
            values[0].setStyleSheet(f"background: {theme.FIELD}; color: {self.color}; font-weight: 700; border: 1px solid {theme.LINE}; border-radius: 5px;")
            self.readings.append(values)

    def set_feedback(self, pairs: BasePairs, maximum: int, positions: BasePositions, targets: tuple[int, ...]) -> None:
        self.devices = tuple(pair[self.side] for pair in pairs)
        self.maximum = maximum
        self.targets = tuple(device["z_position"] + target for device, target in zip(self.devices, targets))
        actual = tuple(pair[self.side] for pair in positions) if pairs else (None,) * 3
        strokes = remaining_z(actual, rail_ends(pairs)[self.side]) if pairs else (None,) * 3
        distances = []
        for row, labels in enumerate(self.readings):
            z = actual[row]
            distance = None if z is None else self.devices[row]["z_position"] + z
            distances.append(distance)
            for label, value in zip(labels, (z, distance, strokes[row])):
                label.setText("—" if value is None else str(value))
        self.distances = tuple(distances)
        self._place_labels()
        self.update()

    def _x(self, distance: float) -> int:
        return round(self.laser_x - (self.laser_x - self.start_x) * distance / self.maximum)

    def _place_labels(self):
        self.start_x, self.laser_x = ui_px(112), self.width() - ui_px(40)
        self.marker_x = tuple(None if distance is None else self._x(distance) for distance in self.distances)
        anchors = [self._x(device["z_position"] + device["safe_pos"][0]) for device in self.devices]
        if not anchors:
            anchors = [self.laser_x - i * ui_px(92) for i in range(3)]
        for i, x in enumerate(self.marker_x):
            if x is not None:
                anchors[i] = x

        # 零点相隔仅 500 mm，文字列按最小间距展开，靠近端点时向轨道内侧让位。
        left, right = self.start_x, self.width() - ui_px(56)
        gap = min(ui_px(110), max(ui_px(80), (right - left) // 6))
        middle = max(left + gap, min(anchors[1], right - gap))
        self.columns = (max(middle + gap, min(right, anchors[0])), middle, min(middle - gap, max(left, anchors[2])))
        self.rail_y = ui_px(44) + (self.height() - self.minimumHeight()) // 5
        self.row_top = self.rail_y + ui_px(30)
        self.row_height = (self.height() - self.row_top - ui_px(6)) // 4
        for i, center in enumerate(self.columns):
            for row, label in enumerate((self.names[i], *self.readings[i])):
                width = ui_px(60) if row == 1 else ui_px(76)
                height = min(ui_px(26), self.row_height)
                top = self.row_top + row * self.row_height + (self.row_height - height) // 2
                label.setGeometry(center - width // 2, top, width, height)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._place_labels()

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        title_font = painter.font()
        title_font.setBold(True)
        painter.setFont(title_font)
        painter.setPen(QColor(self.color))
        painter.drawText(QRectF(ui_px(16), ui_px(6), ui_px(90), ui_px(24)), Qt.AlignmentFlag.AlignVCenter, ("左侧底座", "右侧底座")[self.side])
        painter.setFont(self.font())
        painter.setPen(QColor(theme.MUTED))
        painter.drawText(QRectF(ui_px(16), self.rail_y - ui_px(11), ui_px(90), ui_px(22)), Qt.AlignmentFlag.AlignVCenter, "单位 mm")
        for row, label in enumerate(("当前 Z", "距激光", "Z 正向行程"), 1):
            y = self.row_top + row * self.row_height
            painter.setPen(QPen(QColor(theme.PANEL_ALT), 1))
            painter.drawLine(ui_px(16), y - 2, self.width() - ui_px(16), y - 2)
            painter.setPen(QColor(theme.MUTED))
            painter.drawText(QRectF(ui_px(16), y, ui_px(80), self.row_height), Qt.AlignmentFlag.AlignVCenter, label)
        if self.devices:
            self._draw_track(painter)
            self._draw_devices(painter)
        painter.end()

    def _draw_track(self, painter):
        y = self.rail_y
        painter.setPen(QColor(theme.MUTED))
        for tick in range(1, 5):
            distance = self.maximum * tick / 4
            x = self._x(distance)
            painter.drawText(QRectF(x - ui_px(26), ui_px(4), ui_px(52), ui_px(20)), Qt.AlignmentFlag.AlignCenter, f"{distance:.0f}")
            painter.drawLine(x, ui_px(24), x, y - ui_px(7))
        painter.setPen(QPen(QColor(theme.GREEN), 2))
        painter.drawText(QRectF(self.laser_x - ui_px(35), ui_px(4), ui_px(70), ui_px(20)), Qt.AlignmentFlag.AlignCenter, "激光 0")
        painter.drawLine(self.laser_x, ui_px(26), self.laser_x, y + ui_px(19))
        painter.setPen(QPen(QColor(theme.MUTED), 1, Qt.PenStyle.DashLine))
        painter.drawLine(self.start_x, y, self.laser_x, y)
        end = self._x(min(d["z_position"] + d["min_limit_pos"][0] for d in self.devices))
        painter.setPen(QPen(QColor(theme.LINE), 1))
        painter.setBrush(QColor(theme.PANEL_ALT))
        painter.drawRoundedRect(QRectF(self.start_x - ui_px(16), y - ui_px(7), end - self.start_x + ui_px(32), ui_px(14)), 3, 3)
        painter.drawLine(self.start_x - ui_px(12), y, end + ui_px(12), y)

    def _draw_devices(self, painter):
        y = self.rail_y
        for x, center in zip(self.marker_x, self.columns):
            if x is None:
                continue
            painter.setPen(QPen(QColor(self.color), 1))
            painter.drawLine(x, y + ui_px(17), center, self.row_top + 1)
            painter.setBrush(QColor(self.color))
            painter.drawRoundedRect(QRectF(x - ui_px(9), y - ui_px(16), ui_px(18), ui_px(32)), 3, 3)
            painter.setPen(QPen(QColor(theme.FIELD), 2))
            for dy in (-ui_px(9), ui_px(9)):
                painter.drawLine(x - ui_px(4), y + dy, x + ui_px(4), y + dy)
        if self.targets:
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.setPen(QPen(QColor(theme.TEXT), 1, Qt.PenStyle.DashLine))
            for distance in self.targets:
                x = self._x(distance)
                painter.drawRoundedRect(QRectF(x - ui_px(11), y - ui_px(18), ui_px(22), ui_px(36)), 3, 3)


class BaseDiagram(QWidget):
    def __init__(self):
        super().__init__()
        self.pairs: BasePairs = ()
        self.positions: BasePositions = NO_FEEDBACK
        self.targets: tuple[int, ...] = ()
        self.sides = (SideRail(0), SideRail(1))
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(ui_px(8))
        for side in self.sides:
            layout.addWidget(side, 1)

    def set_feedback(self, positions: BasePositions, targets: tuple[int, ...]) -> None:
        self.positions, self.targets = positions, targets
        ends = rail_ends(self.pairs) if self.pairs else ()
        maximum = max((device["z_position"] + end for pair in self.pairs for device, end in zip(pair, ends)), default=1)
        for side in self.sides:
            side.set_feedback(self.pairs, maximum, positions, targets)


class BaseControlPage(QScrollArea):
    def __init__(self, controller, parent=None):
        super().__init__(parent)
        self.controller = controller
        self.setWidgetResizable(True)
        body = QWidget()
        self.setWidget(body)
        layout = QVBoxLayout(body)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(ui_px(8))
        self.diagram = BaseDiagram()
        layout.addWidget(self.diagram, 1)
        self._build_controls(layout)
        self._pending = None
        self._timeout = QTimer(self)
        self._timeout.setSingleShot(True)
        self._timeout.timeout.connect(self._refresh)
        self._session = None
        self.apply_state(UiState.empty(getattr(controller, "strategy_name", "frame_by_frame")))

    def _build_controls(self, layout):
        panel = Panel()
        panel.content_layout.setContentsMargins(ui_px(14), ui_px(9), ui_px(14), ui_px(9))
        panel.content_layout.setSpacing(ui_px(6))
        grid = QGridLayout()
        grid.setHorizontalSpacing(ui_px(8))
        grid.addWidget(QLabel("<b>左右共用目标 Z</b>（mm）"), 0, 0)
        self.inputs, self.previews = [], []
        for row, name in enumerate(NAMES):
            # 画面从左到右为顶底、侧面、内翻转，提交顺序保持 PLC 的设备编号顺序。
            col = 1 + (2 - row) * 4
            grid.addWidget(QLabel(name), 0, col)
            editor = QLineEdit()
            editor.setAccessibleName(f"{name}目标 Z")
            editor.setAlignment(Qt.AlignmentFlag.AlignCenter)
            editor.setMinimumWidth(ui_px(47))
            editor.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
            editor.textChanged.connect(self._edited)
            self.inputs.append(editor)
            grid.addWidget(editor, 0, col + 1)
            grid.setColumnStretch(col + 1, 1)
            grid.addWidget(QLabel("→"), 0, col + 2)
            preview = QLabel()
            preview.setMinimumWidth(ui_px(40))
            preview.setAccessibleName(f"{name}联动后 Z")
            self.previews.append(preview)
            grid.addWidget(preview, 0, col + 3)
        panel.content_layout.addLayout(grid)
        self.preview_hint = QLabel()
        self.preview_hint.setWordWrap(True)
        panel.content_layout.addWidget(self.preview_hint)
        self.hint = QLabel()
        self.hint.setStyleSheet(f"color: {theme.MUTED};")
        self.hint.setWordWrap(True)
        panel.content_layout.addWidget(self.hint)
        actions = QHBoxLayout()
        self.stop_button = ControlButton("■  安全停止", "danger")
        actions.addWidget(self.stop_button)
        self.status = QLabel()
        self.status.setTextFormat(Qt.TextFormat.PlainText)
        self.status.setWordWrap(True)
        actions.addWidget(self.status, 1)
        self.confirm_button = ControlButton("确认修改", "primary")
        self.confirm_button.clicked.connect(self._confirm)
        actions.addWidget(self.confirm_button)
        panel.content_layout.addLayout(actions)
        layout.addWidget(panel)
        QWidget.setTabOrder(self.inputs[2], self.inputs[1])
        QWidget.setTabOrder(self.inputs[1], self.inputs[0])

    def _load_config(self, strategy):
        self._config_error = ""
        self.diagram.pairs = ()
        try:
            directory = getattr(self.controller, "config_dir", None) or str(application_directory() / "model" / "tomls")
            self.config = TomlLoader.load(get_machine_config_path(directory, strategy))
            self.diagram.pairs = base_pairs(self.config)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            self._config_error = f"无法加载底座配置，{exc}"
        for row, editor in enumerate(self.inputs):
            editor.blockSignals(True)
            if self.diagram.pairs:
                pair = self.diagram.pairs[row]
                editor.setText(str(pair[0]["safe_pos"][0]) if pair[0]["safe_pos"][0] == pair[1]["safe_pos"][0] else "")
                editor.setToolTip(f'左右共用绝对目标 {max(d["min_limit_pos"][0] for d in pair)}～{min(rail_ends(self.diagram.pairs))} mm，按联动顺序移动')
            else:
                editor.clear()
            editor.blockSignals(False)
        self._edited()

    def _edited(self):
        self._error = ""
        self._targets = ()
        requested = ()
        try:
            if self._config_error:
                raise ValueError("请核对设备配置")
            if not all(editor.text().strip().removeprefix("-").isdecimal() for editor in self.inputs):
                raise ValueError("请填写三个整数目标，单位 mm")
            requested = tuple(int(editor.text()) for editor in self.inputs)
            self._targets = normalize_targets(self.config, requested)
            hint = "已自动下调超出的目标，箭头右侧为联动后 Z。内翻转 ≤ 侧面云雀 ≤ 顶底云雀。" if requested != self._targets else "箭头右侧为联动后目标。移动顺序为顶底云雀 → 侧面云雀 → 内翻转，每组左右均到位后继续。"
        except ValueError as exc:
            hint = str(exc)
        for row, label in enumerate(self.previews):
            label.setText(str(self._targets[row]) if self._targets else "—")
            label.setStyleSheet(f"color: {theme.ORANGE if self._targets and requested[row] != self._targets[row] else theme.TEXT};")
        self.preview_hint.setText(hint)
        self.preview_hint.setStyleSheet(f"color: {theme.ORANGE if not self._targets or requested != self._targets else theme.MUTED};")
        self._refresh()

    def apply_state(self, state: UiState):
        self._state = state
        base = state.base
        session = (state.strategy_name, state.running)
        reloaded = self._session != session and not state.stopping
        if reloaded:
            self._session = session
            self._pending = None
            self._load_config(state.strategy_name)
        if self._pending is not None and base.request_id == self._pending:
            self._pending = None
            self._timeout.stop()
        positions = base.positions if state.running and len(base.positions) == 3 else NO_FEEDBACK
        targets = base.targets if state.running and base.locked and len(base.targets) == 3 else ()
        if reloaded or positions != self.diagram.positions or targets != self.diagram.targets:
            self.diagram.set_feedback(positions, targets)
            self.hint.setText("实心滑块为 PLC 实测位置，虚线框为已确认目标。缺少反馈时隐藏对应滑块。" if targets else "需启动软件、开启总使能及左右三组设备，链条停止，工件队列为空，全部 X 轴回到安全位。")
        self._refresh()

    def _refresh(self):
        state = self._state
        base = state.base
        locked = base.locked or self._pending is not None
        message = self._config_error or base.ready_error
        if state.stopping or not state.running:
            message = self._config_error or ("正在停止" if state.stopping else "请先启动软件")
        elif base.locked:
            message = base.message
        elif self._pending is not None:
            message = "等待 PLC 确认" if self._timeout.isActive() else "未收到确认回执，请检查 PLC 通讯并停止后重新启动"
        elif not message and (len(base.positions) != 3 or any(None in pair for pair in base.positions)):
            message = "等待左右底座位置反馈"
        elif not message and base_settings_match(self.diagram.pairs, base.positions, self._targets):
            message = "联动后目标与当前底座及配置一致，无需调整"
        for editor in self.inputs:
            editor.setEnabled(state.running and not state.stopping and not locked and not self._config_error)
        self.confirm_button.setEnabled(bool(self._targets) and not locked and not message)
        self.stop_button.setVisible(locked and state.running and not state.stopping)
        self.confirm_button.setVisible(not base.locked)
        self.status.setText(self._error or message or (base.message if base.stage == "rejected" else "") or "联锁就绪")

    def _confirm(self):
        try:
            targets = self._targets
            if not authorize(self, self.controller) or not self.confirm_button.isEnabled() or self._targets != targets:
                return
            self._error = ""
            self._pending = self.controller.move_bases(targets)
            self._timeout.start(5000)
        except Exception as exc:
            self._error = str(exc)
        self._refresh()
