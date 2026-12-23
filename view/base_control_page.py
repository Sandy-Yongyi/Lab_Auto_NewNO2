"""底座页显示实测位置和下发速度，进入设备底座调整后可分别设置左右目标。"""

from PySide6.QtCore import QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QHBoxLayout, QLabel, QLineEdit, QScrollArea, QVBoxLayout, QWidget

from model.motionplan.BasePositionConfig import BASE_NAMES, BaseTargets, base_pairs, base_settings_match, rail_ends, remaining_z
from model.motionplan.BasePositionConfig import normalize_targets, parse_target_values, validate_base_path
from model.runtime.app_bootstrap import application_directory
from model.telemetry.UiState import UiState
from model.utils.MachineConfigUtil import get_machine_config_path
from model.utils.TomlLoader import TomlLoader
from view import theme
from view.auth import authorize
from view.theme import ui_px
from view.widgets import ControlButton, Panel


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
        self.setMinimumSize(ui_px(600), ui_px(204))
        self.devices: tuple[dict, ...] = ()
        self.maximum = 1
        self.distances: tuple[int | None, ...] = (None,) * 3
        self.targets: tuple[int, ...] = ()
        self.names, self.readings = [], []
        self.inputs: list[QLineEdit] = []
        self.speeds: list[QLabel] = []
        for name in BASE_NAMES:
            title = QLabel(name, self)
            title.setAlignment(Qt.AlignmentFlag.AlignCenter)
            title.setStyleSheet("font-weight: 700;")
            self.names.append(title)
            values = [QLabel("—", self) for _ in range(3)]
            for value in values:
                value.setAlignment(Qt.AlignmentFlag.AlignCenter)
            values[0].setStyleSheet(f"background: {theme.FIELD}; color: {self.color}; font-weight: 700; border: 1px solid {theme.LINE}; border-radius: 5px;")
            self.readings.append(values)
            prefix = ("左侧", "右侧")[side] + name
            editor = QLineEdit(self)
            editor.setAccessibleName(f"{prefix}目标 Z")
            editor.setPlaceholderText("—")
            editor.setAlignment(Qt.AlignmentFlag.AlignCenter)
            editor.setStyleSheet(f"QLineEdit {{ padding: 1px; border-color: {theme.LINE}; }} QLineEdit:disabled {{ color: {theme.MUTED}; }}")
            self.inputs.append(editor)
            speed = QLabel("—", self)
            speed.setAccessibleName(f"{prefix}下发速度")
            speed.setToolTip("最近成功发送至 PLC 的 Z 轴指令速度（mm/s）")
            speed.setStyleSheet(f"color: {self.color}; font-size: {ui_px(12)}px;")
            self.speeds.append(speed)

    def set_feedback(self, pairs: BasePairs, maximum: int, positions: BasePositions, targets: tuple[tuple[int, int], ...], speeds: BasePositions) -> None:
        self.devices = tuple(pair[self.side] for pair in pairs)
        self.maximum = maximum
        self.targets = tuple(device["z_position"] + target[self.side] for device, target in zip(self.devices, targets))
        actual = tuple(pair[self.side] for pair in positions) if pairs else (None,) * 3
        strokes = remaining_z(actual, rail_ends(pairs)[self.side]) if pairs else (None,) * 3
        distances = []
        for row, labels in enumerate(self.readings):
            z = actual[row]
            speed = speeds[row][self.side]
            self.speeds[row].setText("—" if speed is None else f"{speed} mm/s")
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
        left, right = ui_px(170), self.width() - ui_px(128)
        gap = min(ui_px(164), max(ui_px(150), (right - left) // 4))
        middle = max(left + gap, min(anchors[1], right - gap))
        self.columns = (max(middle + gap, min(right, anchors[0])), middle, min(middle - gap, max(left, anchors[2])))
        self.rail_y = ui_px(44) + (self.height() - self.minimumHeight()) // 5
        self.row_top = self.rail_y + ui_px(30)
        target_height = ui_px(33)
        row_height = (self.height() - self.row_top - target_height - ui_px(6)) // 4
        self.rows = []
        y = self.row_top
        for height in (row_height, row_height, target_height, row_height, row_height):
            self.rows.append((y, height))
            y += height
        for i, center in enumerate(self.columns):
            for row, label in zip((0, 1, 3, 4), (self.names[i], *self.readings[i])):
                y, row_height = self.rows[row]
                width = ui_px(60) if row == 1 else ui_px(76)
                height = min(ui_px(26), row_height)
                top = y + (row_height - height) // 2
                label.setGeometry(center - width // 2, top, width, height)
            y = self.rows[2][0] + ui_px(3)
            self.inputs[i].setGeometry(center - ui_px(60) // 2, y, ui_px(60), ui_px(27))
            self.speeds[i].setGeometry(center + ui_px(36), y, ui_px(78), ui_px(27))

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
        for (y, height), label in zip(self.rows[1:], ("当前 Z", "目标 Z / 下发速度", "距激光", "Z 正向行程")):
            painter.setPen(QPen(QColor(theme.PANEL_ALT), 1))
            painter.drawLine(ui_px(16), y - 2, self.width() - ui_px(16), y - 2)
            painter.setPen(QColor(theme.MUTED))
            painter.drawText(QRectF(ui_px(16), y, ui_px(122), height), Qt.AlignmentFlag.AlignVCenter, label)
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
        self.speeds: BasePositions = NO_FEEDBACK
        self.targets: tuple[tuple[int, int], ...] = ()
        self.sides = (SideRail(0), SideRail(1))
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(ui_px(8))
        for side in self.sides:
            layout.addWidget(side, 1)

    def set_feedback(self, positions: BasePositions, targets: tuple[tuple[int, int], ...], speeds: BasePositions) -> None:
        self.positions, self.targets, self.speeds = positions, targets, speeds
        ends = rail_ends(self.pairs) if self.pairs else ()
        maximum = max((device["z_position"] + end for pair in self.pairs for device, end in zip(pair, ends)), default=1)
        for side in self.sides:
            side.set_feedback(self.pairs, maximum, positions, targets, speeds)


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
        self._targets: BaseTargets | tuple[()] = ()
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
        self.inputs = [editor for side in self.diagram.sides for editor in side.inputs]
        for editor in self.inputs:
            editor.textChanged.connect(self._edited)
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
        tab_order = [editor for side in self.diagram.sides for editor in reversed(side.inputs)]
        for first, second in zip(tab_order, tab_order[1:]):
            QWidget.setTabOrder(first, second)
        QWidget.setTabOrder(tab_order[-1], self.confirm_button)

    def _load_config(self, strategy):
        self._config_error = ""
        self.diagram.pairs = ()
        try:
            directory = getattr(self.controller, "config_dir", None) or str(application_directory() / "model" / "tomls")
            self.config = TomlLoader.load(get_machine_config_path(directory, strategy))
            self.diagram.pairs = base_pairs(self.config)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            self._config_error = f"无法加载底座配置，{exc}"
        for side in self.diagram.sides:
            for group, editor in enumerate(side.inputs):
                editor.blockSignals(True)
                if self.diagram.pairs and self._state.base.exclusive:
                    device = self.diagram.pairs[group][side.side]
                    editor.setText(str(device["safe_pos"][0]))
                    editor.setToolTip(f'{editor.accessibleName()}，绝对位置 {device["min_limit_pos"][0]}～{rail_ends(self.diagram.pairs)[side.side]} mm')
                else:
                    editor.clear()
                    editor.setToolTip("")
                editor.blockSignals(False)
        self._edited()

    def _edited(self):
        self._error = ""
        self._targets = ()
        if not self._state.base.exclusive:
            self.preview_hint.setText("实心滑块表示当前位置，速度为最近成功下发至 PLC 的 Z 轴指令速度。")
            self.preview_hint.setStyleSheet(f"color: {theme.TEXT};")
            self._refresh()
            return
        try:
            if self._config_error:
                raise ValueError("请核对设备配置")
            if not all(editor.text().strip().removeprefix("-").isdecimal() for editor in self.inputs):
                raise ValueError("请为左右各三台设备填写整数 Z 目标，单位 mm")
            left, right = self.diagram.sides
            requested = tuple((int(a.text()), int(b.text())) for a, b in zip(left.inputs, right.inputs))
            self._targets = parse_target_values(self.config, requested)
            left_z, right_z = (" / ".join(map(str, values)) for values in zip(*reversed(self._targets)))
            hint = f"目标 Z（顶底 / 侧面 / 内翻转）　左 {left_z}　右 {right_z}"
        except ValueError as exc:
            hint = str(exc)
        self.preview_hint.setText(hint)
        self.preview_hint.setStyleSheet(f"color: {theme.TEXT if self._targets else theme.ORANGE};")
        self._refresh()

    def apply_state(self, state: UiState):
        self._state = state
        base = state.base
        session = (state.strategy_name, state.running, base.exclusive, base.mode_request_id)
        reloaded = self._session != session and not state.stopping
        if reloaded:
            self._session = session
            self._pending = None
            self._timeout.stop()
            self.confirm_button.setDown(False)
            self._load_config(state.strategy_name)
        if self._pending is not None and base.request_id == self._pending:
            self._pending = None
            self._timeout.stop()
        positions = base.positions if state.running and len(base.positions) == 3 else NO_FEEDBACK
        targets = base.targets if state.running and base.locked and len(base.targets) == 3 else ()
        speeds = base.speeds if state.running and len(base.speeds) == 3 else NO_FEEDBACK
        if targets and (reloaded or targets != self.diagram.targets):
            for side in self.diagram.sides:
                for editor, pair in zip(side.inputs, targets):
                    editor.blockSignals(True)
                    editor.setText(str(pair[side.side]))
                    editor.blockSignals(False)
            self._edited()
        if reloaded or positions != self.diagram.positions or targets != self.diagram.targets or speeds != self.diagram.speeds:
            self.diagram.set_feedback(positions, targets, speeds)
        if base.stage == "completed":
            self.hint.setText("新的底座位置和 Z 正向行程已保存，下次启动时重新读取。")
        elif base.stage == "failed":
            self.hint.setText("请先核对六根 Z 轴的位置、正向行程及配置文件。")
        elif targets:
            self.hint.setText("实心滑块为 PLC 实测位置，虚线框为已确认目标。速度为各 Z 轴下发速度。")
        elif base.adjusting:
            self.hint.setText("同侧目标 Z 须满足内翻转 ≤ 侧面云雀 ≤ 顶底云雀。程序根据两侧实测位置自动选择先移动顶底云雀或内翻转。")
        else:
            self.hint.setText("开启调整后，全部设备的 X 轴回安全位，Y、R 轴保持不动。确认前须停稳链条，工件队列为空。")
        self._refresh()

    def _blocking_message(self) -> str:
        state = self._state
        base = state.base
        if state.stopping or not state.running:
            return self._config_error or ("正在停止" if state.stopping else "请先启动软件")
        if base.locked:
            return base.message or ("请重启软件" if base.finished else "底座正在调整")
        if self._config_error:
            return self._config_error
        if getattr(self.controller, "base_mode_pending", False) is True:
            return "等待 PLC 确认设备底座调整开关"
        if not base.adjusting:
            return base.ready_error or base.message or "请先在“设备控制”中开启“设备底座调整”"
        if self._pending is not None:
            return "等待 PLC 确认" if self._timeout.isActive() else "未收到确认回执，请检查 PLC 通讯并停止后重新启动"
        if base.ready_error:
            return base.ready_error
        if base.stage not in ("ready", "rejected"):
            return base.message or "等待全部设备 X 轴回到安全位置"
        if len(base.positions) != 3 or any(None in pair for pair in base.positions):
            return "等待左右底座位置反馈"
        if base_settings_match(self.diagram.pairs, base.positions, self._targets, tolerance=base.position_tolerance):
            return "底座已在目标公差内，配置一致，无需调整"
        return ""

    def _refresh(self):
        state = self._state
        base = state.base
        locked = base.locked or self._pending is not None
        message = self._blocking_message()
        switching = getattr(self.controller, "base_mode_pending", False) is True
        editable = state.running and base.adjusting and base.stage != "blocked" and not state.stopping and not locked and not switching and not self._config_error
        for editor in self.inputs:
            editor.setEnabled(editable)
        self.confirm_button.setEnabled(editable and bool(self._targets) and not message)
        self.stop_button.setVisible((locked or base.stage == "preparing") and state.running and not state.stopping)
        self.confirm_button.setVisible(not base.locked)
        self.status.setText(message or self._error or (base.message if base.stage == "rejected" else "") or "联锁就绪")
        self.status.setStyleSheet(f"color: {theme.ORANGE}; font-weight: 700;" if self._error and not message else "")

    def showEvent(self, event):
        super().showEvent(event)
        self._refresh()

    def _confirm(self):
        try:
            if not self._targets or not self.confirm_button.isEnabled():
                return
            session = self._session
            targets = normalize_targets(self.config, self._targets)
            validate_base_path(self._state.base.positions, targets)
            if not authorize(self, self.controller):
                return
            if not self.confirm_button.isEnabled() or self._session != session or self._targets != targets:
                return
            # 授权对话框打开期间仍会收到新的轴位置。
            validate_base_path(self._state.base.positions, targets)
            self._error = ""
            self._pending = self.controller.move_bases(targets)
            self._timeout.start(5000)
        except Exception as exc:
            self._error = str(exc)
        self._refresh()
