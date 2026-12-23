from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from PySide6.QtCore import QEvent, Qt, QTimer
from PySide6.QtWidgets import QButtonGroup, QCheckBox, QDoubleSpinBox, QGridLayout, QHBoxLayout, QLabel, QLineEdit, QProgressBar, QScrollArea, QSizePolicy
from PySide6.QtWidgets import QTabWidget, QVBoxLayout, QWidget

from model.telemetry.UiState import UiState
from model.motionplan.motionutil.DeviceEnableHelper import validate_enable_transition
from model.utils.MachineConfigUtil import DEFAULT_SPRAY_FUNCTIONS, MACHINE_OFFSET_KEYS, normalize_offset_value, resolve_spray_functions
from view.MachineConfigSchema import PARAM_LABELS, SPRAY_FUNCTION_LABELS
from view.point_cloud_view import QtPointCloudView
from view import theme
from view.widgets import ControlButton, Panel, StatusBadge, RuntimeLogView
from view.auth import authorize


def apply_task_progress(progress_bar: QProgressBar, progress: int | None) -> None:
    progress_bar.setRange(0, 100)
    progress_bar.setValue(0 if progress is None else max(0, min(100, progress)))
    progress_bar.setFormat("进度待反馈" if progress is None else "%p%")


class RealtimeControlPage(QWidget):
    def __init__(self, controller, parent=None):
        super().__init__(parent)
        self.controller = controller
        self._last_scene_points = object()
        self._last_scene_boxes = object()
        root = QHBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(theme.ui_px(10))

        center = QVBoxLayout()
        self.point_cloud_view = QtPointCloudView()
        view_tools = QHBoxLayout()
        fit_button = ControlButton("适配视图")
        fit_button.clicked.connect(self.point_cloud_view.reset_camera)
        view_tools.addWidget(QLabel("三维工作区  ·  左键旋转 / 右键平移 / 滚轮缩放"))
        self.point_cloud_view.setToolTip("默认从 X 负方向观察，Z 轴水平、Y 轴竖直，网格位于 X–Z 地面。左键拖动旋转，右键拖动平移，滚轮缩放；双击点云设置旋转中心，适配视图恢复整体视角。")
        view_tools.addStretch(1)
        view_tools.addWidget(fit_button)
        center.addLayout(view_tools)
        layers = QHBoxLayout()
        self.layer_controls = {}
        for key, label in (("points", "点云"), ("outside", "外框"), ("inside", "内框"), ("jig", "挂具")):
            checkbox = QCheckBox(label)
            checkbox.setChecked(True)
            checkbox.toggled.connect(lambda checked, layer=key: self.point_cloud_view.set_layer_visible(layer, checked))
            self.layer_controls[key] = checkbox
            layers.addWidget(checkbox)
        self._layer_strategy = None
        self._update_layer_controls(getattr(controller, "strategy_name", "frame_by_frame"))
        layers.addStretch(1)
        self.point_count = QLabel("0 点")
        layers.addWidget(self.point_count)
        center.addLayout(layers)
        center.addWidget(self.point_cloud_view, 1)
        task_panel = Panel("当前任务")
        self.task_name = QLabel("等待任务")
        self.task_progress = QProgressBar()
        self.task_stage = QLabel("待机")
        preprogram = getattr(controller, "preprogram_enabled", False) is True and getattr(controller, "control_type", 2) != 3
        task_panel.content_layout.addWidget(self.task_name)
        if preprogram:
            self.task_stage.setWordWrap(True)
            self.task_stage.setTextFormat(Qt.TextFormat.PlainText)
            self.task_stage.setAlignment(Qt.AlignmentFlag.AlignTop)
            stages = QScrollArea()
            stages.setWidgetResizable(True)
            stages.setWidget(self.task_stage)
            stages.setMinimumHeight(theme.ui_px(150))
            task_panel.content_layout.addWidget(stages)
        else:
            task_panel.content_layout.addWidget(self.task_progress)
            task_panel.content_layout.addWidget(self.task_stage)
        bottom = QHBoxLayout()
        bottom.addWidget(task_panel, 2 if preprogram else 1)
        event_panel = Panel("最近事件")
        self.recent_events = RuntimeLogView()
        self.recent_events.setMaximumHeight(theme.ui_px(110))
        event_panel.content_layout.addWidget(self.recent_events)
        bottom.addWidget(event_panel, 2)
        center.addLayout(bottom)
        root.addLayout(center, 1)

        side = QVBoxLayout()
        chain_panel = Panel("生产控制")
        chain_panel.setMinimumWidth(theme.ui_px(230))
        self.chain_position = QLabel("当前位置  0 pulse")
        self.chain_status = QLabel("待机")
        self.scan_speed = QLabel("链条运动速度  待反馈")
        self.start_button = ControlButton("▶  启动自动喷涂", "primary")
        self.stop_button = ControlButton("■  安全停止", "danger")
        if preprogram:
            self.start_button.setText("▶  启动预编程喷涂")
            self.chain_status.setWordWrap(True)
        if getattr(controller, "control_type", 2) == 3:
            self.start_button.setText("▶  导入 TXT 点云")
            self.stop_button.setText("■  停止查看")
        self.start_button.clicked.connect(self._start)
        self.stop_button.clicked.connect(self._stop)
        for widget in (self.chain_position, self.chain_status, self.scan_speed, self.start_button, self.stop_button):
            chain_panel.content_layout.addWidget(widget)
        side.addWidget(chain_panel)

        device_panel = Panel("设备联锁")
        self.plc_badge = StatusBadge("PLC 未连接")
        self.lidar_badge = StatusBadge("激光未就绪")
        self.servo_badge = StatusBadge("伺服未就绪")
        for widget in (self.plc_badge, self.lidar_badge, self.servo_badge):
            device_panel.content_layout.addWidget(widget)
        side.addWidget(device_panel)
        side.addStretch(1)
        root.addLayout(side)

    def _start(self) -> None:
        try:
            if authorize(self, self.controller) and hasattr(self.controller, "start"):
                self.controller.start()
        except Exception as exc:
            self.chain_status.setText(f"启动失败：{exc}")

    def _stop(self) -> None:
        try:
            if authorize(self, self.controller) and hasattr(self.controller, "stop"):
                self.controller.stop()
        except Exception as exc:
            self.chain_status.setText(f"停止失败：{exc}")

    def _update_layer_controls(self, strategy_name: str) -> None:
        if strategy_name == self._layer_strategy:
            return
        self._layer_strategy = strategy_name
        for key in ("outside", "inside", "jig"):
            self.layer_controls[key].setVisible(strategy_name == "complete_workpiece")

    def apply_state(self, state: UiState) -> None:
        self._update_layer_controls(state.strategy_name)
        self.chain_position.setText(f"当前位置  {state.chain_position} pulse")
        self.chain_status.setText(state.chain_status)
        speed = "待反馈" if state.chain_speed_mm_s is None else f"{state.chain_speed_mm_s * 0.06:.2f} m/min"
        self.scan_speed.setText(f"链条运动速度  {speed}")
        self.start_button.setEnabled(not state.running and not state.stopping)
        self.stop_button.setEnabled(state.running and not state.stopping)
        self.task_name.setText(state.task.name)
        self.task_stage.setText(state.task.stage)
        self.recent_events.apply_events(tuple(event for event in state.logs if event.source == "stdout")[-5:])
        apply_task_progress(self.task_progress, state.task.progress)
        if state.points is not self._last_scene_points:
            self.point_cloud_view.set_points(state.points)
            self.point_count.setText(f"{len(self.point_cloud_view.points):,} 点")
            self._last_scene_points = state.points
            if state.points is None:
                self._last_scene_boxes = object()
        if state.boxes is not self._last_scene_boxes:
            self.point_cloud_view.set_boxes(state.boxes)
            self._last_scene_boxes = state.boxes
        devices = {device.name: device for device in state.devices}
        for name, badge in (("PLC", self.plc_badge), ("激光", self.lidar_badge), ("伺服", self.servo_badge)):
            device = devices.get(name)
            detail = device.detail if device else "未连接"
            badge.set_status(f"{name} · {detail}" if detail else name, bool(device and device.online))


class ChainControlPanel(Panel):
    def __init__(self, controller, reference_buttons):
        super().__init__("链条控制")
        self.content_layout.setContentsMargins(theme.ui_px(14), theme.ui_px(8), theme.ui_px(14), theme.ui_px(8))
        self.content_layout.setSpacing(theme.ui_px(6))
        title_item = self.content_layout.itemAt(0)
        title_label = title_item.widget() if title_item is not None else None
        if isinstance(title_label, QLabel):
            title_label.setStyleSheet(f"font-weight: 700; color: {theme.CYAN};")
        self.controller = controller
        self._control = 0
        self._online = False
        self._motion_lock = ""
        self._servo_ready = False
        self._stopped = None
        self._direction = "forward"
        self._set_speed = 25
        self._sent_speed = None
        self.open_button = ControlButton("开")
        self.close_button = ControlButton("关")
        self._link_button_pair(self, self.open_button, self.close_button)
        self.hint = QLabel()
        self.hint.setWordWrap(True)
        authority = QHBoxLayout()
        self.authority_label = QLabel("链条控制权：")
        authority.addWidget(self.authority_label)
        authority.addWidget(self.hint, 1)

        self.forward_button = ControlButton("正向")
        self.reverse_button = ControlButton("反向")
        self.direction_buttons = self._button_pair(self.forward_button, self.reverse_button)
        self.speed = QDoubleSpinBox()
        self.speed.setDecimals(2)
        self.speed.setRange(0.5, 6.0)
        self.speed.setValue(self._set_speed * 0.06)
        self.speed.setMaximumWidth(theme.ui_px(124))
        self.speed.setButtonSymbols(QDoubleSpinBox.ButtonSymbols.NoButtons)
        self.speed.setStyleSheet(f"QDoubleSpinBox {{ background: {theme.PANEL}; }} QLineEdit {{ background: transparent; border: none; }}")
        self.speed.valueChanged.connect(self._sync)
        self.confirm_speed_button = ControlButton("链速确认修改")
        self.sent_speed_hint = QLabel()
        self.sent_speed_hint.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.run_button = ControlButton("链条运行")
        self.stop_button = ControlButton("链条停止")
        self.motion_buttons = self._button_pair(self.run_button, self.stop_button)
        speed_entry = QWidget()
        speed_entry.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        speed_entry.setStyleSheet(f"background-color: {theme.PANEL};")
        speed_entry.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        controls = QHBoxLayout(speed_entry)
        controls.setContentsMargins(0, 0, theme.ui_px(8), 0)
        controls.setSpacing(theme.ui_px(8))
        controls.addWidget(QLabel("链速："))
        controls.addWidget(self.speed, 3)
        controls.addWidget(QLabel("m/min"))
        controls.addStretch(1)
        self.grid = QGridLayout()
        self.grid.setHorizontalSpacing(0)
        self.grid.setVerticalSpacing(theme.ui_px(6))
        self.grid.setColumnMinimumWidth(2, theme.ui_px(20))
        self.grid.addWidget(self.open_button, 0, 0)
        self.grid.addWidget(self.close_button, 0, 1)
        self.grid.addLayout(authority, 0, 3)
        self.grid.addWidget(speed_entry, 1, 0)
        self.grid.addWidget(self.confirm_speed_button, 1, 1)
        self.grid.addWidget(self.sent_speed_hint, 1, 3)
        self.grid.addWidget(self.direction_buttons, 2, 0, 1, 2)
        self.grid.addWidget(self.motion_buttons, 2, 3)
        self.content_layout.addLayout(self.grid)
        self._reference_buttons = reference_buttons
        for button in reference_buttons:
            button.installEventFilter(self)
        self._align_columns()
        self.open_button.clicked.connect(lambda: self._send("open"))
        self.close_button.clicked.connect(lambda: self._send("close"))
        self.forward_button.clicked.connect(lambda: self._select_direction("forward"))
        self.reverse_button.clicked.connect(lambda: self._select_direction("reverse"))
        self.confirm_speed_button.clicked.connect(lambda: self._send("set_speed", self._speed_mm_s()))
        self.run_button.clicked.connect(lambda: self._send(self._direction))
        self.stop_button.clicked.connect(lambda: self._send("stop"))
        self._sync()

    def _button_pair(self, first, second) -> QWidget:
        pair = QWidget()
        layout = QHBoxLayout(pair)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self._link_button_pair(pair, first, second)
        layout.addWidget(first, 1)
        layout.addWidget(second, 1)
        return pair

    @staticmethod
    def _link_button_pair(parent, first, second) -> None:
        group = QButtonGroup(parent)
        for button in (first, second):
            button.setCheckable(True)
            button.setStyleSheet(f"QPushButton:checked {{ background: #12613f; border-color: {theme.GREEN}; color: #ffffff; }}")
            group.addButton(button)

    def eventFilter(self, watched, event):
        if watched in self._reference_buttons and event.type() == QEvent.Type.Resize:
            self._align_columns()
        return super().eventFilter(watched, event)

    def _align_columns(self) -> None:
        left, right = self._reference_buttons
        half_left = left.width() // 2
        self.grid.setColumnStretch(0, max(1, half_left))
        self.grid.setColumnStretch(1, max(1, left.width() - half_left))
        self.grid.setColumnStretch(3, max(1, right.width()))

    def apply_state(self, state: UiState, available: bool, pending: bool = False) -> None:
        self._online = available and state.plc_connection_generation is not None
        if state.base.finished:
            self._motion_lock = "底座调整已锁定，请停止并重启软件"
        elif state.base.exclusive:
            self._motion_lock = "底座调整已接管，禁止运行链条"
        elif state.cleaning_mode:
            self._motion_lock = "清理模式已接管，禁止运行链条"
        elif pending:
            self._motion_lock = "等待模式切换确认，禁止运行链条"
        else:
            self._motion_lock = ""
        self._servo_ready = any(device.name == "伺服" and device.online for device in state.devices)
        self._control = state.manual_chain_control if self._online else 0
        self._stopped = state.chain_stopped
        self._set_speed = state.manual_chain_set_speed
        self._sent_speed = state.manual_chain_sent_speed
        if self._control & 1:
            self._direction = "forward" if self._control & 4 else "reverse"
        elif not self._online:
            self._direction = "forward"
        self._sync()

    def _sync(self) -> None:
        owned = bool(self._control & 1)
        running = bool(self._control & 2)
        available = self._online and self._servo_ready and not self._motion_lock
        can_edit = available and owned and not running
        (self.open_button if owned else self.close_button).setChecked(True)
        (self.forward_button if self._direction == "forward" else self.reverse_button).setChecked(True)
        (self.run_button if running else self.stop_button).setChecked(True)
        self.open_button.setEnabled(available and not owned)
        self.close_button.setEnabled(self._online and not self._motion_lock and owned and not running and self._stopped is True)
        self.direction_buttons.setEnabled(can_edit)
        can_set_speed = available and owned
        self.speed.setEnabled(can_set_speed)
        self.confirm_speed_button.setEnabled(can_set_speed and self._speed_mm_s() != self._set_speed)
        self.run_button.setEnabled(can_edit and self._stopped is True and self._set_speed > 0)
        self.stop_button.setEnabled(self._online and running)
        speed_text = "当前下发链速待通讯" if self._sent_speed is None else f"当前下发链速为 {self._sent_speed * 0.06:.2f} m/min"
        self.sent_speed_hint.setText(speed_text)
        self.sent_speed_hint.setToolTip(speed_text)
        if self._motion_lock:
            self.hint.setText(self._motion_lock)
        elif not self._online:
            self.hint.setText("等待 PLC 通讯")
        elif not self._servo_ready:
            self.hint.setText("伺服异常，正在停止链条，停稳后关闭控制权" if owned else "伺服异常，链条控制权已关闭")
        elif not owned:
            self.hint.setText("控制权请求已关闭")
        elif running:
            self.hint.setText("控制权请求已开启，已请求链条运行")
        elif self._stopped is not True:
            self.hint.setText("控制权请求已开启，等待 PLC 确认链条停止")
        else:
            self.hint.setText("控制权请求已开启，PLC 链条已停止")

    def _speed_mm_s(self) -> int:
        hundredths = round(self.speed.value() * 100)
        return (hundredths + 3) // 6  # 1 mm/s = 0.06 m/min，半单位向上取整。

    def _select_direction(self, direction: str) -> None:
        self._direction = direction
        self._send(f"select_{direction}")

    def _send(self, action: str, speed: int = 0) -> None:
        self._sync()
        try:
            if action in ("open", "forward", "reverse", "set_speed") and not authorize(self, self.controller):
                return
            if self._motion_lock and action != "stop":
                return
            self.controller.set_manual_chain_control(action, speed)
        except Exception as exc:
            self.hint.setText(str(exc))


class DeviceControlPage(QWidget):
    DEVICE_TYPES = ("in_rotate", "xn_side", "xn_updown", "H2D_XYservo") * 2
    DEVICE_NAMES = ("左侧内翻转轴", "左侧侧面云雀", "左侧顶底云雀", "左侧伺服二维", "右侧内翻转轴", "右侧侧面云雀", "右侧顶底云雀", "右侧伺服二维")

    def __init__(self, controller, parent=None):
        super().__init__(parent)
        self.controller = controller
        self._available = False
        self._last_mask = None
        self._state = UiState.empty(getattr(controller, "strategy_name", "frame_by_frame"))
        self._pending_mode: tuple[ControlButton, int] | None = None
        self._mode_timeout = QTimer(self)
        self._mode_timeout.setSingleShot(True)
        self._mode_timeout.timeout.connect(self._sync)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(-1, 0, -1, 0)
        panel = Panel("设备控制")
        panel.content_layout.setContentsMargins(theme.ui_px(14), theme.ui_px(8), theme.ui_px(14), theme.ui_px(8))
        panel.content_layout.setSpacing(theme.ui_px(6))
        title_item = panel.content_layout.itemAt(0)
        title_label = title_item.widget() if title_item is not None else None
        if isinstance(title_label, QLabel):
            title_label.setStyleSheet(f"font-weight: 700; color: {theme.CYAN};")
        self.device_grid = QGridLayout()
        self.device_grid.setHorizontalSpacing(theme.ui_px(20))
        self.device_grid.setVerticalSpacing(theme.ui_px(5))
        switches = QGridLayout()
        switches.setHorizontalSpacing(theme.ui_px(20))
        switches.setVerticalSpacing(theme.ui_px(5))
        switches.setColumnStretch(0, 1)
        switches.setColumnStretch(1, 1)
        self.auto_mode_button, self.auto_hint = self._add_switch(switches, 0, "点动模式", self._toggle_auto)
        self.enable_button, self.enable_hint = self._add_switch(switches, 1, "设备总使能", self._send)
        self.enable_hint.setStyleSheet("color: #ffffff;")
        self.cleaning_mode_button, self.cleaning_hint = self._add_switch(switches, 2, "清理模式", self._toggle_cleaning)
        self.base_adjustment_button, self.base_hint = self._add_switch(switches, 3, "设备底座调整", self._toggle_base)
        self.device_grid.addLayout(switches, 0, 0, 1, 2)
        for column, title in enumerate(("左侧设备", "右侧设备")):
            label = QLabel(title)
            label.setStyleSheet(f"font-weight: 700; color: {theme.CYAN};")
            self.device_grid.addWidget(label, 1, column)
            self.device_grid.setColumnStretch(column, 1)
        self.device_buttons = []
        devices_per_side = len(self.DEVICE_NAMES) // 2
        for index, name in enumerate(self.DEVICE_NAMES):
            button = ControlButton(name)
            button.setCheckable(True)
            button.clicked.connect(self._send)
            self.device_buttons.append(button)
            self.device_grid.addWidget(button, index % devices_per_side + 2, index // devices_per_side)
        panel.content_layout.addLayout(self.device_grid)
        # 窗口高度不足时仅滚动设备区，链条停止按钮始终可见。
        self.device_scroll = QScrollArea()
        self.device_scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        self.device_scroll.setWidgetResizable(True)
        self.device_scroll.setWidget(panel)
        self.device_scroll.verticalScrollBar().rangeChanged.connect(self._align_device_columns)
        layout.addWidget(self.device_scroll, 1)
        self.chain_control_panel = ChainControlPanel(controller, (self.device_buttons[0], self.device_buttons[devices_per_side]))
        layout.addWidget(self.chain_control_panel)
        layout.addStretch()
        self._sync()

    def showEvent(self, event):
        super().showEvent(event)
        # 页面显示时主窗口主题已生效，按按钮实际尺寸确定设备区高度。
        panel = self.device_scroll.widget()
        if panel is not None:
            self.device_scroll.setMaximumHeight(panel.minimumSizeHint().height())

    def _align_device_columns(self, minimum: int, maximum: int) -> None:
        # 滚动条占用右侧留白，按钮仍与下方链条控制列对齐。
        panel = self.device_scroll.widget()
        if isinstance(panel, Panel):
            margins = panel.content_layout.contentsMargins()
            bar_width = self.device_scroll.verticalScrollBar().sizeHint().width() if maximum > minimum else 0
            margins.setRight(max(0, margins.left() - bar_width))
            panel.content_layout.setContentsMargins(margins)

    @staticmethod
    def _add_switch(grid: QGridLayout, row: int, title: str, callback) -> tuple[ControlButton, QLabel]:
        button = ControlButton(title)
        button.setCheckable(True)
        button.clicked.connect(callback)
        hint = QLabel()
        hint.setWordWrap(True)
        grid.addWidget(button, row, 0)
        grid.addWidget(hint, row, 1)
        return button, hint

    def _auto_status(self) -> tuple[bool, str]:
        if not self._available or self._state.plc_connection_generation is None:
            return False, "等待 PLC 通讯"
        if self._state.cleaning_mode:
            return False, "清理期间保持自动模式和设备总使能"
        if self._state.base.exclusive:
            return False, "当前无法切换模式"
        if self.enable_button.isChecked():
            return False, "请先关闭设备总使能，再切换到点动模式"
        return True, "点击切换到点动模式" if self._state.pc_auto_mode else "点击切换到自动模式"

    def _cleaning_status(self) -> tuple[bool, str]:
        state = self._state
        if not self._available or state.plc_connection_generation is None:
            return False, "等待 PLC 通讯"
        movement = "全部 X 轴移至最大限位，其余轴保持原位"
        if state.cleaning_mode:
            if state.cleaning_returning:
                return False, "全部 X 轴收回中，在安全位停稳后退出，其余轴保持原位"
            return True, f"清理已中止，{state.cleaning_error}，请关闭清理模式" if state.cleaning_error else movement
        if state.base.exclusive:
            return False, "底座调整期间无法开启清理模式"
        if not state.pc_auto_mode or not self.enable_button.isChecked():
            return False, "请先在自动模式下开启设备总使能"
        if not state.chain_stop_confirmed:
            return False, "请先停止链条并等待停稳"
        if state.cleaning_error:
            return False, state.cleaning_error
        if state.cleaning_return_complete:
            return True, "全部 X 轴收回完成，清理模式已关闭"
        return True, f"开启后{movement}"

    def _base_status(self) -> tuple[bool, str]:
        base = self._state.base
        if base.finished:
            return False, base.message or "底座调整已锁定，请停止并重启软件"
        if not self._available or self._state.plc_connection_generation is None:
            return False, "等待 PLC 通讯"
        if base.adjusting:
            return True, base.ready_error or base.message or "已开启，请前往底座控制"
        if self._state.cleaning_mode:
            return False, "请等待清理模式退出" if self._state.cleaning_returning else "请先关闭清理模式"
        if getattr(self.controller, "control_type", 2) in (1, 3):
            return False, "底座调整需要实时激光采集"
        if not self.enable_button.isChecked() or not self._state.pc_auto_mode:
            return False, "请先在自动模式下开启设备总使能"
        if not self._state.chain_stop_confirmed:
            return False, "请先停止链条并等待停稳"
        return True, base.message or "开启后暂停自动规划，全部 X 轴回安全位"

    def _enable_status(self) -> tuple[bool, str]:
        if self._state.base.finished:
            return False, "链条和设备已锁定，请停止并重启软件"
        if not self._available:
            return False, "等待 PLC 通讯"
        if self._state.base.exclusive or self._state.cleaning_mode:
            return False, "仅保留总使能，自动规划已暂停"
        if self.enable_button.isChecked():
            can_close = self._state.all_devices_safe and not any(b.isChecked() for b in self.device_buttons)
            if not self._state.all_devices_safe and self._state.unsafe_device_axes:
                devices = []
                for sn, axes in self._state.unsafe_device_axes:
                    name = self.DEVICE_NAMES[sn] if 0 <= sn < len(self.DEVICE_NAMES) else f"SN {sn}"
                    devices.append(f"{name} {'、'.join(axis.upper() for axis in axes)} 轴")
                return False, f"{'；'.join(devices)}未回安全位，无法关闭使能"
            return can_close, "设备已全部关闭并安全回位，可关闭使能" if can_close else "设备未全部关闭并安全回位，无法关闭使能"
        return (True, "自动模式可开启使能") if self._state.pc_auto_mode else (False, "点动模式无法使能")

    def _toggle_auto(self, checked: bool) -> None:
        self._request_mode(self.auto_mode_button, self.auto_hint, checked, self.controller.set_pc_auto_mode)

    def _toggle_cleaning(self, checked: bool) -> None:
        self._request_mode(self.cleaning_mode_button, self.cleaning_hint, checked, self.controller.set_cleaning_mode)

    def _toggle_base(self, checked: bool) -> None:
        self._request_mode(self.base_adjustment_button, self.base_hint, checked, self.controller.set_base_adjustment)

    def _request_mode(self, button: ControlButton, hint: QLabel, checked: bool, send: Callable[[bool], int]) -> None:
        # 收到回执前保持原显示，授权期间重新连接或条件变化时取消本次请求。
        button.setChecked(not checked)
        generation = self._state.plc_connection_generation
        try:
            if checked and not authorize(self, self.controller):
                return
            if generation != self._state.plc_connection_generation or not button.isEnabled() or button.isChecked() == checked:
                return
            self._pending_mode = (button, send(checked))
            self._mode_timeout.start(5000)
            self.chain_control_panel.apply_state(self._state, self._available, pending=True)
            self._sync()
        except Exception as exc:
            hint.setText(str(exc))

    def _devices_locked(self) -> bool:
        state = self._state
        return not self._available or state.base.exclusive or state.cleaning_mode or self._pending_mode is not None

    def _sync(self):
        state = self._state
        auto = self._available and state.pc_auto_mode
        cleaning = self._available and state.cleaning_mode
        enabled = self.enable_button.isChecked()
        switches = (
            (self.auto_mode_button, self.auto_hint, auto, self._auto_status()),
            (self.enable_button, self.enable_hint, enabled, self._enable_status()),
            (self.cleaning_mode_button, self.cleaning_hint, cleaning, self._cleaning_status()),
            (self.base_adjustment_button, self.base_hint, state.base.adjusting and not state.base.finished, self._base_status()),
        )
        pending = self._pending_mode[0] if self._pending_mode is not None else None
        unlocked = auto and enabled and not self._devices_locked()
        signature = (switches, pending, self._mode_timeout.isActive(), unlocked, tuple(b.isChecked() for b in self.device_buttons))
        if signature == getattr(self, "_last_sync_signature", None):
            return
        self.auto_mode_button.setText("自动模式" if auto else "点动模式")
        for button, hint, checked, (can_toggle, message) in switches:
            button.setChecked(checked)
            button.setEnabled(can_toggle and pending is None)
            if button is pending:
                message = "等待模式切换确认" if self._mode_timeout.isActive() else "模式切换确认超时，请安全停止后重新启动"
            hint.setText(message)
        for button in self.device_buttons:
            if not enabled:
                button.setChecked(False)
            button.setEnabled(unlocked)
        for button in (self.auto_mode_button, self.enable_button, self.cleaning_mode_button, self.base_adjustment_button, *self.device_buttons):
            button.setStyleSheet(f"background: #12613f; border-color: {theme.GREEN}; color: #ffffff;" if button.isChecked() else "")
        self._last_sync_signature = signature

    def _send(self):
        try:
            if not self._available:
                raise RuntimeError("PLC 未连接或正在停止")
            generation = self._state.plc_connection_generation
            if not authorize(self, self.controller) or generation != self._state.plc_connection_generation or self._devices_locked():
                self._set_mask(self._last_mask or 0)
                return
            mask = 0
            if self.enable_button.isChecked():
                mask = 1 | sum(1 << i for i, b in enumerate(self.device_buttons, 1) if b.isChecked())
            validate_enable_transition(self._last_mask or 0, mask, self._state.pc_auto_mode, self._state.all_devices_safe)
            self.controller.set_device_enable_mask(mask)
            self._last_mask = mask
            self._sync()
        except Exception as exc:
            self._set_mask(self._last_mask or 0)
            self.enable_hint.setText(str(exc))

    def _set_mask(self, mask):
        self.enable_button.setChecked(bool(mask & 1))
        for i, button in enumerate(self.device_buttons, 1):
            button.setChecked(bool(mask & (1 << i)))
        self._sync()

    def apply_state(self, state: UiState):
        previous_generation = self._state.plc_connection_generation
        self._state = state
        self._available = state.running and not state.stopping and any(d.name == "PLC" and d.online for d in state.devices)
        if self._pending_mode is not None:
            button, request_id = self._pending_mode
            confirmed = state.base.mode_request_id if button is self.base_adjustment_button else state.mode_request_id
            if not self._available or state.base.finished or state.plc_connection_generation != previous_generation or confirmed >= request_id:
                self._pending_mode = None
                self._mode_timeout.stop()
        self.chain_control_panel.apply_state(state, self._available, pending=self._pending_mode is not None)
        mask = state.device_enable_mask if self._available and not state.base.finished else 0
        if state.cleaning_mode or state.base.exclusive:
            mask &= 1
        if mask != self._last_mask or not self._available:
            self._last_mask = mask
            self._set_mask(mask)
        self._sync()


class SprayFunctionSelector(QWidget):
    """先标记要替换的功能，再点选新功能，保留另一项。"""

    def __init__(self):
        super().__init__()
        self.boxes: dict[str, QCheckBox] = {}
        self._pending: str | None = None
        self.setStyleSheet(f"QCheckBox::indicator:unchecked {{ border: 1px solid {theme.LINE}; border-radius: 3px; }} QCheckBox:checked {{ color: {theme.CYAN}; }}")
        layout = QGridLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(QLabel("喷涂功能（必选两项）"), 0, 0)
        for column, (key, label) in enumerate(SPRAY_FUNCTION_LABELS.items(), 1):
            box = QCheckBox(label)
            box.clicked.connect(lambda checked, name=key: self._replace(name, checked))
            self.boxes[key] = box
            layout.addWidget(box, 0, column)
        self.hint = QLabel()
        self.hint.setWordWrap(True)
        layout.addWidget(self.hint, 1, 0, 1, len(self.boxes) + 1)

    def load(self, config: dict) -> None:
        selected = resolve_spray_functions(config.get("spray_functions", DEFAULT_SPRAY_FUNCTIONS))
        for name, box in self.boxes.items():
            box.setChecked(name in selected)
        self._set_pending(None)
        self.show()

    def _set_pending(self, name: str | None) -> None:
        self._pending = name
        for key, box in self.boxes.items():
            box.setStyleSheet(f"color: {theme.ORANGE}; font-weight: 700;" if key == name else "")
        if name is None:
            self.hint.setText("更换时，先点要替换的已选项，再点新项。修改后点击保存才生效。")
        else:
            self.hint.setText(f"请选择新项替换「{SPRAY_FUNCTION_LABELS[name]}」，再次点击原项可取消。")

    def _replace(self, name: str, checked: bool) -> None:
        if not checked:
            self.boxes[name].setChecked(True)
            self._set_pending(None if self._pending == name else name)
        elif self._pending is None:
            self.boxes[name].setChecked(False)
            self.hint.setText("已选两项，请先点击要替换的已选项。")
        else:
            self.boxes[self._pending].setChecked(False)
            self._set_pending(None)

    def selected_functions(self) -> list[str]:
        if self._pending is not None:
            raise ValueError("请先完成或取消喷涂功能替换")
        selected = [name for name, box in self.boxes.items() if box.isChecked()]
        resolve_spray_functions(selected)
        return selected


@dataclass
class _DeviceDraft:
    edits: dict[tuple[int, str], str]
    spray_functions: tuple[str, ...] | None
    tab: int


class DeviceConfigurationPage(QWidget):
    """设备切换时按策略、设备保留未保存的输入，运行状态刷新不覆盖编辑框。"""

    def __init__(self, controller, parent=None):
        super().__init__(parent)
        self.controller = controller
        self.strategy_name = getattr(controller, "strategy_name", "complete_workpiece")
        self.fields: dict[str, QLineEdit] = {}
        self.flat_fields: dict[str, QLineEdit] = {}
        self._drafts: dict[tuple[str, int], _DeviceDraft] = {}
        self._loaded_sn = None
        self._loaded_strategy = None
        self._config_loaded = False
        self._running = getattr(controller, "running", None)
        self._stopping = False
        self._base_locked = False
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(theme.ui_px(16))
        self.selected_device_sn = None
        self.device_buttons = {}
        self.device_sidebar = QWidget()
        self.device_sidebar.setFixedWidth(theme.ui_px(190))
        sidebar_layout = QVBoxLayout(self.device_sidebar)
        sidebar_layout.setContentsMargins(0, 0, 0, 0)
        self.device_grid = QGridLayout()
        self.device_grid.setVerticalSpacing(theme.ui_px(8))
        sidebar_layout.addLayout(self.device_grid)
        sidebar_layout.addStretch(1)
        layout.addWidget(self.device_sidebar)
        editor = QVBoxLayout()
        layout.addLayout(editor, 1)
        self.parameter_title = QLabel("设备参数")
        self.parameter_title.setStyleSheet(f"font-weight: 700; font-size: {theme.ui_px(16)}px; color: {theme.CYAN};")
        editor.addWidget(self.parameter_title)
        self.spray_selector = SprayFunctionSelector()
        for box in self.spray_selector.boxes.values():
            box.clicked.connect(self._update_title)
        editor.addWidget(self.spray_selector)
        self.tabs = QTabWidget()
        editor.addWidget(self.tabs, 1)
        footer = QHBoxLayout()
        self.save_result = QLabel("参数可直接修改，点击保存才生效")
        self.save_result.setStyleSheet("color: #ffffff;")
        self.save_result.setWordWrap(True)
        self.save_button = ControlButton("保存设备参数", "primary")
        self.save_button.clicked.connect(self._save_device)
        if getattr(self.controller, "preview_mode", False):
            self.save_button.setEnabled(False)
            self.save_result.setText("预览模式：设备参数只读，不会写入生产配置。")
        footer.addWidget(self.save_result, 1)
        footer.addWidget(self.save_button)
        editor.addLayout(footer)
        self._reload_devices()

    def _reload_devices(self) -> None:
        from model.utils.MachineConfiguration import list_machine_devices

        self._remember_draft()
        previous_sn = self.selected_device_sn
        self.selected_device_sn = None
        self.parameter_title.setText("设备参数")
        self.device_buttons = {}
        while self.device_grid.count():
            item = self.device_grid.takeAt(0)
            widget = item.widget() if item is not None else None
            if widget is not None:
                widget.deleteLater()
        self._config_loaded = False
        self.spray_selector.hide()
        self._clear_tabs()
        self.fields = {}
        self.flat_fields = {}
        self._sync_edit_controls()
        try:
            devices = list_machine_devices(self.strategy_name, config_dir=getattr(self.controller, "config_dir", None))
            for index, (sn, machine_type) in enumerate(devices):
                standard = 0 <= sn < len(DeviceControlPage.DEVICE_TYPES) and machine_type == DeviceControlPage.DEVICE_TYPES[sn]
                name = DeviceControlPage.DEVICE_NAMES[sn] if standard else f"SN {sn} · {machine_type}"
                button = ControlButton(name)
                button.setCheckable(True)
                button.clicked.connect(lambda checked=False, device_sn=sn: self._select_device(device_sn))
                self.device_buttons[sn] = button
                self.device_grid.addWidget(button, index, 0)
        except Exception as exc:
            self.save_result.setText(f"读取设备列表失败：{exc}")
        if self.device_buttons:
            self._select_device(previous_sn if previous_sn in self.device_buttons else next(iter(self.device_buttons)))

    def _select_device(self, sn):
        if self._config_loaded and sn == self._loaded_sn and self.strategy_name == self._loaded_strategy:
            self.device_buttons[sn].setChecked(True)
            return
        self.selected_device_sn = sn
        for device_sn, button in self.device_buttons.items():
            selected = device_sn == sn
            button.setChecked(selected)
            button.setStyleSheet(f"QPushButton {{ border: 2px solid {theme.CYAN}; background: #0d6174; color: #ffffff; font-weight: 700; }}" if selected else "")
        self.parameter_title.setText(f"{self.device_buttons[sn].text()}设备参数")
        self._load_device()

    def _clear_tabs(self) -> None:
        while self.tabs.count():
            tab = self.tabs.widget(0)
            self.tabs.removeTab(0)
            if tab is not None:
                tab.deleteLater()

    def _current_text(self) -> dict[tuple[int, str], str]:
        return {(tab, key): field.text() for tab, fields in enumerate((self.fields, self.flat_fields)) for key, field in fields.items()}

    def _current_spray(self) -> tuple[str, ...]:
        return tuple(name for name, box in self.spray_selector.boxes.items() if box.isChecked()) if not self.spray_selector.isHidden() else ()

    def _mark_saved(self) -> None:
        self._saved_text = self._current_text()
        self._saved_spray = self._current_spray()
        self._update_title()

    def _update_title(self) -> None:
        if not self._config_loaded:
            return
        changed = self._current_text() != self._saved_text or self._current_spray() != self._saved_spray
        name = self.device_buttons[self.selected_device_sn].text()
        self.parameter_title.setText(f"{name}设备参数" + ("（未保存）" if changed else ""))
        if changed and self.save_button.isEnabled():
            self.save_result.setStyleSheet("color: #ffffff;")
            self.save_result.setText("修改尚未保存。" + (self._update_timing() if self._running and self.strategy_name != "continuous_bidirectional" else "点击保存后生效。"))

    def _remember_draft(self) -> None:
        if not self._config_loaded or self._loaded_sn is None or self._loaded_strategy is None:
            return
        edits = {key: text for key, text in self._current_text().items() if text != self._saved_text[key]}
        spray = self._current_spray()
        if edits or spray != self._saved_spray:
            self._drafts[self._loaded_strategy, self._loaded_sn] = _DeviceDraft(edits, spray if spray != self._saved_spray else None, self.tabs.currentIndex())

    def _restore_draft(self, sn: int) -> None:
        draft = self._drafts.pop((self.strategy_name, sn), None)
        if draft is None:
            return
        for (tab, key), text in draft.edits.items():
            field = (self.fields, self.flat_fields)[tab].get(key)
            if field is not None:
                field.setText(text)
        if draft.spray_functions and not self.spray_selector.isHidden():
            self.spray_selector.load({"spray_functions": draft.spray_functions})
        self.tabs.setCurrentIndex(draft.tab)
        self._update_title()

    def _load_device(self) -> None:
        from model.utils.MachineConfiguration import load_machine_config_for_ui
        from view.MachineConfigSchema import parameter_order

        self._remember_draft()
        self._clear_tabs()
        self.spray_selector.hide()
        self.fields = {}
        self.flat_fields = {}
        self._config_loaded = False
        self._sync_edit_controls()
        sn = self.selected_device_sn
        if sn is None:
            return
        try:
            config = load_machine_config_for_ui(sn, self.strategy_name, config_dir=getattr(self.controller, "config_dir", None))
            if not config.get("type"):
                raise ValueError(f"SN {sn} 缺少设备类型")
            if config["type"] == "xn_updown":
                self.spray_selector.load(config)
        except Exception as exc:
            self.save_result.setText(f"读取配置失败：{exc}")
            return
        order = parameter_order(sn, config, self.strategy_name)
        flat_order = parameter_order(sn, config, self.strategy_name, flat=True)
        self._add_config_tab("柜体参数" if flat_order else "参数", config, self.fields, order)
        if flat_order:
            flat = {**config, **(config.get("flat") or {})}
            self._add_config_tab("平板参数", flat, self.flat_fields, flat_order)
        self._loaded_sn = sn
        self._loaded_strategy = self.strategy_name
        self._config_loaded = bool(self.fields)
        self._mark_saved()
        self._restore_draft(sn)
        self._sync_edit_controls()

    def _update_timing(self) -> str:
        if self.strategy_name == "complete_workpiece":
            return "新入队的工件使用新参数，已入队工件沿用原参数。"
        if self.strategy_name == "frame_by_frame":
            return "控制进程收到更新后，下一帧使用新参数。"
        return "更新已加入控制队列。"

    def _sync_edit_controls(self) -> None:
        preview = getattr(self.controller, "preview_mode", False)
        editable = self._config_loaded and not preview and not self._stopping
        for field in (*self.fields.values(), *self.flat_fields.values()):
            field.setReadOnly(not editable)
        self.spray_selector.setEnabled(editable)
        self.save_button.setEnabled(editable and not self._base_locked)
        if not self._config_loaded:
            return
        self.save_result.setStyleSheet("color: #ffffff;")
        if preview:
            self.save_result.setText("预览模式：设备参数只读，不会写入生产配置。")
        elif self._stopping:
            self.save_result.setText("正在停止，请等待停止完成后修改参数。")
        elif self._base_locked:
            self.save_result.setText("底座调整期间可暂存编辑，退出调整或按提示重启后再保存。")
        elif self._running and self.strategy_name in ("frame_by_frame", "complete_workpiece"):
            self.save_result.setText("运行中可修改并保存。" + self._update_timing())
        else:
            self.save_result.setText("参数可直接修改，点击保存才生效")

    def _add_config_tab(self, title: str, config: dict, target: dict[str, QLineEdit], order: list[tuple[str, str]]) -> None:
        content = QWidget()
        form = QGridLayout(content)
        form.setHorizontalSpacing(theme.ui_px(12))
        form.setVerticalSpacing(theme.ui_px(4))
        rows = len(order)
        for index, (key, label) in enumerate(order):
            default = config.get("x_status_offset", 100) if key in ("front_status_offset", "after_status_offset") else ""
            field = QLineEdit(str(config.get(key, default)))
            field.textEdited.connect(self._update_title)
            field.setStyleSheet(f"padding: {theme.ui_px(4)}px;")
            field.setMinimumWidth(0)
            field.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            row = index
            caption = QLabel(label)
            caption.setWordWrap(False)
            caption.setMinimumWidth(caption.sizeHint().width())
            form.addWidget(caption, row, 0)
            form.addWidget(field, row, 1)
            form.setColumnStretch(1, 1)
            target[key] = field
        form.setRowStretch(rows, 1)
        scroller = QScrollArea()
        scroller.setWidgetResizable(True)
        scroller.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroller.setWidget(content)
        self.tabs.addTab(scroller, title)

    def _read_parameters(self, tab: int, fields: dict[str, QLineEdit]) -> dict[str, int]:
        values = {}
        for key, field in fields.items():
            label = PARAM_LABELS.get(key, key)
            try:
                value = int(field.text().strip())
                if key in MACHINE_OFFSET_KEYS and normalize_offset_value(value) != value:
                    raise ValueError
            except ValueError as exc:
                self.tabs.setCurrentIndex(tab)
                field.setFocus()
                expected = "正整数" if key in MACHINE_OFFSET_KEYS else "整数"
                raise ValueError(f"请为{self.tabs.tabText(tab)}中的「{label}」输入{expected}") from exc
            values[key] = value
        return values

    def _save_device(self) -> None:
        from model.utils.MachineConfiguration import RuntimeConfigUpdateError, save_machine_config_from_ui
        try:
            if not self.save_button.isEnabled() or getattr(self.controller, "preview_mode", False) or getattr(self.controller, "base_mode_pending", False) is True:
                return
            target = (self._loaded_sn, self._loaded_strategy, tuple(self.fields.values()), tuple(self.flat_fields.values()))
            if self._loaded_sn != self.selected_device_sn or self._loaded_strategy != self.strategy_name:
                raise ValueError("设备或策略已改变，请重新选择设备")
            if not authorize(self, self.controller):
                self.save_result.setText("未获得保存授权，修改尚未保存。")
                return
            current = (self._loaded_sn, self._loaded_strategy, tuple(self.fields.values()), tuple(self.flat_fields.values()))
            if not self.save_button.isEnabled() or target != current or self._loaded_sn != self.selected_device_sn or self._loaded_strategy != self.strategy_name:
                raise ValueError("运行或设备状态已改变，请重新选择设备后保存")
            if getattr(self.controller, "base_mode_pending", False) is True:
                raise ValueError("请等待 PLC 确认底座调整开关")
            if self._loaded_sn is None:
                raise ValueError("尚未选择设备")
            values: dict[str, int | list[str] | dict[str, int]] = {**self._read_parameters(0, self.fields)}
            if not self.spray_selector.isHidden():
                values["spray_functions"] = self.spray_selector.selected_functions()
            if self.flat_fields:
                values["flat"] = self._read_parameters(1, self.flat_fields)
            control_queue = getattr(self.controller, "control_queue", None) if self._running is not False else None
            save_machine_config_from_ui(self._loaded_sn, values, control_queue=control_queue, strategy_name=self.strategy_name,
                                        config_dir=getattr(self.controller, "config_dir", None))
            self._mark_saved()
            self.save_result.setText("设备参数已保存。" + self._update_timing() if control_queue is not None else "设备参数已保存，将在下次启动时加载。")
            self.save_result.setStyleSheet(f"color: {theme.GREEN};")
        except RuntimeConfigUpdateError as exc:
            self.save_result.setText(str(exc))
            self.save_result.setStyleSheet(f"color: {theme.RED};")
        except Exception as exc:
            self.save_result.setText(f"保存失败：{exc}")
            self.save_result.setStyleSheet(f"color: {theme.RED};")

    def apply_state(self, state: UiState) -> None:
        status = (state.running, state.stopping, state.base.exclusive or getattr(self.controller, "base_mode_pending", False) is True)
        if status != (self._running, self._stopping, self._base_locked):
            self._running, self._stopping, self._base_locked = status
            self._sync_edit_controls()
        if self.strategy_name != state.strategy_name:
            self.strategy_name = state.strategy_name
            self._reload_devices()
