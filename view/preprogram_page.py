"""按设备和柜型编辑一组轨迹。保存只写入数据库，启动快照始终只读。"""

from copy import deepcopy
from pathlib import Path

from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtWidgets import QComboBox, QFrame, QGridLayout, QHBoxLayout, QLabel, QLineEdit, QListWidget, QMessageBox, QScrollArea
from PySide6.QtWidgets import QSizePolicy, QStackedWidget, QVBoxLayout, QWidget

from model.preprogram.PreProgramRepository import Program
from model.preprogram.ProgramParameters import Parameter, ParameterError, ProgramParameters, STEP_COUNT, cabinet_numbers
from model.utils.MachineConfiguration import list_machine_devices, load_machine_config_for_ui
from model.utils.TomlLoader import TomlLoader
from view import theme
from view.auth import authorize
from view.pages import DeviceControlPage
from view.theme import ui_px
from view.widgets import ControlButton, Panel


def _heading(text: str) -> QLabel:
    label = QLabel(text)
    label.setStyleSheet(f"color: {theme.CYAN}; font-weight: 700; font-size: {ui_px(15)}px;")
    return label


def _number_edit(field: Parameter) -> QLineEdit:
    edit = QLineEdit()
    edit.setAlignment(Qt.AlignmentFlag.AlignCenter)
    edit.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
    edit.setMinimumWidth(ui_px(58))
    edit.setMaxLength(12)
    edit.setStyleSheet(f"padding: {ui_px(3)}px;")
    edit.setAccessibleName(field.label)
    edit.setToolTip(f"{field.label}  {field.minimum} ～ {field.maximum}")
    return edit


def _toggle_button(label: str) -> ControlButton:
    button = ControlButton(label)
    button.setCheckable(True)
    button.setStyleSheet(f"QPushButton {{ padding: {ui_px(4)}px {ui_px(9)}px; }} QPushButton:checked {{ background: #12613f; border-color: {theme.GREEN}; color: white; }}")
    return button


class ProgramEditor(QWidget):
    """复用一个步骤表单，切换步骤时保留尚未通过校验的输入。"""

    def __init__(self, parameters: ProgramParameters, program: Program, changed):
        super().__init__()
        self.parameters = parameters
        self.program = deepcopy(program)
        self.changed = changed
        self.common_fields = {key: _number_edit(field) for key, field in parameters.common.items()}
        self.inputs = {key: _number_edit(field) for key, field in parameters.inputs.items()}
        self.buttons = {}
        self.sections = QListWidget()
        self.sections.setFixedWidth(ui_px(134))
        self.sections.setStyleSheet(f"QListWidget::item {{ padding: {ui_px(6)}px {ui_px(9)}px; }}")
        self.sections.addItem("公共参数")
        for step in program["steps"]:
            self.sections.addItem(self._step_label(step))
        self.form = QStackedWidget()
        self.form.addWidget(self._common_form())
        self.form.addWidget(self._step_form())
        self.scroll_area = QScrollArea()
        self.scroll_area.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll_area.setWidgetResizable(True)
        self.scroll_area.setWidget(self.form)
        body = QHBoxLayout(self)
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(ui_px(10))
        body.addWidget(self.sections)
        body.addWidget(self.scroll_area, 1)
        self.sections.currentRowChanged.connect(self._show_section)
        self.sections.setCurrentRow(1)
        for key, edit in self.common_fields.items():
            edit.setText(str(program["common"][key]))
            edit.textChanged.connect(lambda text, name=key: self._edit_number(self.program["common"], name, text))
        for key, edit in self.inputs.items():
            edit.textChanged.connect(lambda text, name=key: self._edit_number(self.current_step["inputs"], name, text))
        for key, button in self.buttons.items():
            button.toggled.connect(lambda checked, name=key: self._toggle(name, checked))

    @property
    def current_step(self) -> dict:
        return self.program["steps"][self.sections.currentRow() - 1]

    @staticmethod
    def _step_label(step: dict) -> str:
        return f"轨迹 {step['step_number']:02d}" + ("   已启用" if step["buttons"]["spray_enable"] else "")

    def _show_section(self, row: int) -> None:
        self.form.setCurrentIndex(int(row > 0))
        bar = self.scroll_area.verticalScrollBar()
        if bar is not None:
            bar.setValue(0)
        if row <= 0:
            return
        step = self.current_step
        self.step_title.setText(f"轨迹 {row:02d}")
        for key, edit in self.inputs.items():
            with QSignalBlocker(edit):
                edit.setText(str(step["inputs"][key]))
        for key, button in self.buttons.items():
            with QSignalBlocker(button):
                button.setChecked(step["buttons"][key])

    def _edit_number(self, target: dict, key: str, text: str) -> None:
        text = text.strip()
        target[key] = int(text) if text.removeprefix("-").isdecimal() else text
        self.changed()

    def _toggle(self, key: str, checked: bool) -> None:
        self.current_step["buttons"][key] = checked
        if checked and "slow_return_enable" in self.buttons:
            if key == "track_enable":
                self.buttons["slow_return_enable"].setChecked(False)
            elif key == "slow_return_enable":
                self.buttons["track_enable"].setChecked(False)
        if key == "spray_enable":
            item = self.sections.currentItem()
            if item is not None:
                item.setText(self._step_label(self.current_step))
        self.changed()

    def highlight(self, error: ParameterError) -> None:
        self.sections.setCurrentRow(error.step)
        fields = self.inputs if error.step else self.common_fields
        field = fields.get(error.key)
        if field is not None:
            self.scroll_area.ensureWidgetVisible(field)
            field.setFocus()
            field.selectAll()

    def _common_form(self) -> Panel:
        panel = Panel()
        layout = panel.content_layout
        layout.addWidget(_heading("公共参数"))
        layout.addWidget(QLabel(f"本设备当前程序的 {STEP_COUNT} 条轨迹共用以下参数"))
        axes = QGridLayout()
        for col, text in enumerate(("轴", "待机位置", "单位", "定位速度", "单位")):
            axes.addWidget(QLabel(text), 0, col, Qt.AlignmentFlag.AlignCenter)
        for row, prefix in enumerate(self.parameters.groups, 1):
            unit = "°" if prefix == "r" else "mm"
            axes.addWidget(QLabel(prefix.upper()), row, 0, Qt.AlignmentFlag.AlignCenter)
            axes.addWidget(self.common_fields[f"{prefix}_standby_position"], row, 1)
            axes.addWidget(QLabel(unit), row, 2, Qt.AlignmentFlag.AlignCenter)
            axes.addWidget(self.common_fields[f"{prefix}_locate_speed"], row, 3)
            axes.addWidget(QLabel(f"{unit}/s"), row, 4, Qt.AlignmentFlag.AlignCenter)
        axes.setColumnStretch(1, 1)
        axes.setColumnStretch(3, 1)
        layout.addLayout(axes)
        layout.addSpacing(ui_px(12))
        layout.addWidget(_heading("输送定位"))
        offsets = QGridLayout()
        for row, key in enumerate(("z_early_start", "z_delayed_end", "z_slow_return_speed")):
            if key in self.common_fields:
                unit = "mm/s" if key == "z_slow_return_speed" else "mm"
                offsets.addWidget(QLabel(f"{self.parameters.common[key].label} ({unit})"), row, 0)
                offsets.addWidget(self.common_fields[key], row, 1)
        layout.addLayout(offsets)
        layout.addStretch()
        return panel

    def _step_form(self) -> Panel:
        panel = Panel()
        layout = panel.content_layout
        layout.setContentsMargins(ui_px(12), ui_px(8), ui_px(12), ui_px(8))
        layout.setSpacing(ui_px(7))
        options = QHBoxLayout()
        self.step_title = _heading("")
        options.addWidget(self.step_title)
        options.addStretch()
        for key, title in (("spray_enable", "启用喷涂"), ("track_enable", "跟踪"), ("slow_return_enable", "慢回")):
            if key in self.parameters.buttons:
                button = _toggle_button(title)
                self.buttons[key] = button
                options.addWidget(button)
        layout.addLayout(options)
        window = QHBoxLayout()
        for key in ("start", "end"):
            window.addWidget(QLabel(f"{self.parameters.inputs[key].label} (mm)"))
            window.addWidget(self.inputs[key], 1)
        layout.addLayout(window)
        guns = QHBoxLayout()
        guns.addWidget(QLabel("喷枪"))
        for number in range(1, self.parameters.gun_count + 1):
            gun = _toggle_button(str(number))
            gun.setAccessibleName(f"喷枪 {number}")
            self.buttons[f"gun_{number}"] = gun
            guns.addWidget(gun, 1)
        if self.parameters.gun_count < 8:
            guns.addStretch(8 - self.parameters.gun_count)
        layout.addLayout(guns)
        groups = QGridLayout()
        groups.setSpacing(ui_px(3))
        for index, (prefix, axes) in enumerate(self.parameters.groups.items()):
            if prefix != "z":
                self._add_axis_fields(groups, index * 4, prefix, axes)
        layout.addLayout(groups)
        layout.addStretch()
        return panel

    def _add_axis_fields(self, grid: QGridLayout, col: int, prefix: str, axes: list[str]) -> None:
        unit = "°" if prefix == "r" else "mm"
        if col:
            grid.setColumnMinimumWidth(col - 1, ui_px(6))
        grid.addWidget(_heading(f"{prefix.upper()} 轴 ({unit})"), 0, col, 1, 3)
        grid.addWidget(QLabel("起点"), 1, col + 1, Qt.AlignmentFlag.AlignCenter)
        grid.addWidget(QLabel("终点"), 1, col + 2, Qt.AlignmentFlag.AlignCenter)
        for row, axis in enumerate(axes, 2):
            grid.addWidget(QLabel(axis.upper()), row, col)
            grid.addWidget(self.inputs[f"{axis.upper()}_start"], row, col + 1)
            grid.addWidget(self.inputs[f"{axis.upper()}_end"], row, col + 2)
        row = 2 + max(len(group) for group in self.parameters.groups.values())
        grid.addWidget(QLabel(f"往复速度 ({unit}/s)"), row, col, 1, 2)
        grid.addWidget(self.inputs[f"speed_{prefix}"], row, col + 2)
        grid.addWidget(QLabel("往复次数"), row + 1, col, 1, 2)
        grid.addWidget(self.inputs[f"{prefix}_repeat_count"], row + 1, col + 2)
        grid.setColumnStretch(col + 1, 1)
        grid.setColumnStretch(col + 2, 1)


class PreprogramPage(QWidget):
    def __init__(self, controller, parent=None):
        super().__init__(parent)
        self.controller = controller
        self.config_dir = Path(controller.config_dir or "model/tomls")
        self.repository = controller.preprogram_repository
        self.preview = controller.preview_mode
        self.editor: ProgramEditor | None = None
        self._selection: tuple[int, int] | None = None
        self._saved: Program | None = None
        self._initial: Program = {}
        self.layout_root = QVBoxLayout(self)
        self.layout_root.setContentsMargins(0, 0, 0, 0)
        self.layout_root.setSpacing(ui_px(10))
        header = QHBoxLayout()
        self.device = QComboBox()
        self.program_number = QComboBox()
        self.device.setAccessibleName("设备")
        self.program_number.setAccessibleName("工件匹配序号")
        header.addWidget(QLabel("设备"))
        header.addWidget(self.device, 2)
        header.addSpacing(ui_px(10))
        header.addWidget(QLabel("工件匹配序号"))
        header.addWidget(self.program_number, 1)
        self.status = QLabel()
        self.status.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        header.addWidget(self.status, 1)
        self.layout_root.addLayout(header)
        self.layout_root.addStretch(1)
        footer = QHBoxLayout()
        self.message = QLabel()
        self.message.setWordWrap(True)
        self.message.setTextFormat(Qt.TextFormat.PlainText)
        self.save_button = ControlButton("保存整组参数", "primary")
        self.save_button.setEnabled(False)
        self.save_button.clicked.connect(self.save_program)
        footer.addWidget(self.message, 1)
        footer.addWidget(self.save_button)
        self.layout_root.addLayout(footer)
        try:
            for sn, machine_type in list_machine_devices("complete_workpiece", config_dir=self.config_dir):
                if not 0 <= sn < len(DeviceControlPage.DEVICE_TYPES) or machine_type != DeviceControlPage.DEVICE_TYPES[sn]:
                    raise ValueError(f"请检查 SN {sn} 的设备类型")
                self.device.addItem(f"SN {sn}  ·  {DeviceControlPage.DEVICE_NAMES[sn]}", sn)
            for number in cabinet_numbers(self.config_dir):
                self.program_number.addItem(str(number), number)
            self.spray = TomlLoader.load(self.config_dir / "SprayConfig.toml")
        except Exception as exc:
            self._message(f"读取预编程配置失败，{exc}", theme.RED)
            return
        self.device.currentIndexChanged.connect(self._switch_program)
        self.program_number.currentIndexChanged.connect(self._switch_program)
        self._switch_program()

    def _message(self, text: str, color: str) -> None:
        self.message.setText(text)
        self.message.setStyleSheet(f"color: {color};")

    def _dirty(self) -> bool:
        return self.editor is not None and self.editor.program != self._initial

    def _refresh_status(self) -> None:
        if self._selection is None:
            return
        sn, number = self._selection
        active = self.controller.preprogram_snapshot.get(sn, {}).get(number)
        if active is not None and self.editor is not None:
            active = self.editor.parameters.with_legacy_rotation_defaults(active)
        if self._dirty():
            text, color = "尚未保存", theme.ORANGE
        elif self._saved is None:
            text, color = "新程序", theme.MUTED
        elif active != self._saved:
            text, color = "待重启生效", theme.ORANGE
        else:
            text, color = "启动时已加载", theme.GREEN
        self.status.setText(text)
        self.status.setStyleSheet(f"color: {color}; font-weight: 700;")
        if self.preview:
            self._message("预览模式下预编程参数只读", theme.MUTED)
        else:
            self._message("保存后需完整重启软件，新参数才会生效。", theme.TEXT)

    def confirm_changes(self) -> bool:
        if not self._dirty() or self._selection is None:
            return True
        sn, number = self._selection
        prompt = QMessageBox(self)
        prompt.setWindowTitle("预编程参数尚未保存")
        prompt.setText(f"{DeviceControlPage.DEVICE_NAMES[sn]}（工件匹配序号 {number}）的参数已修改，是否保存？")
        save = prompt.addButton("保存", QMessageBox.ButtonRole.AcceptRole)
        discard = prompt.addButton("放弃修改", QMessageBox.ButtonRole.DestructiveRole)
        prompt.addButton("取消", QMessageBox.ButtonRole.RejectRole)
        prompt.exec()
        return prompt.clickedButton() == discard or (prompt.clickedButton() == save and self.save_program())

    def _switch_program(self) -> None:
        sn, number = self.device.currentData(), self.program_number.currentData()
        if self._selection is not None:
            with QSignalBlocker(self.device), QSignalBlocker(self.program_number):
                self.device.setCurrentIndex(self.device.findData(self._selection[0]))
                self.program_number.setCurrentIndex(self.program_number.findData(self._selection[1]))
            if not self.confirm_changes():
                return
        try:
            machine = load_machine_config_for_ui(sn, "complete_workpiece", config_dir=self.config_dir)
            parameters = ProgramParameters(machine, self.spray)
            saved = self.repository.load_program(sn, number)
            if saved is not None:
                saved = parameters.with_legacy_rotation_defaults(saved)
            initial = parameters.new_program() if saved is None else saved
            parameters.check_structure(initial)
            editor = ProgramEditor(parameters, initial, self._refresh_status)
        except Exception as exc:
            self._message(f"读取 SN {sn}（工件匹配序号 {number}）的参数失败，{exc}", theme.RED)
            return
        with QSignalBlocker(self.device), QSignalBlocker(self.program_number):
            self.device.setCurrentIndex(self.device.findData(sn))
            self.program_number.setCurrentIndex(self.program_number.findData(number))
        if self.editor is not None:
            self.layout_root.removeWidget(self.editor)
            self.editor.hide()
            self.editor.deleteLater()
        else:
            self.layout_root.takeAt(1)
        self._selection = sn, number
        self._saved = saved
        self._initial = initial
        self.editor = editor
        self.layout_root.insertWidget(1, editor, 1)
        editor.form.setEnabled(not self.preview)
        self.save_button.setEnabled(not self.preview)
        self._refresh_status()
        if saved is not None:
            try:
                parameters.validated(saved)
            except ParameterError as exc:
                editor.highlight(exc)
                self._message(str(exc), theme.RED)

    def save_program(self) -> bool:
        editor = self.editor
        if self.preview or editor is None or self._selection is None:
            return False
        sn, number = self._selection
        try:
            program = editor.parameters.validated(editor.program)
            if not authorize(self, self.controller) or editor is not self.editor:
                return False
            self.repository.save_program(sn, number, program)
        except ParameterError as exc:
            editor.highlight(exc)
            self._message(str(exc), theme.RED)
            return False
        except Exception as exc:
            self._message(f"保存失败，{exc}", theme.RED)
            return False
        self._initial = self._saved = program
        self._refresh_status()
        self._message(f"{DeviceControlPage.DEVICE_NAMES[sn]}（工件匹配序号 {number}）的参数已保存，完整重启软件后生效。", theme.GREEN)
        return True
