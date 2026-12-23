"""按本机轴表生成预编程字段。输送位置用于工件触发，和设备 Z 轴位置分开。"""

from dataclasses import dataclass
from pathlib import Path

from model.motionplan.motionutil.MachineAxisMap import get_axis_map, get_axis_position_limits, get_axis_safe_pos, get_axis_speed_limit
from model.preprogram.PreProgramRepository import Program
from model.utils.TomlLoader import TomlLoader


STEP_COUNT = 12


def cabinet_numbers(config_dir: Path) -> list[int]:
    profiles = TomlLoader.load(config_dir / "CabinetTypeConfig.toml").get("cabinet_types", [])
    numbers = set()
    for profile in profiles:
        if not profile.get("enabled", True):
            continue
        number = profile.get("type")
        if type(number) is not int or not 0 < number <= 2**63 - 1 or number in numbers:
            raise ValueError(f"工件匹配序号无效或重复（{number}）")
        numbers.add(number)
    if not numbers:
        raise ValueError("CabinetTypeConfig.toml 中没有启用的柜型")
    return sorted(numbers)


@dataclass(frozen=True)
class Parameter:
    label: str
    minimum: int
    maximum: int
    default: int


class ParameterError(ValueError):
    def __init__(self, step: int, key: str, reason: str):
        self.step = step
        self.key = key
        section = f"轨迹 {step}" if step else "公共参数"
        super().__init__(f"{section} · {reason}")


class ProgramParameters:
    def __init__(self, machine: dict, spray: dict):
        axes = machine["axis_type"]
        if axes != list(get_axis_map(machine["type"], machine["install_orietation"])):
            raise ValueError(f"设备 SN {machine['sn']} 的轴配置与轴映射不一致")
        self.gun_count = machine["spray_num"]
        self.groups = {prefix: [axis for axis in axes if axis.startswith(prefix)] for prefix in "xyrz"}
        self.groups = {prefix: names for prefix, names in self.groups.items() if names}
        self.common: dict[str, Parameter] = {}
        self.inputs = {"start": Parameter("输送起点", 0, 1_000_000_000, 0), "end": Parameter("输送终点", 0, 1_000_000_000, 0)}
        self.buttons = {"spray_enable": False, "track_enable": False}
        if "z" in axes:
            self.buttons["slow_return_enable"] = False
        self.buttons.update({f"gun_{i}": False for i in range(1, self.gun_count + 1)})
        for prefix, names in self.groups.items():
            self._add_axis_group(machine, prefix, names, spray.get("total_cycles_max", spray.get("outside_total_cycles_max", 5)))
        for key, label, offset in (("z_early_start", "提前开始定位", "out_z_front_offset"), ("z_delayed_end", "延迟结束定位", "out_z_after_offset")):
            minimum = spray.get(f"{offset}_min", 50)
            self.common[key] = Parameter(label, minimum, spray.get(f"{offset}_max", 500), minimum)

    def _add_axis_group(self, machine: dict, prefix: str, names: list[str], max_cycles: int) -> None:
        limits = [get_axis_position_limits(machine, axis) for axis in names]
        lower = max(low for low, _ in limits)
        upper = min(high for _, high in limits)
        speed = min(get_axis_speed_limit(machine, axis) for axis in names)
        safe = get_axis_safe_pos(machine, names[0])
        title = prefix.upper()
        self.common[f"{prefix}_standby_position"] = Parameter(f"{title} 待机位置", lower, upper, safe)
        locate = machine.get("z_zeroing_speed" if prefix == "z" else f"{prefix}_pos_speed", speed)
        self.common[f"{prefix}_locate_speed"] = Parameter(f"{title} 定位速度", 0, speed, min(locate, speed))
        if prefix == "z":
            self.common["z_slow_return_speed"] = Parameter("Z 慢回速度", 0, speed, min(locate, speed))
            return
        self.inputs[f"speed_{prefix}"] = Parameter(f"{title} 往复速度", 0, speed, min(machine.get(f"{prefix}_recip_speed", speed), speed))
        self.inputs[f"{prefix}_repeat_count"] = Parameter(f"{title} 往复次数", 0, max_cycles, 1)
        for axis, (low, high) in zip(names, limits):
            for part, label in (("start", "起点"), ("end", "终点")):
                self.inputs[f"{axis.upper()}_{part}"] = Parameter(f"{axis.upper()} {label}", low, high, get_axis_safe_pos(machine, axis))

    def new_program(self) -> Program:
        common = {key: field.default for key, field in self.common.items()}
        inputs = {key: field.default for key, field in self.inputs.items()}
        steps = [{"step_number": number, "inputs": inputs.copy(), "buttons": self.buttons.copy()} for number in range(1, STEP_COUNT + 1)]
        return {"common": common, "steps": steps}

    def with_legacy_rotation_defaults(self, program: Program) -> Program:
        """旧版伺服二维程序没有 R 轴，读取时补齐静态安全角度。"""
        if tuple(self.groups) != ("x", "y", "r") or self.groups["r"] != ["r"]:
            return program
        common, steps = program.get("common"), program.get("steps")
        rotation_common = {"r_standby_position", "r_locate_speed"}
        rotation_inputs = {"R_start", "R_end", "speed_r", "r_repeat_count"}
        if not isinstance(common, dict) or set(common) != self.common.keys() - rotation_common or not isinstance(steps, list):
            return program
        if not all(isinstance(step, dict) and isinstance(step.get("inputs"), dict) and set(step["inputs"]) == self.inputs.keys() - rotation_inputs for step in steps):
            return program
        new_common = {**common, **{key: self.common[key].default for key in rotation_common}}
        defaults = {key: self.inputs[key].default for key in rotation_inputs}
        return {**program, "common": new_common, "steps": [{**step, "inputs": {**step["inputs"], **defaults}} for step in steps]}

    def check_structure(self, program: Program) -> None:
        """先核对轴表和步骤，限位调整后仍可打开原轨迹并修正数值。"""
        if program["common"].keys() != self.common.keys():
            raise ValueError("公共参数与当前设备轴配置不一致")
        if len(program["steps"]) != STEP_COUNT:
            raise ValueError(f"每组程序应有 {STEP_COUNT} 条轨迹")
        for number, step in enumerate(program["steps"], 1):
            buttons = step["buttons"]
            if step["step_number"] != number or buttons.keys() != self.buttons.keys() or not all(type(value) is bool for value in buttons.values()):
                raise ValueError(f"轨迹 {number} 的步骤号或开关配置有误")
            if step["inputs"].keys() != self.inputs.keys():
                raise ValueError(f"轨迹 {number} 的参数与当前设备轴配置不一致")

    @staticmethod
    def _numbers(fields: dict[str, Parameter], data: dict, step: int) -> dict[str, int]:
        values = {}
        for key, field in fields.items():
            raw = data[key]
            if type(raw) not in (str, int) or not str(raw).strip().removeprefix("-").isdecimal():
                raise ParameterError(step, key, f"{field.label}需要填写整数")
            value = int(raw)
            if not field.minimum <= value <= field.maximum:
                raise ParameterError(step, key, f"{field.label}应在 {field.minimum}～{field.maximum} 之间")
            values[key] = value
        return values

    def _validate_speeds(self, number: int, common: dict, inputs: dict, buttons: dict) -> None:
        if buttons.get("slow_return_enable") and not common["z_slow_return_speed"]:
            raise ParameterError(0, "z_slow_return_speed", f"轨迹 {number} 已启用慢回，Z 慢回速度必须大于 0")
        for prefix, axes in self.groups.items():
            if prefix == "z":
                continue
            moving = any(inputs[f"{name.upper()}_start"] != inputs[f"{name.upper()}_end"] for name in axes)
            approach = prefix == "x" and common["x_standby_position"] and any(inputs[f"{name.upper()}_start"] for name in axes)
            if (moving or approach) and not inputs[f"speed_{prefix}"]:
                raise ParameterError(number, f"speed_{prefix}", f"{prefix.upper()} 轴需要运动，往复速度必须大于 0")

    def validated(self, program: Program) -> Program:
        program = self.with_legacy_rotation_defaults(program)
        self.check_structure(program)
        common = self._numbers(self.common, program["common"], 0)
        steps = []
        for number, step in enumerate(program["steps"], 1):
            buttons = step["buttons"]
            if buttons["track_enable"] and buttons.get("slow_return_enable"):
                raise ParameterError(number, "track_enable", "跟踪和慢回只能选择一项")
            inputs = self._numbers(self.inputs, step["inputs"], number)
            if buttons["spray_enable"]:
                self._validate_speeds(number, common, inputs, buttons)
            if inputs["start"] > inputs["end"]:
                raise ParameterError(number, "end", "输送终点应大于或等于起点")
            for axis in self.groups["x"] + self.groups["y"]:
                name = axis.upper()
                if inputs[f"{name}_start"] > inputs[f"{name}_end"]:
                    raise ParameterError(number, f"{name}_end", f"{name} 终点应大于或等于起点")
            steps.append({"step_number": number, "inputs": inputs, "buttons": buttons.copy()})
        return {"common": common, "steps": steps}
