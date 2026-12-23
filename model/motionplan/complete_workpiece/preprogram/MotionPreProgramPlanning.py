"""按队首工件和设备 SN 执行启动时载入的预编程轨迹。"""

from dataclasses import dataclass, field
from math import isfinite
from time import monotonic

from model.MovingFrameData import AxisData
from model.motionplan.motionutil.MachineAxisMap import get_axis_map, get_axis_position_limits, get_axis_safe_pos, get_axis_speed_limit, read_axis_position
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.motionplan.motionutil.MotionUtil import MotionUtil
from model.utils.LoggerUtil import logger


def _stroke_tolerance(inputs: dict, name: str, tolerance: int) -> int:
    # 换向和无进展保护用相同的到位区间，短行程两端的区间不能重叠。
    distance = abs(inputs[f"{name.upper()}_end"] - inputs[f"{name.upper()}_start"])
    return min(tolerance, (distance - 1) // 2)


@dataclass
class _AxisGroup:
    """同组有行程的轴全部到达同一端点后才能换向。"""
    axes: tuple[str, ...]
    required: int
    returning: bool = False
    cycles: int = 0
    finished: bool = False

    def update(self, inputs: dict, positions: dict[str, int], tolerance: int, fifo: int) -> None:
        if self.finished:
            return
        if not self.required and fifo >= inputs["end"]:
            self.finished = True
            return
        for name in self.axes:
            start = inputs[f"{name.upper()}_start"]
            end = inputs[f"{name.upper()}_end"]
            allowed = _stroke_tolerance(inputs, name, tolerance)
            if abs(positions[name] - (start if self.returning else end)) > allowed:
                return
        if self.returning:
            self.cycles += 1
            self.finished = self.cycles == self.required
        self.returning = not self.returning


@dataclass
class _Workpiece:
    block: object
    program: dict
    steps: list[dict]
    index: int = 0
    phase: str = "retract"
    message: str = ""
    groups: dict[str, _AxisGroup] = field(default_factory=dict)
    # 当前目标、最小位置误差、最后一次接近目标的时间。各轴独立计时。
    progress: dict[str, tuple[int, int, float]] = field(default_factory=dict)
    hold_until: int = 0

    def begin_step(self, names: list[str]) -> None:
        inputs = self.steps[self.index]["inputs"]
        self.phase = "running"
        self.groups.clear()
        for prefix in "xyr":
            moving = tuple(name for name in names if name.startswith(prefix) and inputs[f"{name.upper()}_start"] != inputs[f"{name.upper()}_end"])
            if moving:
                self.groups[prefix] = _AxisGroup(moving, inputs[f"{prefix}_repeat_count"])


@dataclass(frozen=True)
class _Cycle:
    machine: dict
    runtime: dict
    plc: object
    positions: dict[str, int]
    fifo: int
    work: _Workpiece

    @property
    def common(self) -> dict:
        return self.work.program["common"]

    @property
    def forward(self) -> bool:
        return getattr(self.plc, "ChainStatus", "stopped") == "moving_forward" and getattr(self.plc, "ChainSpeed", 0) > 0

    def command(self, name: str, target: int, speed: int) -> AxisData:
        lower, upper = get_axis_position_limits(self.machine, name)
        if not lower <= target <= upper:
            raise ValueError(f"{name.upper()} 轴目标超出行程")
        command = MotionUtil.build_axis(target, speed, 0, get_axis_speed_limit(self.machine, name))
        if command.Speed == 0 and target != self.positions[name]:
            raise ValueError(f"{name.upper()} 轴移动速度为零")
        return command


class MotionPreProgramPlanning:
    def __init__(self, motion_to_target: MotionToTarget, spray_cfg: dict):
        self._target = motion_to_target
        self._tolerance = spray_cfg.get("spray_pos_tolerance", motion_to_target.tolerance)
        self._stall_timeout = spray_cfg.get("preprogram_stall_timeout_s", 5)
        if type(self._stall_timeout) not in (int, float) or not isfinite(self._stall_timeout) or self._stall_timeout <= 0:
            raise ValueError("preprogram_stall_timeout_s 必须为正数")
        self._work: dict[int, _Workpiece] = {}

    def reset_state(self, sn: int | None = None) -> None:
        if sn is None:
            self._work.clear()
        else:
            self._work.pop(sn, None)

    def stage_text(self, sn: int) -> str:
        work = self._work.get(sn)
        if work is None:
            return ""
        if not work.steps:
            return work.message
        return f"轨迹 {work.steps[work.index]['step_number']} · {work.message}"

    def move(self, machine_cfg, runtime_cfg, plc_data, block, program) -> tuple[dict[str, AxisData], bool, bool]:
        sn = int(machine_cfg["sn"])
        work = self._work.get(sn)
        if work is None or work.block is not block or work.program is not program:
            steps = [step for step in program["steps"] if step["buttons"]["spray_enable"]]
            work = _Workpiece(block, program, steps)
            self._work[sn] = work
        try:
            if work.phase != "fault":
                positions = self._feedback(machine_cfg, plc_data)
                if block.fifo_frame_pos is None:
                    raise ValueError("工件输送位置缺失")
                cycle = _Cycle(machine_cfg, runtime_cfg, plc_data, positions, int(block.fifo_frame_pos), work)
                commands, done = self._advance(cycle)
                self._check_progress(cycle, commands)
                return commands, done, False
        except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as exc:
            work.phase = "fault"
            work.message = f"预编程中止，{exc}"
        return self._target.hold_current_position(machine_cfg, plc_data), False, True

    def _check_progress(self, cycle: _Cycle, commands: dict[str, AxisData]) -> None:
        work = cycle.work
        previous = work.progress
        work.progress = {}
        if not cycle.forward:
            return
        now = monotonic()
        for name, command in commands.items():
            if command.Speed <= 0:
                continue
            distance = abs(cycle.positions[name] - command.Pos)
            tolerance = self._target.r_tolerance if name.startswith("r") else self._tolerance
            group = work.groups.get(name[0])
            if work.phase == "running" and group and name in group.axes and not group.finished:
                tolerance = _stroke_tolerance(work.steps[work.index]["inputs"], name, tolerance)
            if distance <= tolerance:
                continue
            target, best, since = previous.get(name, (command.Pos, distance, now))
            if command.Pos != target or distance < best:
                best, since = distance, now
            if now - since >= self._stall_timeout:
                raise ValueError(f"{name.upper()} 轴向目标 {command.Pos} 移动时连续 {self._stall_timeout} 秒无进展")
            work.progress[name] = (command.Pos, best, since)

    def _feedback(self, machine: dict, plc) -> dict[str, int]:
        if not int(plc.Status) & 1:
            raise ValueError("伺服异常")
        positions = {}
        for name, index in get_axis_map(machine["type"], machine["install_orietation"]).items():
            current = read_axis_position(plc, index)
            if current is None:
                raise ValueError(f"{name.upper()} 轴反馈缺失")
            low, high = get_axis_position_limits(machine, name)
            if not self._target.is_axis_at_target(name, current, MotionUtil.clamp_position(current, low, high)):
                raise ValueError(f"{name.upper()} 轴反馈超出行程")
            positions[name] = current
        return positions

    def _safe(self, cycle: _Cycle) -> tuple[dict[str, AxisData], bool]:
        speeds = dict(cycle.runtime)
        for prefix, key in (("x", "x_pos_speed"), ("y", "y_pos_speed"), ("z", "z_zeroing_speed")):
            speed = cycle.common.get(f"{prefix}_locate_speed")
            if speed:
                speeds[key] = speed
        commands, ready = self._target.move_to_origin_safe(cycle.machine, speeds, cycle.plc)
        if not commands:
            raise ValueError("无法生成安全回位指令")
        for name, axis in commands.items():
            if name.startswith("r") and cycle.common["r_locate_speed"]:
                axis.Speed = min(axis.Speed, cycle.common["r_locate_speed"])
        return commands, ready

    def _advance(self, cycle: _Cycle) -> tuple[dict[str, AxisData], bool]:
        work = cycle.work
        if not work.steps:
            work.message = "没有启用的轨迹，回安全位"
            return self._safe(cycle)
        direction = getattr(cycle.plc, "ChainStatus", "stopped")
        if direction == "moving_reverse" and work.phase in ("approach", "running", "delay"):
            work.phase = "aborted"
            work.message = "链条反转，终止当前工件并回安全位"
        if work.phase == "aborted":
            commands, ready = self._safe(cycle)
            return commands, ready and cycle.forward
        if work.phase == "return":
            return self._finish(cycle)
        if not cycle.forward:
            work.message = "等待链条正向运行"
            if direction == "moving_reverse":
                # 反向退出预定位后，重新按当前输送位置判断，避免反向时逐件清空队列。
                work.phase = "retract"
                return self._safe(cycle)[0], False
            return self._target.hold_current_position(cycle.machine, cycle.plc), False
        if work.phase == "delay":
            return self._finish(cycle)
        if work.phase in ("retract", "position"):
            while cycle.fifo > work.steps[work.index]["inputs"]["start"] + self._tolerance:
                skipped = work.steps[work.index]
                logger.warning("SN[%s] 跳过轨迹 %s，输送位置 %s 已错过起点 %s", cycle.machine["sn"], skipped["step_number"], cycle.fifo, skipped["inputs"]["start"])
                if work.index == len(work.steps) - 1:
                    work.message = "已错过定位窗口，回安全位"
                    work.phase = "aborted"
                    return self._safe(cycle)
                work.index += 1
                work.phase = "retract"
            if work.phase == "retract":
                commands, ready = self._safe(cycle)
                if not ready:
                    work.message = "收枪回位"
                    return commands, False
                work.phase = "position"
            commands = self._position(cycle)
            if commands is not None:
                return commands, False
        return self._run_step(cycle)

    def _position(self, cycle: _Cycle) -> dict[str, AxisData] | None:
        work = cycle.work
        inputs = work.steps[work.index]["inputs"]
        waiting = cycle.fifo < inputs["start"] - cycle.common["z_early_start"] - self._tolerance
        work.message = "等待提前定位" if waiting else "定位中"
        commands = {}
        ready = True
        for name, position in cycle.positions.items():
            if name.startswith("x"):
                continue
            prefix = name[0]
            target = cycle.common[f"{prefix}_standby_position"] if waiting or name == "z" else inputs[f"{name.upper()}_start"]
            commands[name] = cycle.command(name, target, cycle.common[f"{prefix}_locate_speed"])
            ready = ready and self._target.is_axis_at_target(name, position, target)
        extend = ready and not waiting
        for name, position in cycle.positions.items():
            if not name.startswith("x"):
                continue
            target = get_axis_safe_pos(cycle.machine, name)
            if extend:
                target = MotionUtil.clamp_position(inputs[f"{name.upper()}_start"] - cycle.common["x_standby_position"], *get_axis_position_limits(cycle.machine, name))
            commands[name] = cycle.command(name, target, cycle.common["x_locate_speed"])
            ready = ready and self._target.is_axis_at_target(name, position, target)
        if not ready or waiting or cycle.fifo < inputs["start"]:
            return commands
        work.begin_step(cycle.machine["axis_type"])
        if cycle.common["x_standby_position"]:
            work.phase = "approach"
        return None

    def _run_step(self, cycle: _Cycle) -> tuple[dict[str, AxisData], bool]:
        work = cycle.work
        step = work.steps[work.index]
        inputs = step["inputs"]
        # 在切换阶段前检查跟踪限位，避免同一帧刚好完成往复或到达输送终点时漏检。
        tracking = self._tracking_axis(cycle)
        if work.phase == "approach":
            commands = self._target.hold_current_position(cycle.machine, cycle.plc)
            pending = False
            for name, current in cycle.positions.items():
                if name.startswith("x"):
                    target = inputs[f"{name.upper()}_start"]
                    if not self._target.is_axis_at_target(name, current, target):
                        commands[name] = cycle.command(name, target, inputs["speed_x"])
                        pending = True
            if pending and (cycle.fifo < inputs["end"] or any(group.required for group in work.groups.values())):
                work.message = "进枪定位"
                if tracking:
                    commands["z"] = tracking
                return commands, False
            work.phase = "running"
        for prefix, group in work.groups.items():
            if not inputs[f"speed_{prefix}"]:
                raise ValueError(f"{prefix.upper()} 轴往复速度为零")
            tolerance = self._target.r_tolerance if prefix == "r" else self._tolerance
            group.update(inputs, cycle.positions, tolerance, cycle.fifo)
        # 无行程的静态喷涂也由输送窗口结束。混合步骤等计次组和输送窗口组分别完成。
        finished = all(group.finished for group in work.groups.values()) if work.groups else cycle.fifo >= inputs["end"]
        if finished:
            if work.index + 1 < len(work.steps):
                work.index += 1
                work.phase = "retract"
                work.message = "换步收枪"
                return self._safe(cycle)[0], False
            work.phase = "delay"
            work.hold_until = cycle.fifo + cycle.common["z_delayed_end"]
            return self._finish(cycle)
        work.message = "执行中"
        return self._running_axes(cycle, step, tracking), False

    def _running_axes(self, cycle: _Cycle, step: dict, tracking: AxisData | None) -> dict[str, AxisData]:
        inputs = step["inputs"]
        commands = self._target.hold_current_position(cycle.machine, cycle.plc)
        if tracking:
            commands["z"] = tracking
        elif step["buttons"].get("slow_return_enable"):
            if not cycle.common["z_slow_return_speed"]:
                raise ValueError("Z 轴慢回速度为零")
            commands["z"] = cycle.command("z", get_axis_safe_pos(cycle.machine, "z"), cycle.common["z_slow_return_speed"])
        for name, current in cycle.positions.items():
            if name == "z":
                continue
            prefix = name[0]
            group = cycle.work.groups.get(prefix)
            if group and name in group.axes and group.finished and not group.required:
                continue
            going_out = group and not group.returning and not group.finished
            target = inputs[f"{name.upper()}_end"] if going_out else inputs[f"{name.upper()}_start"]
            speed = inputs[f"speed_{prefix}"]
            if (not group or group.finished or name not in group.axes) and self._target.is_axis_at_target(name, current, target):
                continue
            commands[name] = cycle.command(name, target, speed)
        for number, name in enumerate((name for name in commands if name.startswith("x")), 1):
            commands[name].Status = int(step["buttons"][f"gun_{number}"])
        return commands

    def _tracking_axis(self, cycle: _Cycle) -> AxisData | None:
        work = cycle.work
        if "z" not in cycle.positions or not work.steps[work.index]["buttons"]["track_enable"]:
            return None
        _, upper = get_axis_position_limits(cycle.machine, "z")
        if cycle.positions["z"] >= upper - self._tolerance:
            raise ValueError("Z 轴跟踪到达行程上限")
        return cycle.command("z", upper, getattr(cycle.plc, "ChainSpeed"))

    def _finish(self, cycle: _Cycle) -> tuple[dict[str, AxisData], bool]:
        work = cycle.work
        if work.phase == "delay":
            extended = self._target.device_axes_outside_safe_position(cycle.machine, cycle.plc, prefix="x")
            tracking = self._tracking_axis(cycle) if extended else None
            if cycle.fifo < work.hold_until:
                work.message = "关枪保持"
                commands = self._target.hold_current_position(cycle.machine, cycle.plc)
                if tracking:
                    commands["z"] = tracking
                return commands, False
        work.phase = "return"
        commands, ready = self._safe(cycle)
        work.message = "等待工件通过" if ready else "回安全位"
        return commands, ready and cycle.fifo > work.steps[-1]["inputs"]["end"]
