"""顶底云雀按帧规划。两组机构由低到高固定分配，Z 只回安全位。"""

import os
from dataclasses import dataclass

from model.MovingFrameData import AxisData
from model.motionplan.frame_by_frame.XNUpdownFrameSearchHelper import XNUpdownFrameSearchHelper, XNUpdownTarget
from model.motionplan.motionutil.MachineAxisMap import get_axis_index, get_axis_position_limits, get_axis_safe_pos, get_axis_speed_limit
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.motionplan.motionutil.MotionUtil import MotionUtil
from model.utils.LoggerUtil import logger
from model.utils.MachineConfigUtil import resolve_spray_functions
from model.utils.TomlLoader import TomlLoader


@dataclass
class _GroupState:
    waiting_y: bool = True
    returning_x: bool = False
    toward_max: bool = True


class MotionXNUpdownFramePlanning:
    AXES = ("z", "y1", "x1", "r1", "y2", "x2", "r2")
    ANGLES = {"out_up": 180, "in_up": 0, "in_down": 180, "out_down": 0}
    MIN_GAP = 300

    def __init__(self, process_cfg=None, read_data_cfg=None, spray_cfg=None, motion_to_target=None):
        config_dir = os.path.join(os.getcwd(), "model", "tomls")
        process_cfg = process_cfg if process_cfg is not None else TomlLoader.load(os.path.join(config_dir, "ProcessConfig.toml"))
        read_data_cfg = read_data_cfg if read_data_cfg is not None else TomlLoader.load(os.path.join(config_dir, "ReadDataConfig.toml"))
        spray_cfg = spray_cfg if spray_cfg is not None else TomlLoader.load(os.path.join(config_dir, "SprayConfig.toml"))
        self.search_helper = XNUpdownFrameSearchHelper.from_config(process_cfg, read_data_cfg)
        self.large_move_threshold = int(process_cfg.get("beam_y_large_move_threshold", 300))
        self.tolerance = int(spray_cfg.get("spray_pos_tolerance", 20))
        if min(self.large_move_threshold, self.tolerance) < 0:
            raise ValueError("Y 大幅移动阈值和到位公差不能为负")
        self.motion_to_target = motion_to_target if motion_to_target is not None else MotionToTarget(spray_cfg=spray_cfg)
        self._states: dict[tuple[int, int], _GroupState] = {}
        self._errors: dict[int, str] = {}
        self._functions: dict[int, tuple[str, str] | None] = {}

    def reset_motion_state(self, sn=None):
        if sn is None:
            self._states.clear()
            self._functions.clear()
        else:
            self._reset_groups(int(sn))
            self._functions.pop(int(sn), None)

    def _reset_groups(self, sn):
        for group in (1, 2):
            self._states.pop((sn, group), None)

    @staticmethod
    def _axis(machine_cfg, name, position, speed):
        lower, upper = get_axis_position_limits(machine_cfg, name)
        lower, upper = max(-32768, lower), min(32767, upper)
        limit = min(32767, get_axis_speed_limit(machine_cfg, name))
        if lower > upper or limit < 0:
            raise ValueError(f"顶底云雀 {name} 限位无效")
        return AxisData(Pos=max(lower, min(int(position), upper)), Speed=max(0, min(int(speed), limit)))

    @staticmethod
    def _feedback(machine_cfg, plc_data, name):
        index = get_axis_index(machine_cfg["type"], machine_cfg["install_orietation"], name)
        axes = getattr(plc_data, "AxisList", None)
        if axes is None or index >= len(axes) or not hasattr(axes[index], "Pos"):
            raise ValueError(f"顶底云雀 {name} 缺少 PLC 位置反馈")
        return int(axes[index].Pos)

    def auto_xn_updown_move(self, machine_cfg, runtime_cfg, plc_data, frame_queue_manager):
        sn = int(machine_cfg["sn"])
        cfg = {**machine_cfg, **runtime_cfg}
        try:
            current = {name: self._feedback(machine_cfg, plc_data, name) for name in self.AXES}
            functions = resolve_spray_functions(cfg.get("spray_functions"))
            commands = self._plan(cfg, current, functions, plc_data, frame_queue_manager)
            self._errors.pop(sn, None)
            return commands
        except Exception as exc:
            self.reset_motion_state(sn)
            self._functions[sn] = None  # 反馈恢复后仍要完成收枪和角度确认。
            if self._errors.get(sn) != str(exc):
                self._errors[sn] = str(exc)
                logger.error(f"SN[{sn}] 顶底云雀规划异常，暂停运动并关粉: {exc}")
            return self.motion_to_target.hold_current_position(machine_cfg, plc_data)

    def _plan(self, cfg, current, functions, plc_data, frame_queue_manager):
        sn = int(cfg["sn"])
        commands = {"z": self._axis(cfg, "z", get_axis_safe_pos(cfg, "z"), cfg["z_zeroing_speed"])}
        for group, function in enumerate(functions, 1):
            r = f"r{group}"
            commands[r] = self._axis(cfg, r, self.ANGLES[function], get_axis_speed_limit(cfg, r))
            if commands[r].Pos != self.ANGLES[function]:
                raise ValueError(f"{r} 无法到达所选喷涂角度")
        r_ready = all(self.motion_to_target.is_axis_at_target(r, current[r], commands[r].Pos) for r in ("r1", "r2"))
        if self._functions.get(sn, functions) != functions or not r_ready:
            # 切换中即使再次选择了旧组合，也要完成本轮收枪。角度相同的不同功能同样需要重新定位。
            self._functions[sn] = None
            self._reset_groups(sn)
            if not self._return_xy(cfg, current, commands, r_ready):
                return commands
        self._functions[sn] = functions
        center_z = int(cfg["z_position"]) + current["z"]
        targets = self.search_helper.search(cfg, frame_queue_manager.frame_stack, center_z, functions)
        if not any(targets):
            if self._return_xy(cfg, current, commands, r_ready):
                self._reset_groups(sn)
            else:
                # 空帧不能解除大幅换高的等待。若下一帧恢复，仍需按最新目标确认到位。
                for group in (1, 2):
                    self._states[sn, group] = _GroupState(returning_x=True)
            return commands
        chain_running = getattr(plc_data, "ChainStatus", None) == "moving_forward" and getattr(plc_data, "ChainSpeed", None) != 0
        commands.update(self._plan_xy(cfg, current, functions, targets, chain_running))
        return commands

    def _plan_xy(self, cfg, current, functions, targets, chain_running):
        commands = {}
        origins = cfg.get("origin_pos")
        if not isinstance(origins, (list, tuple)) or len(origins) != 2:
            raise ValueError("顶底云雀 origin_pos 必须包含 Y1、Y2 两个离地高度")
        origins = int(origins[0]), int(origins[1])
        heights = self._resolve_heights(cfg, functions, targets, origins)
        for group, (target, height, origin) in enumerate(zip(targets, heights, origins), 1):
            can_run = target is not None and target.can_reciprocate(height)
            commands.update(self._group_commands(cfg, current, group, target, height - origin, can_run, chain_running))
        # 有一组还在收 X、Y 暂时保持时，另一组不能提前占用它尚未让出的空间。
        if origins[1] + commands["y2"].Pos - origins[0] - commands["y1"].Pos < self.MIN_GAP:
            for group in (1, 2):
                x, y = f"x{group}", f"y{group}"
                commands[y] = self._axis(cfg, y, current[y], 0)
                commands[x] = self._axis(cfg, x, get_axis_safe_pos(cfg, x), cfg["x_pos_speed"])
                self._states[int(cfg["sn"]), group].waiting_y = True
        return commands

    def _resolve_heights(self, cfg, functions, targets, origins):
        """按绝对高度保证间距。单枪有效时空闲组让位，同顶/同底优先保留内侧目标。"""
        lower, upper = targets
        bottom = lower.y_absolute if lower else origins[0] + get_axis_safe_pos(cfg, "y1")
        top = upper.y_absolute if upper else origins[1] + get_axis_safe_pos(cfg, "y2")
        if top - bottom >= self.MIN_GAP:
            return bottom, top
        can_lower = top - self.MIN_GAP >= origins[0] + get_axis_position_limits(cfg, "y1")[0]
        can_raise = bottom + self.MIN_GAP <= origins[1] + get_axis_position_limits(cfg, "y2")[1]
        keep_upper = lower is None or (upper is not None and functions[1] == "in_down")
        if can_lower and (keep_upper or not can_raise):
            return top - self.MIN_GAP, top
        if can_raise:
            return bottom, bottom + self.MIN_GAP
        raise ValueError("顶底云雀无法在 Y 轴行程内保证 300 mm 间距")

    def _return_xy(self, cfg, current, commands, r_ready):
        """两支 X 全部收回后，Y 回安全位与 R 转到最新工作角度同步进行。"""
        x_ready = all(abs(current[x] - get_axis_safe_pos(cfg, x)) <= self.tolerance for x in ("x1", "x2"))
        for x, y, r in (("x1", "y1", "r1"), ("x2", "y2", "r2")):
            commands[x] = self._axis(cfg, x, get_axis_safe_pos(cfg, x), cfg["x_pos_speed"])
            if x_ready:
                commands[y] = self._axis(cfg, y, get_axis_safe_pos(cfg, y), cfg["y_pos_speed"])
            else:
                commands[y] = self._axis(cfg, y, current[y], 0)
                commands[r] = self._axis(cfg, r, current[r], 0)
        return x_ready and r_ready and all(abs(current[y] - commands[y].Pos) <= self.tolerance for y in ("y1", "y2"))

    def _group_commands(self, cfg, current, group, target: XNUpdownTarget | None, y_goal, can_run, chain_running):
        x, y = f"x{group}", f"y{group}"
        state = self._states.setdefault((int(cfg["sn"]), group), _GroupState())
        y_error = abs(y_goal - current[y])
        x_safe = get_axis_safe_pos(cfg, x)
        retracted = abs(current[x] - x_safe) <= self.tolerance
        if target is None:
            state.returning_x = not retracted or y_error > self.tolerance
            state.waiting_y = True
        elif y_error > self.large_move_threshold:
            state.returning_x = True
            state.waiting_y = True

        # 一旦触发大幅换高，即使后续帧剩余距离已小于阈值，也必须等最新 Y 目标到位。
        if target is None or (state.returning_x and (not retracted or y_error > self.tolerance)):
            y_cmd = self._axis(cfg, y, y_goal if retracted else current[y], cfg["y_pos_speed"] if retracted else 0)
            return {y: y_cmd, x: self._axis(cfg, x, x_safe, cfg["x_pos_speed"])}
        state.returning_x = False
        y_cmd = self._axis(cfg, y, y_goal, cfg["y_pos_speed"])
        lower, upper = get_axis_position_limits(cfg, x)
        low, high = sorted(MotionUtil.clamp_position(value, lower, upper) for value in (target.x_min, target.x_max))
        if low == high:
            low = max(lower, high - 100)
        if low == high or not can_run:
            state.waiting_y = True
            return {y: y_cmd, x: self._axis(cfg, x, x_safe if low == high else low, cfg["x_pos_speed"])}
        tolerance = min(self.tolerance, (high - low - 1) // 2)
        if state.waiting_y:
            if y_error > self.tolerance or abs(current[x] - low) > tolerance:
                return {y: y_cmd, x: self._axis(cfg, x, low, cfg["x_pos_speed"])}
            state.waiting_y = False
            state.toward_max = True
        if current[x] >= high - tolerance:
            state.toward_max = False
        elif current[x] <= low + tolerance:
            state.toward_max = True
        x_cmd = self._axis(cfg, x, high if state.toward_max else low, cfg["x_recip_speed"])
        x_cmd.Status = int(chain_running and x_cmd.Speed > 0 and y_cmd.Speed > 0)
        return {y: y_cmd, x: x_cmd}
