from dataclasses import dataclass

from model.MovingFrameData import AxisData
from model.motionplan.complete_workpiece.WorkpieceMotionHelper import WorkpieceMotionHelper
from model.motionplan.motionutil.MachineAxisMap import build_limited_axis_command, get_axis_map, get_axis_position_limits, read_axis_position
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.utils.LoggerUtil import logger
from model.utils.WorkpieceOriginUtil import get_origin_side


@dataclass
class _FlatState:
    block: object
    stage: str = "等待工件"
    started: bool = False
    toward_max: bool = True
    returning: bool = False


class MotionXYFlatPlanning:
    """未匹配程序的完整工件仅由左右单枪二维伺服按外框喷涂。"""

    def __init__(self, motion_to_target: MotionToTarget, spray_cfg, read_data_cfg):
        self.motion_to_target = motion_to_target
        self.tolerance = int(spray_cfg.get("spray_pos_tolerance", 10))
        self.origin_side = get_origin_side(read_data_cfg)
        self.reference_x = (read_data_cfg or {}).get("workpiece_origin_reference_x")
        self._states: dict[int, _FlatState] = {}

    def reset_state(self, sn: int | None = None) -> None:
        if sn is None:
            self._states.clear()
        else:
            self._states.pop(int(sn), None)

    def stage_text(self, sn: int) -> str:
        state = self._states.get(int(sn))
        return state.stage if state else "等待工件"

    @staticmethod
    def _window(machine_cfg, runtime_cfg, plc_data, block):
        if getattr(block, "is_empty", False) or block.lidar_status not in (None, 0) or block.fifo_frame_pos is None or not block.outside_data:
            raise ValueError("缺少有效的外框或输送位置")
        outside = block.outside_data[0]
        if int(outside.outside_z_min) >= int(outside.outside_z_max):
            raise ValueError("外框 Z 范围无效")
        ctx = WorkpieceMotionHelper.build_block_context(machine_cfg, runtime_cfg, plc_data, block)
        search, front = WorkpieceMotionHelper.get_outside_front_z_pair(ctx, "search_front_z_offset", "outside_z_min")
        start, _ = WorkpieceMotionHelper.get_outside_front_z_pair(ctx, "out_z_front_offset", "outside_z_min")
        end, tail = WorkpieceMotionHelper.get_outside_after_z_pair(ctx, "out_z_after_offset", "outside_z_max")
        return front >= min(search, start), front >= start, tail >= end

    def _targets(self, machine_cfg, params, outside):
        x_min, x_max = int(outside.outside_x_min), int(outside.outside_x_max)
        y_min, y_max = int(outside.outside_y_min), int(outside.outside_y_max)
        if x_min > x_max or y_min >= y_max:
            raise ValueError("外框 X/Y 范围无效")
        # 两侧共用一份外框。只有与采数原点相反的一侧需要镜像。
        surface = x_min
        if machine_cfg["install_orietation"] != self.origin_side:
            if self.reference_x is None:
                raise ValueError("同源镜像缺少 workpiece_origin_reference_x")
            surface = int(self.reference_x) - x_max
        x_target = surface - int(machine_cfg["x_position"]) - int(params["out_front_x_offset"])
        x = build_limited_axis_command(machine_cfg, "x", AxisData(x_target, int(params["x_pos_speed"])))
        if x.Pos != x_target:
            lower, upper = get_axis_position_limits(machine_cfg, "x")
            raise ValueError(f"X 目标 {x_target} mm 超出行程 [{lower}, {upper}] mm")
        origin = params["origin_pos"]
        y_origin = int(origin[0] if isinstance(origin, (list, tuple)) else origin)
        low = build_limited_axis_command(machine_cfg, "y", AxisData(y_min - y_origin - int(params["out_down_y_offset"]))).Pos
        high = build_limited_axis_command(machine_cfg, "y", AxisData(y_max - y_origin + int(params["out_up_y_offset"]))).Pos
        if low >= high:
            raise ValueError("Y 无有效往复区间")
        return x, low, high

    def _scan(self, machine_cfg, params, state, x_pos, y_pos, in_window):
        x, low, high = self._targets(machine_cfg, params, state.block.outside_data[0])
        # 窄行程的上下换向区不能重叠。首次开枪须先到下端点，之后允许在行程内往复。
        tolerance = min(self.tolerance, (high - low - 1) // 2)
        x_ready = self.motion_to_target.is_axis_at_target("x", x_pos, x.Pos)
        if not in_window or not x_ready or not low - tolerance <= y_pos <= high + tolerance:
            state.started = False
        elif y_pos <= low + tolerance:
            state.started = True
            state.toward_max = True
        elif y_pos >= high - tolerance:
            state.toward_max = False
        speed = int(params["y_recip_speed" if state.started else "y_pos_speed"])
        target = high if state.started and state.toward_max else low
        y = build_limited_axis_command(machine_cfg, "y", AxisData(target, speed))
        if x.Speed <= 0 or y.Speed <= 0:
            raise ValueError("X 或 Y 速度无效")
        state.stage = "往复喷涂" if state.started else "定位"
        x.Status = int(state.started)
        return {"x": x, "y": y}, False, False

    def move(self, machine_cfg, runtime_cfg, plc_data, block) -> tuple[dict[str, AxisData], bool, bool]:
        sn = int(machine_cfg["sn"])
        side = machine_cfg["install_orietation"]
        if machine_cfg["type"] != "H2D_XYservo" or {3: "left", 7: "right"}.get(sn) != side or machine_cfg.get("spray_num") != 1:
            self.reset_state(sn)
            return {}, False, False
        state = self._states.get(sn)
        if state is None or state.block is not block:
            state = self._states[sn] = _FlatState(block)

        params = {**machine_cfg, **runtime_cfg}
        axes = get_axis_map(machine_cfg["type"], side)
        x_pos, y_pos = read_axis_position(plc_data, axes["x"]), read_axis_position(plc_data, axes["y"])
        r_pos = read_axis_position(plc_data, axes["r"])
        feedback = x_pos is not None and y_pos is not None and r_pos is not None and bool((getattr(plc_data, "Status", 0) or 0) & 1)
        forward = getattr(plc_data, "ChainStatus", None) == "moving_forward" and (getattr(plc_data, "ChainSpeed", 0) or 0) > 0
        if block is not None and not state.returning:
            try:
                approach, in_window, passed = self._window(machine_cfg, runtime_cfg, plc_data, block)
                if passed:
                    # 尾缘过站后锁定回位，反转或反馈恢复都不能触发补喷。
                    state.returning = True
                    state.stage = "收枪回位"
                elif not feedback or not forward:
                    state.stage = "暂停" if feedback else "等待轴反馈"
                    if not feedback:
                        state.started = False
                    return self.motion_to_target.hold_current_position(machine_cfg, plc_data), False, False
                elif approach:
                    commands, done, stop = self._scan(machine_cfg, params, state, x_pos, y_pos, in_window)
                    commands["r"] = build_limited_axis_command(machine_cfg, "r", AxisData(r_pos))
                    return commands, done, stop
                else:
                    state.stage = "等待工件"
                    state.started = False
            except (AttributeError, IndexError, KeyError, TypeError, ValueError, OverflowError) as exc:
                logger.warning(f"SN[{sn}] 平板数据无效，关枪回位后跳过当前工件：{exc}")
                state.stage = f"关枪回位 · {exc}"
                state.returning = True

        if not feedback:
            return self.motion_to_target.hold_current_position(machine_cfg, plc_data), False, False
        commands, ready = self.motion_to_target.move_to_origin_safe(machine_cfg, params, plc_data)
        return commands or {}, bool(state.returning and ready), False
