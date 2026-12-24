from model.motionplan.continuous_bidirectional.ContinuousLidarScan import ContinuousLidarScan
from model.MovingFrameData import AXIS_LIST_COUNT, AxisData
from model.motionplan.motionutil.MachineAxisMap import INT16_MAX, INT16_MIN, MACHINE_AXIS_MAP, get_axis_map, get_axis_position_limits, get_axis_safe_pos, get_axis_speed_limit
from model.motionplan.frame_by_frame.FrameSearchHelper import frame_has_data


MIN_FRAME_QUEUE_SIZE = 1500
X_INDICES = {index for sides in MACHINE_AXIS_MAP.values() for axes in sides.values() for name, index in axes.items() if name.startswith("x")}


def axis_feedback(axes, index, field="Pos") -> int | None:
    value = getattr(axes[index], field, None) if index < len(axes) else None
    return value if type(value) is int and INT16_MIN <= value <= INT16_MAX else None


def hold_axes(axes) -> list[AxisData]:
    """保持 PLC 实测位置，清零速度和喷枪状态。"""
    return [AxisData(Pos=axis_feedback(axes, index) or 0) for index in range(AXIS_LIST_COUNT)]


def x_axes(proc):
    axes = proc.plc_data.AxisList
    if len(axes) != AXIS_LIST_COUNT or any(axis_feedback(axes, index) is None for index in range(AXIS_LIST_COUNT)):
        raise ValueError("PLC 轴位置反馈不完整")
    seen = set()
    for cfg in proc.machine_config.values():
        for name, index in get_axis_map(cfg["type"], cfg["install_orietation"]).items():
            if not name.startswith("x"):
                continue
            if index in seen:
                raise ValueError("设备 X 轴映射重复")
            seen.add(index)
            if axis_feedback(axes, index, "Speed") is None:
                raise ValueError(f"设备 {cfg['sn']} 的 {name.upper()} 轴速度反馈不完整")
            lower, upper = get_axis_position_limits(cfg, name, INT16_MAX + 1, INT16_MIN - 1)
            safe = get_axis_safe_pos(cfg, name, INT16_MIN - 1)
            if not INT16_MIN <= lower <= safe <= upper <= INT16_MAX:
                raise ValueError(f"设备 {cfg['sn']} 的 {name.upper()} 轴限位或安全位置无效")
            yield cfg, name, index, safe, upper
    if seen != X_INDICES:
        raise ValueError("设备 X 轴映射不完整")


def spray_position_tolerance(proc) -> float:
    tolerance = proc.runtime_spray_config.get("spray_pos_tolerance", 0)
    if type(tolerance) not in (int, float) or not 0 <= tolerance <= INT16_MAX:
        raise ValueError("spray_pos_tolerance 定位公差无效")
    return tolerance


def stopped_at_target(axis: AxisData, target: int, tolerance: float) -> bool:
    return axis.Speed == 0 and abs(axis.Pos - target) <= tolerance


def position_x_axes(proc, frame, *, extend: bool, tolerance: float) -> bool:
    """清理时伸到各自上限，退出清理或准备底座调整时收回。全部校验通过才写入指令。"""
    commands = {}
    stopped = True
    for cfg, name, index, safe, upper in x_axes(proc):
        axis = proc.plc_data.AxisList[index]
        target = upper if extend else safe
        if stopped_at_target(axis, target, tolerance):
            continue
        stopped = False
        if abs(axis.Pos - target) > tolerance:
            runtime = proc.runtime_machine_config.get(cfg["sn"], {})
            speed = runtime.get("x_pos_speed", cfg.get("x_pos_speed"))
            limit = get_axis_speed_limit(cfg, name, 0)
            if type(speed) is not int or speed <= 0 or not 0 < limit <= INT16_MAX:
                raise ValueError(f"设备 {cfg['sn']} 的 X 轴定位速度或速度上限无效")
            commands[index] = AxisData(Pos=target, Speed=min(speed, limit))
    for index, command in commands.items():
        frame.AxisList[index] = command
    return stopped


def workpiece_queue_occupied(proc) -> bool:
    """清理和底座调整共用，每个方向队列完整且为空才允许动作，不推进 FIFO。"""
    manager = proc.frame_queue_manager
    if not manager or not manager.active_directions:
        return True
    check = MotionCleaningPlanning()
    if proc.strategy_name == "frame_by_frame":
        if any(len(manager.frame_stack.get(direction, ())) < MIN_FRAME_QUEUE_SIZE for direction in manager.active_directions):
            return True
        return check.has_any_frame_data(manager)
    if proc.strategy_name == "complete_workpiece":
        return any(not manager.queues.get(direction) for direction in manager.active_directions) or check.has_any_workpiece(manager)
    scan = proc.continuous_scan
    stationary = scan.stage == "waiting" or (scan.stage == "fault" and scan.error == ContinuousLidarScan.NO_AXES_ERROR)
    if not stationary or proc.continuous_scan_pending:
        return True
    return any(len(manager.frame_stack.get(d, ())) != 3 for d in manager.active_directions) or check.has_any_continuous_workpiece(manager)


class MotionCleaningPlanning:
    """各规划策略共用的工件占用判定。"""

    def has_any_workpiece(self, frame_queue_manager) -> bool:
        queues = getattr(frame_queue_manager, "queues", {}) or {}
        is_empty_data = getattr(frame_queue_manager, "_is_empty_data", self._is_empty_data)
        for direction_queues in queues.values():
            for queue_data in (direction_queues or {}).values():
                if self._queue_has_workpiece(queue_data, is_empty_data):
                    return True
        return False

    def has_any_frame_data(self, frame_queue_manager) -> bool:
        """查询逐帧队列的非空状态，兼容较旧的 SDK。"""
        occupancy = getattr(type(frame_queue_manager), "has_any_frame_data", None)
        if occupancy is not None:
            return occupancy(frame_queue_manager)
        frame_stack = getattr(frame_queue_manager, "frame_stack", {}) or {}
        for frames in frame_stack.values():
            for frame in frames or []:
                if frame_has_data(frame):
                    return True
        return False

    def has_any_continuous_workpiece(self, frame_queue_manager) -> bool:
        """第三模式任一方向的三个工位中存在原始点云，即表示仍有工件。"""
        for station_slots in (getattr(frame_queue_manager, "frame_stack", {}) or {}).values():
            if any(item is not None for item in (station_slots or [])):
                return True
        return False

    @staticmethod
    def _queue_has_workpiece(queue_data, is_empty_data=None) -> bool:
        if queue_data is None:
            return False
        if isinstance(queue_data, list):
            empty_check = is_empty_data or MotionCleaningPlanning._is_empty_data
            return any(not empty_check(item) for item in queue_data)
        if hasattr(queue_data, "empty"):
            try:
                return not queue_data.empty()
            except Exception:
                return True
        try:
            return len(queue_data) > 0
        except Exception:
            return bool(queue_data)

    @staticmethod
    def _is_empty_data(data) -> bool:
        if data is None:
            return True
        if isinstance(data, dict):
            block = data.get("data")
            if block is None:
                return True
            if hasattr(block, "is_empty") and block.is_empty:
                return True
            return False
        if hasattr(data, "is_empty"):
            return bool(getattr(data, "is_empty"))
        return False
