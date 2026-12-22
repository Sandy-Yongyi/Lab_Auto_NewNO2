"""三种策略共用的底座调整。先独占运动帧并收回 X，确认后左右成对调整 Z。"""

import time
from dataclasses import replace

from model.MovingFrameData import AXIS_LIST_COUNT, AxisData, SendMovingFrameData
from model.motionplan.BasePositionConfig import BASE_NAMES, BASE_TYPES, DEFAULT_BASE_TIMEOUT_S, SIDES, base_move_timeout, base_pairs, base_settings_match
from model.motionplan.BasePositionConfig import normalize_targets, rail_ends, save_base_positions, validate_base_files, validate_base_path
from model.motionplan.continuous_bidirectional.ContinuousLidarScan import ContinuousLidarScan
from model.motionplan.motionutil.DeviceEnableHelper import DEVICE_ENABLE_MASK
from model.motionplan.motionutil.MachineAxisMap import INT16_MAX, INT16_MIN, get_axis_map, get_axis_safe_pos, get_axis_speed_limit
from model.motionplan.motionutil.MotionCleaningPlanning import MotionCleaningPlanning
from model.telemetry.UiState import BaseState
from model.utils.LoggerUtil import logger


Z_INDICES = tuple(tuple(get_axis_map(kind, side)["z"] for side in SIDES) for kind in BASE_TYPES)
BASE_ENABLE_MASK = DEVICE_ENABLE_MASK
MIN_FRAME_QUEUE_SIZE = 1500
Z_SETTLE_FRAMES = 3
INTERLOCK_ERRORS = (ValueError, KeyError, IndexError, TypeError, AttributeError, OSError)


def _feedback(axes, index, field="Pos") -> int | None:
    value = getattr(axes[index], field, None) if index < len(axes) else None
    return value if type(value) is int and INT16_MIN <= value <= INT16_MAX else None


def _z_feedback(axes, field="Pos"):
    return tuple((_feedback(axes, left, field), _feedback(axes, right, field)) for left, right in Z_INDICES)


def _queue_occupied(proc) -> bool:
    """复用生产队列的工件状态，不触发采集或推进 FIFO。"""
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


def _x_axes(proc):
    for cfg in proc.machine_config.values():
        for name, index in get_axis_map(cfg["type"], cfg["install_orietation"]).items():
            if name.startswith("x"):
                yield cfg, name, index, get_axis_safe_pos(cfg, name)


def _check_axes(proc, positions, active_group, *, preparing=False):
    axes = proc.plc_data.AxisList
    if len(axes) != AXIS_LIST_COUNT or any(_feedback(axes, index) is None for index in range(AXIS_LIST_COUNT)):
        raise ValueError("PLC 轴位置反馈不完整")
    pairs = base_pairs(proc.machine_config)
    for cfg, name, index, safe in _x_axes(proc):
        speed = _feedback(axes, index, "Speed")
        if speed is None:
            raise ValueError(f"设备 {cfg['sn']} 的 {name.upper()} 轴速度反馈不完整")
        if not preparing and (axes[index].Pos != safe or speed != 0):
            raise ValueError(f"设备 {cfg['sn']} 的 {name.upper()} 轴未停在安全位置")
    ends = rail_ends(pairs)
    for group, pair in enumerate(pairs):
        for device, position, index, end in zip(pair, positions[group], Z_INDICES[group], ends):
            if not device["min_limit_pos"][0] <= position <= end:
                raise ValueError(f"设备 {device['sn']} 的 Z 轴反馈超出物理行程")
            if _feedback(axes, index, "Speed") is None:
                raise ValueError(f"设备 {device['sn']} 的 Z 轴速度反馈不完整")
            if group != active_group and axes[index].Speed != 0:
                raise ValueError(f"设备 {device['sn']} 的 Z 轴尚未停止")
    for front, rear in zip(positions, positions[1:]):
        if any(a > b for a, b in zip(front, rear)):
            raise ValueError("当前底座顺序异常，请核对左右 Z 轴实际位置")


def _check_environment(proc, occupied: bool):
    if not proc.plc_connected or proc.simulation_mode or proc.manual_chain_shutdown.is_set():
        raise ValueError("请启动软件并连接 PLC")
    if proc.plc_data.Status & 3 != 3:
        raise ValueError("请确认伺服正常且 PLC 处于 PC 自动模式")
    if not proc.device_enable_mask & 1:
        raise ValueError("请在设备控制中开启设备总使能")
    if proc.plc_data.Operate & MotionCleaningPlanning.CLEAN_MODE_BIT:
        raise ValueError("请先关闭清理模式")
    if proc.manual_chain_control & 2 or not proc._manual_chain_is_stopped():
        raise ValueError("请先停止链条，等待停止反馈")
    if proc.lidar_status != 0 or proc.lidar_fault_return_pending or proc.lidar_recovery_required or proc.raw_data_timeout_active or proc.realtime_queue_fault:
        raise ValueError("激光采集异常或正在恢复，请检查采集状态")
    if proc.lidar_status_queue is None:
        raise ValueError("底座调整需要开启实时采集")
    if occupied:
        if proc.strategy_name == "frame_by_frame":
            raise ValueError("请检查各方向的 1500 帧队列，队列不完整或仍有工件")
        raise ValueError("请检查各方向工件队列和工位，队列不完整、仍有工件或扫描未结束")


def _check_interlocks(proc, positions, occupied: bool, active_group, *, preparing=False):
    _check_environment(proc, occupied)
    if proc.device_enable_mask != BASE_ENABLE_MASK:
        raise ValueError("底座调整需要左右八台设备全部使能")
    _check_axes(proc, positions, active_group, preparing=preparing)


def _validate_freshness(proc, message):
    requested_at = message.get("requested_at")
    if message.get("plc_generation") != proc.plc_connection_generation or type(requested_at) not in (int, float) or not 0 <= time.monotonic() - requested_at <= 2:
        raise ValueError("PLC 已重连或请求过期，请重新确认")


class MotionBasePlanning:
    def __init__(self):
        self.state = BaseState()
        self._request: dict[str, object] | None = None
        self._pending_groups: list[int] = []
        self._active_group = 2
        self._deadline = 0.0
        self._move_timeout_s = DEFAULT_BASE_TIMEOUT_S
        self._z_tolerance = 0.0
        self._held: list[tuple[int, int]] = []
        self._settling: dict[int, tuple[int, int]] = {}
        self._sent_speeds = ()
        self._hold_exit = False

    def record_sent(self, frame: SendMovingFrameData) -> None:
        """仅在 PLC 帧成功发送后更新显示，停稳判定始终读取接收帧。"""
        self._sent_speeds = _z_feedback(frame.AxisList, "Speed")

    def set_adjustment(self, proc, message: dict) -> None:
        enabled = message.get("base_adjustment")
        request_id = message.get("base_mode_request_id")
        if self.state.finished or type(enabled) is not bool or type(request_id) is not int or request_id <= self.state.mode_request_id:
            return
        if message.get("plc_generation") != proc.plc_connection_generation:
            return
        self.state = replace(self.state, mode_request_id=request_id)
        if enabled == self.state.adjusting:
            return
        self._request = None
        if not enabled:
            if self.state.stage == "moving":
                self.abort("已关闭设备底座调整")
                proc.device_enable_mask = 0
                return
            proc.device_enable_mask &= 1
            self._hold_exit = True
            self.state = BaseState(request_id=self.state.request_id, mode_request_id=request_id, message="设备底座调整已关闭")
            return
        try:
            _validate_freshness(proc, message)
            _check_environment(proc, _queue_occupied(proc))
            _check_axes(proc, _z_feedback(proc.plc_data.AxisList), None, preparing=True)
            self._move_timeout_s = base_move_timeout(proc.runtime_spray_config.get("base_move_timeout_s", DEFAULT_BASE_TIMEOUT_S))
            tolerance = proc.runtime_spray_config.get("spray_pos_tolerance", 0)
            if type(tolerance) not in (int, float) or not 0 <= tolerance <= INT16_MAX:
                raise ValueError("spray_pos_tolerance 定位公差无效")
            self._z_tolerance = tolerance
        except INTERLOCK_ERRORS as exc:
            self.state = replace(self.state, message=f"未开启设备底座调整，{exc}")
            return
        self._hold_exit = False
        self._deadline = time.monotonic() + self._move_timeout_s
        proc.device_enable_mask = BASE_ENABLE_MASK
        self.state = BaseState(request_id=self.state.request_id, mode_request_id=request_id, adjusting=True, stage="preparing", message="正在将全部 X 轴收回安全位置")

    def _prepare_x(self, proc, frame):
        if time.monotonic() > self._deadline:
            raise ValueError(f"X 轴回安全位置超时（{self._move_timeout_s} 秒）")
        axes = proc.plc_data.AxisList
        stopped = True
        for cfg, name, index, safe in _x_axes(proc):
            axis = axes[index]
            if axis.Pos != safe:
                runtime = proc.runtime_machine_config.get(cfg["sn"], {})
                speed = runtime.get("x_pos_speed", cfg.get("x_pos_speed"))
                limit = get_axis_speed_limit(cfg, name, 0)
                if type(speed) is not int or speed <= 0 or not 0 < limit <= INT16_MAX:
                    raise ValueError(f"设备 {cfg['sn']} 的 X 轴定位速度或速度上限无效")
                frame.AxisList[index] = AxisData(Pos=safe, Speed=min(speed, limit))
            if axis.Pos != safe or axis.Speed != 0:
                stopped = False
        if stopped:
            self.state = replace(self.state, stage="ready", message="全部 X 轴已停在安全位置，请在底座控制中确认目标 Z")

    def request(self, message: dict[str, object]) -> None:
        if not self.state.locked and self._request is None:
            self._request = message

    def snapshot(self, proc):
        positions = _z_feedback(proc.plc_data.AxisList)
        error = ""
        if self.state.stage in ("preparing", "blocked"):
            error = self.state.message
        elif self.state.adjusting and not self.state.locked:
            try:
                _check_interlocks(proc, positions, _queue_occupied(proc), None)
            except INTERLOCK_ERRORS as exc:
                error = str(exc) or "等待完整联锁反馈"
        return replace(self.state, positions=positions, speeds=self._sent_speeds, ready_error=error)

    def abort(self, reason):
        self._request = None
        self._sent_speeds = ()
        if self.state.adjusting or self.state.stage == "moving":
            self.state = replace(self.state, stage="failed", adjusting=False, message=f"底座调整中止，{reason}。请核对实际位置和配置，安全停止后重新启动软件。")
            logger.error(self.state.message)

    def _accept_request(self, proc, positions, message: dict[str, object]):
        request_id = message.get("base_request_id")
        if type(request_id) is not int or request_id <= self.state.request_id:
            raise ValueError("底座请求重复或无效，请重新确认")
        self.state = replace(self.state, request_id=request_id)
        mode_id = message.get("base_mode_request_id")
        if not self.state.adjusting or type(mode_id) is not int or mode_id != self.state.mode_request_id:
            raise ValueError("请先开启设备底座调整，再重新确认")
        if self.state.stage not in ("ready", "rejected"):
            raise ValueError("请等待全部 X 轴停在安全位置后重新确认")
        _validate_freshness(proc, message)
        targets = normalize_targets(proc.machine_config, message.get("base_targets"))
        pairs = base_pairs(proc.machine_config)
        if base_settings_match(pairs, positions, targets):
            raise ValueError("目标与当前底座及配置一致，无需调整")
        order = validate_base_path(positions, targets)
        validate_base_files(proc.machine_config_path, proc.machine_config)
        self._held = list(positions)
        self.state = replace(self.state, stage="moving", targets=targets)
        if positions == targets:
            self._finish(proc, positions)
            return
        self._pending_groups = list(order)
        self._select_next_group()

    def _select_next_group(self):
        group = self._pending_groups.pop(0)
        self._active_group = group
        self._settling.clear()
        left, right = self.state.targets[group]
        self._deadline = time.monotonic() + self._move_timeout_s
        self.state = replace(self.state, message=f"正在调整{BASE_NAMES[group]}，左侧目标 {left} mm，右侧目标 {right} mm")
        logger.info(self.state.message)

    def _z_settled(self, side: int, axis: AxisData) -> bool:
        group = self._active_group
        target = self.state.targets[group][side]
        start = self._held[group][side]
        if axis.Speed != 0 or abs(axis.Pos - target) > self._z_tolerance:
            self._settling.pop(side, None)
            return False
        if not self._z_tolerance or axis.Pos == start:
            # 短距离调整时，初始位置可能已经在公差内，不能把未响应的轴当成到位。
            self._settling.pop(side, None)
            return axis.Pos == target
        # 部分 PLC 在 Z 轴移动期间也返回零速度，经过目标时不能提前切组。
        previous, count = self._settling.get(side, (axis.Pos, 0))
        count = count + 1 if previous == axis.Pos else 1
        self._settling[side] = axis.Pos, count
        return count >= Z_SETTLE_FRAMES

    def _move(self, proc, frame, positions):
        axes = proc.plc_data.AxisList
        targets = self.state.targets
        group = self._active_group
        if time.monotonic() > self._deadline:
            left, right = positions[group]
            left_target, right_target = targets[group]
            raise ValueError(f"{BASE_NAMES[group]}到位超时（{self._move_timeout_s} 秒），左侧 {left}/{left_target} mm，右侧 {right}/{right_target} mm（实际/目标）")
        for i, pair in enumerate(positions):
            if i != group and pair != self._held[i]:
                raise ValueError(f"{BASE_NAMES[i]}的 Z 轴偏离保持位置")
        frame.Operate = BASE_ENABLE_MASK
        settled = tuple(self._z_settled(side, axes[index]) for side, index in enumerate(Z_INDICES[group]))
        if all(settled):
            self._held[group] = positions[group]
            if not self._pending_groups:
                self._finish(proc, positions)
                frame.Operate = 0
                return
            self._select_next_group()
            group = self._active_group
            settled = (False, False)
        pairs = base_pairs(proc.machine_config)
        # 到位公差只用于停稳判定，前后邻车的实测位置仍是本组不可越过的边界。
        upper = positions[group + 1] if group < 2 else rail_ends(pairs)
        for side, name in enumerate(("左侧", "右侧")):
            target = targets[group][side]
            if group > 0 and target < positions[group - 1][side]:
                raise ValueError(f"{name}{BASE_NAMES[group]}目标 {target} mm 小于{BASE_NAMES[group - 1]}实测位置 {positions[group - 1][side]} mm")
            if target > upper[side]:
                raise ValueError(f"{name}{BASE_NAMES[group]}目标超出当前可用行程，目标 {target} mm，上限 {upper[side]} mm")
        for device, index, target, stopped in zip(pairs[group], Z_INDICES[group], targets[group], settled):
            if not stopped and axes[index].Pos != target:
                frame.AxisList[index] = AxisData(Pos=target, Speed=device["z_zeroing_speed"])

    def _finish(self, proc, positions):
        try:
            # 公差内的实测位置可能与目标不同，按实测间距计算各轴可用行程。
            save_base_positions(proc.machine_config_path, proc.machine_config, positions)
        except (OSError, ValueError) as exc:
            raise ValueError(f"六根 Z 轴已到位，配置保存失败，{exc}") from exc
        self.state = replace(self.state, stage="completed", adjusting=False, message="底座已调整，必须重启软件。请点击“安全停止”，等待停止完成后再启动自动喷涂。")
        logger.info(self.state.message)

    def _reject_or_abort(self, proc, message, error):
        if self.state.locked:
            self.abort(str(error))
        elif message is None and self.state.adjusting:
            proc.device_enable_mask &= 1
            self.state = replace(self.state, stage="blocked", message=f"底座准备中止，{error}。排查后请关闭并重新开启设备底座调整。")
            logger.warning(self.state.message)
        elif self.state.stage != "preparing":
            request_id = message.get("base_request_id") if message is not None else None
            if type(request_id) is int and request_id > self.state.request_id:
                self.state = replace(self.state, request_id=request_id)
            self.state = replace(self.state, stage="rejected", message=f"底座未移动，{error}")
            logger.warning(self.state.message)

    def build_moving_frame(self, proc):
        """调整期间每周期独占发帧，等待确认时也不允许自动规划接管。"""
        if self._request is None and not self.state.exclusive and not self._hold_exit:
            return None
        axes = proc.plc_data.AxisList
        frame = SendMovingFrameData(HeartBeat=proc.plc_data.HeartBeat)
        hold = [AxisData(Pos=_feedback(axes, i) or 0) for i in range(AXIS_LIST_COUNT)]
        frame.AxisList = hold.copy()
        message = self._request
        self._request = None
        if self._hold_exit:
            frame.Operate = proc.device_enable_mask & 1
        self._hold_exit = False
        hold_enable = 0
        try:
            occupied = _queue_occupied(proc)
            frame.Status = int(occupied)
            if self.state.finished or self.state.stage == "blocked":
                return frame
            positions = _z_feedback(axes)
            if message is not None:
                if self.state.adjusting:
                    _check_interlocks(proc, positions, occupied, None)
                    hold_enable = BASE_ENABLE_MASK
                self._accept_request(proc, positions, message)
            elif self.state.stage == "moving":
                _check_interlocks(proc, positions, occupied, self._active_group)
            elif self.state.adjusting:
                preparing = self.state.stage == "preparing"
                _check_interlocks(proc, positions, occupied, None, preparing=preparing)
                if preparing:
                    self._prepare_x(proc, frame)
                frame.Operate = BASE_ENABLE_MASK
            if self.state.stage == "moving":
                self._move(proc, frame, positions)
        except INTERLOCK_ERRORS as exc:
            self._reject_or_abort(proc, message, exc)
            # 仅当联锁全部通过且目标校验失败时维持使能，避免产生一个周期的使能关开脉冲。
            frame.Operate = hold_enable if self.state.stage == "rejected" else 0
            frame.AxisList = hold
        return frame
