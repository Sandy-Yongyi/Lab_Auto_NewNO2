"""三种策略共用的底座调整。确认后由 PLC 循环独占运动帧，左右成对到位后才切换设备。"""

import time
from dataclasses import replace

from model.MovingFrameData import AXIS_LIST_COUNT, AxisData, SendMovingFrameData
from model.motionplan.BasePositionConfig import BASE_TYPES, SIDES, base_pairs, base_settings_match, normalize_targets, rail_ends, save_base_positions, validate_base_files
from model.motionplan.continuous_bidirectional.ContinuousLidarScan import ContinuousLidarScan
from model.motionplan.motionutil.MachineAxisMap import INT16_MAX, INT16_MIN, get_axis_map, get_axis_safe_pos
from model.motionplan.motionutil.MotionCleaningPlanning import MotionCleaningPlanning
from model.telemetry.UiState import BaseState
from model.utils.LoggerUtil import logger


BASE_NAMES = ("内翻转", "侧面云雀", "顶底云雀")
Z_INDICES = tuple(tuple(get_axis_map(kind, side)["z"] for side in SIDES) for kind in BASE_TYPES)
BASE_ENABLE_MASK = 1 | sum(1 << (sn + 1) for sn in (0, 1, 2, 4, 5, 6))
MIN_FRAME_QUEUE_SIZE = 1500


def _position(axes, index):
    value = getattr(axes[index], "Pos", None) if index < len(axes) else None
    return value if type(value) is int and INT16_MIN <= value <= INT16_MAX else None


def _positions(axes):
    return tuple(tuple(_position(axes, index) for index in pair) for pair in Z_INDICES)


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


def _check_axes(proc, positions, active_group):
    axes = proc.plc_data.AxisList
    if len(axes) != AXIS_LIST_COUNT or any(_position(axes, index) is None for index in range(AXIS_LIST_COUNT)):
        raise ValueError("PLC 轴位置反馈不完整")
    pairs = base_pairs(proc.machine_config)
    for cfg in proc.machine_config.values():
        for name, index in get_axis_map(cfg["type"], cfg["install_orietation"]).items():
            if name.startswith("x") and (axes[index].Pos != get_axis_safe_pos(cfg, name) or getattr(axes[index], "Speed", None) != 0):
                raise ValueError(f"设备 {cfg['sn']} 的 {name.upper()} 轴未停在安全位置")
    ends = rail_ends(pairs)
    for group, pair in enumerate(pairs):
        for device, position, index, end in zip(pair, positions[group], Z_INDICES[group], ends):
            if not device["min_limit_pos"][0] <= position <= end:
                raise ValueError(f"设备 {device['sn']} 的 Z 轴反馈超出物理行程")
            if group != active_group and getattr(axes[index], "Speed", None) != 0:
                raise ValueError(f"设备 {device['sn']} 的 Z 轴尚未停止")
    for front, rear in zip(positions, positions[1:]):
        if any(a > b for a, b in zip(front, rear)):
            raise ValueError("当前底座顺序异常，请核对左右 Z 轴实际位置")


def _check_interlocks(proc, positions, occupied: bool, active_group):
    if not proc.plc_connected or proc.simulation_mode or proc.manual_chain_shutdown.is_set():
        raise ValueError("请启动软件并连接 PLC")
    if proc.plc_data.Status & 3 != 3:
        raise ValueError("请确认伺服正常且 PLC 处于 PC 自动模式")
    if not proc.device_enable_mask & 1:
        raise ValueError("请在设备控制中开启设备总使能")
    if proc.device_enable_mask & BASE_ENABLE_MASK != BASE_ENABLE_MASK:
        raise ValueError("请开启左右内翻转、侧面云雀、顶底云雀的运动")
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
    _check_axes(proc, positions, active_group)


class MotionBasePlanning:
    def __init__(self):
        self.state = BaseState()
        self._request: dict[str, object] | None = None
        self._active_group = 2
        self._deadline = 0.0
        self._initial = ()

    def request(self, message: dict[str, object]) -> None:
        if not self.state.locked and self._request is None:
            self._request = message

    def snapshot(self, proc):
        positions = _positions(proc.plc_data.AxisList)
        error = ""
        if not self.state.locked:
            try:
                _check_interlocks(proc, positions, _queue_occupied(proc), None)
            except (ValueError, AttributeError, KeyError, TypeError, OSError) as exc:
                error = str(exc) or "等待完整联锁反馈"
        return replace(self.state, positions=positions, ready_error=error)

    def abort(self, reason):
        self._request = None
        if self.state.stage == "moving":
            self.state = replace(self.state, stage="failed", message=f"底座调整中止，{reason}。请核对实际位置和配置，停止后重新启动。")
            logger.error(self.state.message)

    def _accept_request(self, proc, positions, message: dict[str, object], occupied: bool):
        request_id = message.get("base_request_id")
        if type(request_id) is not int or request_id <= self.state.request_id:
            raise ValueError("底座请求重复或无效，请重新确认")
        self.state = BaseState(request_id=request_id)
        requested_at = message.get("requested_at")
        if message.get("plc_generation") != proc.plc_connection_generation or not isinstance(requested_at, (int, float)) or not 0 <= time.monotonic() - requested_at <= 2:
            raise ValueError("PLC 已重连或请求过期，请重新确认")
        targets = normalize_targets(proc.machine_config, message.get("base_targets"))
        _check_interlocks(proc, positions, occupied, None)
        pairs = base_pairs(proc.machine_config)
        if base_settings_match(pairs, positions, targets):
            raise ValueError("联动后目标与当前底座及配置一致，无需调整")
        # 固定从后往前移动。回调时，后车不能越过尚未开始移动的前车。
        for group in (1, 2):
            if targets[group] < max(positions[group - 1]):
                raise ValueError(f"{BASE_NAMES[group]}会越过前车，请先单独调低{BASE_NAMES[group - 1]}的位置")
        validate_base_files(proc.machine_config_path, proc.machine_config)
        self._initial = positions
        self.state = replace(self.state, stage="moving", targets=targets)
        if positions == tuple((z, z) for z in targets):
            self._finish(proc)
            return
        self._select_group(proc, 2)

    def _select_group(self, proc, group):
        self._active_group = group
        target = self.state.targets[group]
        pair = base_pairs(proc.machine_config)[group]
        travel_time = max(abs(target - start) / device["z_zeroing_speed"] for start, device in zip(self._initial[group], pair))
        self._deadline = time.monotonic() + 5 + 2 * travel_time
        self.state = replace(self.state, message=f"正在调整{BASE_NAMES[group]}，等待左右 Z 轴到达 {target} mm")
        logger.info(self.state.message)

    def _move(self, proc, frame, positions):
        axes = proc.plc_data.AxisList
        targets = self.state.targets
        group = self._active_group
        if time.monotonic() > self._deadline:
            raise ValueError(f"{BASE_NAMES[group]}左右到位超时")
        for i, pair in enumerate(positions):
            if i != group and pair != (self._initial[i] if i < group else (targets[i], targets[i])):
                raise ValueError(f"{BASE_NAMES[i]}的 Z 轴偏离保持位置")
        frame.Operate = BASE_ENABLE_MASK
        if positions[group] == (targets[group], targets[group]) and all(axes[index].Speed == 0 for index in Z_INDICES[group]):
            if group == 0:
                self._finish(proc)
                frame.Operate = 0
                return
            self._select_group(proc, group - 1)
            group -= 1
        pairs = base_pairs(proc.machine_config)
        # 后车停稳后，按左右最新反馈重新检查本组可到达的绝对位置。
        upper = positions[group + 1] if group < 2 else rail_ends(pairs)
        if targets[group] > min(upper):
            raise ValueError(f"{BASE_NAMES[group]}目标超出当前可用行程")
        for device, index in zip(pairs[group], Z_INDICES[group]):
            if axes[index].Pos != targets[group]:
                frame.AxisList[index] = AxisData(Pos=targets[group], Speed=device["z_zeroing_speed"])

    def _finish(self, proc):
        try:
            save_base_positions(proc.machine_config_path, proc.machine_config, self.state.targets)
        except (OSError, ValueError) as exc:
            raise ValueError(f"六根 Z 轴已到位，配置保存失败，{exc}") from exc
        self.state = replace(self.state, stage="completed", message="左右六根 Z 轴均已到位，配置已保存。请点击“安全停止”，等待停止完成后再启动自动喷涂。")
        logger.info(self.state.message)

    def build_moving_frame(self, proc):
        """空闲时交还正常规划。执行中、执行失败或已完成时禁止旧规划接管。"""
        if self._request is None and not self.state.locked:
            return None
        axes = proc.plc_data.AxisList
        frame = SendMovingFrameData(HeartBeat=proc.plc_data.HeartBeat)
        frame.AxisList = [AxisData(Pos=_position(axes, i) or 0) for i in range(AXIS_LIST_COUNT)]
        try:
            occupied = _queue_occupied(proc)
            frame.Status = int(occupied)
            positions = _positions(axes)
            message = self._request
            if message is not None:
                self._request = None
                self._accept_request(proc, positions, message, occupied)
            elif self.state.stage == "moving":
                _check_interlocks(proc, positions, occupied, self._active_group)
            if self.state.stage == "moving":
                self._move(proc, frame, positions)
        except (ValueError, KeyError, IndexError, TypeError, AttributeError, OSError) as exc:
            if self.state.locked:
                self.abort(str(exc))
            else:
                self._request = None
                self.state = replace(self.state, stage="rejected", message=f"底座未移动，{exc}")
                logger.warning(self.state.message)
            frame.Operate = 0
        return frame
