"""UI-independent orchestration for the industrial control center.

The runtime object owns hardware processes.  This class owns the small,
deterministic state machine that a UI needs: start/stop commands, periodic
status collection, and a snapshot consumable by either wx or PySide6.
"""
from __future__ import annotations
import time
from copy import deepcopy
from queue import Empty
from typing import Any, Protocol
from collections.abc import Callable
from model.utils.QueueUtil import QueueLimits
from model.telemetry.UiState import BaseState, LogEvent, UiState, TaskState
from model.runtime.ShutdownCoordinator import ShutdownCoordinator
from model.motionplan.BasePositionConfig import BaseTargets
from model.motionplan.motionutil.DeviceEnableHelper import DEVICE_ENABLE_MASK, validate_enable_transition
from model.preprogram.PreProgramRepository import PreProgramRepository, ProgramSnapshot


class RuntimePort(Protocol):
    def start_pipeline(self) -> None: ...

    def stop_pipeline(self) -> list[str] | None: ...

    def poll(self) -> dict[str, Any] | None: ...


class ControlCenter:
    """Expose a hardware runtime through UI-neutral commands and snapshots."""

    def __init__(
        self,
        runtime: RuntimePort,
        strategy_name: str,
        chain_speed: int = 25,
        save_chain_speed: Callable[[int], None] | None = None,
        send_control: Callable[[dict[str, Any]], None] | None = None,
        async_stop: bool = False,
    ):
        self._runtime = runtime
        self.preprogram_enabled = getattr(runtime, "preprogram_enabled", False) is True
        self.preprogram_repository: PreProgramRepository | None = getattr(runtime, "preprogram_repository", None)
        self.preprogram_snapshot: ProgramSnapshot = deepcopy(getattr(runtime, "preprogram_snapshot", {}))
        self._save_chain_speed = save_chain_speed
        self._send_control = send_control
        self._async_stop = async_stop
        limits = getattr(runtime, "queue_limits", None) or QueueLimits({})
        self._stop_results = limits.create("stop_results", local=True)
        self._startup_failed = False
        self._base_request_id = 0
        self._base_mode_request_id = 0
        self._base_mode_generation: int | None = None
        self._mode_request_id = 0
        self._mode_generation: int | None = None
        self._local_alarms: tuple[str, ...] = ()
        self._shutdown = ShutdownCoordinator(self._runtime.stop_pipeline, self._stop_results.put) if async_stop else None
        self._state = UiState.empty(strategy_name)
        self._state = self._replace_state(chain_speed=chain_speed, lidars=getattr(runtime, "configured_lidars", ()))

    @property
    def running(self) -> bool:
        return self._state.running

    @property
    def stopping(self) -> bool:
        return self._state.stopping

    @property
    def base_mode_pending(self) -> bool:
        state = self._state
        if not state.running or state.stopping or state.base.finished or state.plc_connection_generation is None:
            return False
        return self._base_mode_generation == state.plc_connection_generation and state.base.mode_request_id < self._base_mode_request_id

    @property
    def mode_pending(self) -> bool:
        state = self._state
        return self._mode_generation is not None and self._mode_generation == state.plc_connection_generation and state.mode_request_id < self._mode_request_id

    @property
    def strategy_name(self) -> str:
        return self._state.strategy_name

    @property
    def control_type(self) -> int:
        return getattr(self._runtime, "control_type", 2)

    @property
    def preview_mode(self) -> bool:
        return self.control_type == 3

    @property
    def control_queue(self):
        return getattr(self._runtime, "control_queue", None)

    @property
    def config_dir(self) -> str | None:
        return getattr(self._runtime, "toml_path", None)

    def is_password_required(self) -> bool:
        checker = getattr(self._runtime, "is_password_required", None)
        return bool(checker()) if callable(checker) else False

    def verify_password(self, password: str) -> bool:
        verifier = getattr(self._runtime, "verify_password", None)
        return bool(verifier(password)) if callable(verifier) else True

    def start(self) -> bool:
        if self.running or self.stopping:
            return False
        self._base_mode_generation = None
        self._mode_generation = None
        self._startup_failed = False
        self._local_alarms = ()
        self._state = self._replace_state(running=True, chain_status="启动中", alarms=(), base=BaseState(), plc_connection_generation=None, device_enable_mask=0,
                                          pc_auto_mode=False, cleaning_mode=False, cleaning_returning=False, cleaning_return_complete=False, cleaning_error="", mode_request_id=0)
        try:
            self._runtime.start_pipeline()
        except Exception as exc:
            self._startup_failed = True
            self._local_alarms = (f"启动失败：{exc}",)
            self._state = self._replace_state(alarms=self._local_alarms)
            self._state = self._state.with_log(LogEvent("ERROR", f"启动失败：{exc}", "startup"))
            self.stop()
            raise
        self._state = self._replace_state(chain_status="运行中")
        return True

    def stop(self) -> bool:
        if not self.running or self.stopping:
            return False
        self._state = self._replace_state(running=False, stopping=True, chain_status="停止中")
        if self._shutdown is not None:
            self._shutdown.request_stop()
            return True
        try:
            errors = self._runtime.stop_pipeline() or []
        except Exception as exc:
            errors = [str(exc)]
        self._finish_async_stop(errors)
        return True

    def _finish_async_stop(self, errors: list[str]) -> None:
        live_workers = getattr(self._runtime, "has_live_workers", lambda: False)()
        if live_workers:
            errors = list(errors) + ["部分进程未退出，禁止重新启动；请检查日志。"]
        self._local_alarms = tuple(dict.fromkeys(self._local_alarms + tuple(map(str, errors))))
        status = "停止失败" if live_workers else ("启动失败" if self._startup_failed else ("停止完成" if not errors else "停止完成（有告警）"))
        self._state = self._replace_state(stopping=live_workers, chain_status=status, alarms=tuple(dict.fromkeys(self._state.alarms + self._local_alarms)))
        if not live_workers:
            self._state = self._replace_state(points=None, boxes=None, task=TaskState(), lidars=getattr(self._runtime, "configured_lidars", ()), base=BaseState(),
                                              device_enable_mask=0, pc_auto_mode=False, cleaning_mode=False, cleaning_returning=False, cleaning_return_complete=False,
                                              cleaning_error="", plc_connection_generation=None)
        for error in errors:
            self._state = self._state.with_log(LogEvent(level="ERROR", message=str(error), source="shutdown"))

    def poll_once(self) -> None:
        try:
            errors = self._stop_results.get_nowait()
        except Empty:
            pass
        else:
            self._finish_async_stop(errors)
        # Shutdown owns the save service and processes until its completion.
        if self.stopping:
            return
        data = self._runtime.poll() or {}
        allowed = {"chain_position", "chain_status", "chain_speed", "chain_speed_mm_s", "device_enable_mask", "pc_auto_mode", "all_devices_safe",
                   "points", "boxes", "devices", "task", "alarms", "lidars", "manual_chain_control", "chain_stopped", "plc_connection_generation",
                   "manual_chain_set_speed", "manual_chain_sent_speed", "base", "mode_request_id", "unsafe_device_axes",
                   "cleaning_mode", "cleaning_returning", "cleaning_return_complete", "cleaning_error"}
        changes = {key: value for key, value in data.items() if key in allowed}
        if "updated" in data:
            if not data["updated"]:
                changes.pop("points", None)
                changes.pop("boxes", None)
            elif not data.get("points_updated", data.get("points") is not None):
                changes.pop("points", None)
        if "alarms" in changes:
            changes["alarms"] = tuple(dict.fromkeys(tuple(changes["alarms"]) + self._local_alarms))
        if not self.running:
            changes.pop("chain_status", None)
        if changes:
            self._state = self._replace_state(**changes)
        for event in data.get("logs", ()):
            self._state = self._state.with_log(self._coerce_log(event))
        if self.running and data.get("fault"):
            self._state = self._state.with_log(LogEvent("ERROR", str(data["fault"]), "watchdog"))
            self.stop()

    def build_ui_state(self) -> UiState:
        return self._state

    def record_ui_event(self, event: LogEvent) -> None:
        self._state = self._state.with_log(event)

    def set_chain_speed(self, speed: int) -> None:
        """Persist the scan speed before notifying an active runtime."""
        if not isinstance(speed, int) or isinstance(speed, bool) or not 1 <= speed <= 50:
            raise ValueError("速度必须为1～50的整数，单位mm/s")
        if self._save_chain_speed is not None:
            self._save_chain_speed(speed)
        self._state = self._replace_state(chain_speed=speed)
        if self.running and self._send_control is not None:
            self._send_control({"lidar_scan_speed": speed})

    def _device_sender(self) -> Callable[[dict[str, Any]], None]:
        if not self.running or self.stopping or self.preview_mode:
            raise RuntimeError("请先启动 PLC 通讯")
        if self._state.plc_connection_generation is None or not any(d.name == "PLC" and d.online for d in self._state.devices):
            raise RuntimeError("PLC 未连接")
        if self._send_control is None:
            raise RuntimeError("设备控制未接入")
        if self.mode_pending:
            raise RuntimeError("请等待模式切换确认")
        if self._state.base.exclusive or self.base_mode_pending:
            raise RuntimeError(self._state.base.message if self._state.base.finished else "请先关闭设备底座调整")
        return self._send_control

    def _request_mode(self, key: str, enabled: bool) -> int:
        send = self._device_sender()
        state = self._state
        if type(enabled) is not bool:
            raise ValueError("模式开关必须为布尔值")
        request_id = max(self._mode_request_id, state.mode_request_id) + 1
        send({key: enabled, "mode_request_id": request_id, "plc_generation": state.plc_connection_generation, "requested_at": time.monotonic()})
        self._mode_request_id = request_id
        self._mode_generation = state.plc_connection_generation
        return request_id

    def set_pc_auto_mode(self, enabled: bool) -> int:
        if not enabled and (self._state.device_enable_mask & 1 or self._state.cleaning_mode):
            raise RuntimeError("请先关闭清理模式和设备总使能")
        return self._request_mode("pc_auto_mode", enabled)

    def _require_master_and_stopped_chain(self) -> None:
        if not self._state.pc_auto_mode or not self._state.device_enable_mask & 1:
            raise RuntimeError("请在自动模式下开启设备总使能")
        if not self._state.chain_stop_confirmed:
            raise RuntimeError("请先停止链条，等待停止反馈")

    def set_cleaning_mode(self, enabled: bool) -> int:
        state = self._state
        if state.cleaning_returning:
            raise RuntimeError("请等待清理模式的 X 轴收回并停稳")
        if enabled:
            self._require_master_and_stopped_chain()
            if state.cleaning_error:
                raise RuntimeError(state.cleaning_error)
        return self._request_mode("cleaning_mode", enabled)

    def set_device_enable_mask(self, mask: int) -> None:
        if type(mask) is not int or not 0 <= mask <= DEVICE_ENABLE_MASK:
            raise ValueError(f"设备使能位必须为 0～{DEVICE_ENABLE_MASK} 的整数")
        send = self._device_sender()
        mask = mask if mask & 1 else 0
        if self._state.cleaning_mode:
            raise RuntimeError("请先关闭清理模式")
        validate_enable_transition(self._state.device_enable_mask, mask, self._state.pc_auto_mode, self._state.all_devices_safe)
        send({"device_enable_mask": mask, "plc_generation": self._state.plc_connection_generation})
        self._state = self._replace_state(device_enable_mask=mask)

    def set_manual_chain_control(self, action: str, speed: int = 0) -> None:
        state = self._state
        if not self.running or self.stopping or self.preview_mode or self._send_control is None or state.plc_connection_generation is None:
            raise RuntimeError("请先启动 PLC 通讯")
        if action != "stop" and (state.base.exclusive or self.base_mode_pending or state.cleaning_mode or self.mode_pending):
            raise RuntimeError(state.base.message if state.base.finished else "清理、底座调整或模式切换期间链条只允许停止")
        self._send_control({"manual_chain_action": action, "manual_chain_speed": speed, "plc_generation": state.plc_connection_generation})

    def set_base_adjustment(self, enabled: bool) -> int:
        state = self._state
        if not self.running or self.stopping or state.plc_connection_generation is None or self._send_control is None:
            raise RuntimeError("请先启动并连接 PLC")
        if self.control_type != 2 or type(enabled) is not bool:
            raise RuntimeError("底座调整需要实时激光采集")
        if state.base.finished:
            raise RuntimeError(state.base.message)
        if enabled and (state.cleaning_mode or self.mode_pending):
            raise RuntimeError("请先关闭清理模式并等待模式切换确认")
        if enabled:
            self._require_master_and_stopped_chain()
        request_id = max(self._base_mode_request_id, state.base.mode_request_id) + 1
        self._send_control({"base_adjustment": enabled, "base_mode_request_id": request_id, "plc_generation": state.plc_connection_generation, "requested_at": time.monotonic()})
        self._base_mode_request_id = request_id
        self._base_mode_generation = state.plc_connection_generation
        return request_id

    def move_bases(self, targets: BaseTargets | tuple[int, int, int]) -> int:
        state = self._state
        if not self.running or self.stopping or state.plc_connection_generation is None or self._send_control is None:
            raise RuntimeError("请先启动并连接 PLC")
        if self.control_type != 2:
            raise RuntimeError("底座调整需要实时激光采集")
        if state.base.locked:
            raise RuntimeError("底座调整已锁定，请停止后重新启动")
        if not state.base.adjusting:
            raise RuntimeError("请在设备控制中开启设备底座调整")
        if state.base.ready_error:
            raise RuntimeError(state.base.ready_error)
        if state.base.stage not in ("ready", "rejected") or self.base_mode_pending:
            raise RuntimeError("请等待设备底座调整就绪")
        if not state.base.positions:
            raise RuntimeError("等待底座位置反馈")
        command: dict[str, Any] = {"base_targets": targets, "plc_generation": state.plc_connection_generation, "requested_at": time.monotonic()}
        command["base_mode_request_id"] = state.base.mode_request_id
        self._base_request_id += 1
        self._send_control({**command, "base_request_id": self._base_request_id})
        return self._base_request_id

    def _replace_state(self, **changes: Any) -> UiState:
        return UiState(**{field: changes.get(field, getattr(self._state, field)) for field in UiState.__dataclass_fields__})

    @staticmethod
    def _coerce_log(event: LogEvent | str) -> LogEvent:
        return event if isinstance(event, LogEvent) else LogEvent(level="INFO", message=str(event))
