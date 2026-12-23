"""wx-free production runtime used by the PySide6 control center.

It owns the same queues and worker processes as the legacy controller.  Qt
polls this object through ``ControlCenter`` instead of using wx timers.
"""

from __future__ import annotations
import os
import time
import queue
import multiprocessing
from math import isfinite
from pathlib import Path
from typing import Any, cast
from collections import deque
from dataclasses import replace
from acquisition_sdk import DataFilter
from model.utils.TomlLoader import TomlLoader
from acquisition_sdk import LidarAcquisitionProcess
from model.utils.UiTelemetry import UiStatusPublisher
from acquisition_sdk import PointCloudSaveService, stop_pipeline
from model.motionplan.motionutil.DeviceEnableHelper import DEVICE_ENABLE_MASK
from model.motionplan.complete_workpiece.PreProgramDispatcher import validate_preprogram_setup
from model.utils.MachineConfigUtil import get_machine_config_path
from model.utils.ConfigurationService import ConfigurationService
from model.utils.LidarDirectionUtil import get_active_lidar_config
from model.runtime.ProcessHealthMonitor import ProcessHealthMonitor
from control.PlcCommunicationProcess import PlcCommunicationProcess
from acquisition_sdk import PointCloudFileProcess, resolve_txt_files
from model.telemetry.UiState import BaseState, DeviceState, LidarState, TaskState
from model.telemetry.RuntimeStateCollector import RuntimeStateCollector
from model.utils.LoggerUtil import logger, manage_log_files, log_directory
from model.utils.QueueUtil import DropOldestQueue, FaultOnFullQueue, QueueLimits
from model.utils.StrategyUtil import is_complete_workpiece_mode, is_preprogram_enabled, strategy_name_from_code
from model.preprogram.PreProgramRepository import PreProgramRepository, ProgramSnapshot
from model.preprogram.CabinetTypeRecognizer import CabinetTypeRecognizer


class PreprogramInput:
    """给完整工件标记入队时间，供 PLC 丢弃清队前仍在分区的旧件。"""

    def __init__(self, output):
        self.output = output

    def put(self, packet):
        return self.output.put({**packet, "preprogram_epoch": time.perf_counter_ns()})

    def cancel_join_thread(self):
        self.output.cancel_join_thread()


class SubprocessRedirect:
    MAX_LOG_CHARS = 4096

    def __init__(self, output_queue, is_stderr: bool = False):
        self.output_queue = output_queue
        self.is_stderr = is_stderr
        self._pending = ""

    def write(self, text: str) -> int:
        self._pending += text
        while "\n" in self._pending:
            line, self._pending = self._pending.split("\n", 1)
            if line.strip():
                self._publish(line.rstrip("\r"))
        self._pending = self._pending[:self.MAX_LOG_CHARS]
        return len(text)

    def flush(self) -> None:
        if self._pending:
            self._publish(self._pending)
            self._pending = ""

    def _publish(self, line: str) -> None:
        try:
            self.output_queue.put_nowait(("stderr" if self.is_stderr else "stdout", line[:self.MAX_LOG_CHARS]))
        except queue.Full:
            pass


class PipelineRuntime:
    """Production mode 2 plus developer TXT/PLC (1) and file-view (3) modes."""

    def __init__(self, config_dir: str | None = None, *, control_type: int = 2, data_path: str | None = None, data_name: str | None = None):
        if type(control_type) is not int or control_type not in (1, 2, 3):
            raise ValueError("control_type 只支持 1/2/3")
        self.control_type = control_type
        self.data_path = os.path.abspath(os.path.expanduser(data_path)) if data_path else None
        self.data_name = data_name
        self.toml_path = config_dir or os.path.join(os.getcwd(), "model", "tomls")
        self.mode_config_path = os.path.join(self.toml_path, "ModeConfig.toml")
        self.mode_config = TomlLoader.load(self.mode_config_path)
        self.strategy_name = strategy_name_from_code(self.mode_config.get("strategy_name"))
        self.preprogram_enabled = is_preprogram_enabled(self.strategy_name, self.mode_config)
        self.cabinet_config = None
        self.preprogram_repository: PreProgramRepository | None = None
        self.preprogram_snapshot: ProgramSnapshot = {}
        if self.preprogram_enabled:
            # 运行参数只在软件启动时加载，启停采集和界面保存都不刷新。
            root = Path(self.toml_path).resolve()
            if root.name.lower() == "tomls":
                root = root.parent
                if root.name.lower() == "model":
                    root = root.parent
            self.preprogram_repository = PreProgramRepository(root / "data" / "PreProgram.db", read_only=control_type == 3)
            self.preprogram_snapshot = self.preprogram_repository.load_all()
        self.read_data_config_path = os.path.join(self.toml_path, "ReadDataConfig.toml")
        self.configuration_service = ConfigurationService(self.read_data_config_path, self.mode_config_path)
        self.read_data_config = self.configuration_service.load_read_data()
        self.sys_config = TomlLoader.load(os.path.join(self.toml_path, "SystemConfig.toml"))
        self.configured_lidars = self._load_configured_lidars()
        self.chain_speed = int(self.read_data_config.get("lidar_scan_speed", 25))
        self.process_heartbeat_interval_s = float(self.read_data_config.get("process_heartbeat_interval_s", 1))
        self.process_unresponsive_timeout_s = int(self.read_data_config.get("process_unresponsive_timeout_s", 60))
        self.queue_limits = QueueLimits(self.read_data_config)
        self.control_queue = cast(FaultOnFullQueue, self.queue_limits.create("control", nonblocking=True))
        self.log_queue = self.queue_limits.create("log")
        self.ui_status_queue = self.queue_limits.create("ui_status")
        self._ui_feedback: dict[str, dict] = {}
        self.processes: list[Any] = []
        self.process_heartbeats: dict[Any, Any] = {}
        self.save_service = None
        self.lidar_acquisition: LidarAcquisitionProcess | None = None
        self.plc_handler: PlcCommunicationProcess | None = None
        self.data_processor = None
        self.file_loader = None
        self.running = False
        self._requested_device_enable_mask = 0
        self._manual_chain_requested = False
        self._base_requested = False
        self._auto_requested = False
        self._last_base_mode_id = 0
        self._last_mode_id = 0
        self._enable_request_id = 0
        self._faults: deque[str] = deque(maxlen=10)
        self.filter = DataFilter()
        self.collector = RuntimeStateCollector(self.log_queue, self.filter, float(self.read_data_config.get("point_cloud_preview_voxel_mm", 10)))
        self.health_monitor = ProcessHealthMonitor(self.process_unresponsive_timeout_s)

    @staticmethod
    def _heartbeat():
        return multiprocessing.Value("d", time.monotonic())

    def _load_configured_lidars(self) -> tuple[LidarState, ...]:
        directions = get_active_lidar_config(self.sys_config)
        if not directions:
            return ()
        config = TomlLoader.load(os.path.join(self.toml_path, "LidarConfig.toml"))
        rows = []
        for side, groups in (("left", ("left_upper", "left")), ("right", ("right_upper", "right")), ("down", ("down",))):
            group_rows = []
            for group in groups:
                for lidar_id in directions.get(group, ()):
                    height = config.get(lidar_id, {}).get("same_origin_offset_y")
                    height = height if type(height) in (int, float) and isfinite(height) else None
                    group_rows.append(LidarState(lidar_id, side, height))
            rows.extend(sorted(group_rows, key=lambda row: float("-inf") if row.height_mm is None else row.height_mm, reverse=True))
        return tuple(rows)

    def _register(self, process: Any, heartbeat: Any) -> None:
        self.processes.append(process)
        self.process_heartbeats[process] = heartbeat

    def _load_start_mode(self) -> dict:
        mode_config = TomlLoader.load(self.mode_config_path)
        configured_strategy = strategy_name_from_code(mode_config.get("strategy_name"))
        if configured_strategy != self.strategy_name or is_preprogram_enabled(configured_strategy, mode_config) != self.preprogram_enabled:
            raise ValueError("运行策略已变更，请重新启动软件后启动设备")
        if self.preprogram_enabled:
            origin = self.configuration_service.load_read_data().get("translate_data_origin")
            if type(origin) is not int or origin != 1:
                raise ValueError("预编程要求 ReadDataConfig.toml 中的 translate_data_origin = 1（统一原点）")
            partition = TomlLoader.load(os.path.join(self.toml_path, "ProcessConfig.toml")).get("find_boundary_type")
            if type(partition) is not int or partition != 2:
                raise ValueError("预编程要求 ProcessConfig.toml 中的 find_boundary_type = 2（自动分区）")
            if self.control_type != 3:
                self.cabinet_config = TomlLoader.load(os.path.join(self.toml_path, "CabinetTypeConfig.toml"))
                CabinetTypeRecognizer(self.cabinet_config)
        return mode_config

    def start_pipeline(self) -> None:
        if self.running:
            return
        if self.has_live_workers():
            raise RuntimeError("仍有工作进程未退出，禁止重新启动")
        mode_config = self._load_start_mode()
        files = resolve_txt_files(self.data_path, self.data_name) if self.control_type in (1, 3) else ()
        if self.control_type == 1 and self.strategy_name not in ("frame_by_frame", "complete_workpiece"):
            raise ValueError("TXT 联调目前支持 strategy_name=1/2，不支持策略 3")
        if self.control_type != 3:
            machine_path = get_machine_config_path(self.toml_path, self.strategy_name)
            try:
                machines = TomlLoader.load(machine_path)
            except (OSError, ValueError) as exc:
                raise ValueError(f"设备配置无法加载：{machine_path}；{exc}") from exc
            if self.preprogram_enabled:
                spray = TomlLoader.load(os.path.join(self.toml_path, "SprayConfig.toml"))
                validate_preprogram_setup(machines, spray, self.configuration_service.load_read_data())
        self._ui_feedback.clear()
        self._requested_device_enable_mask = 0
        self._manual_chain_requested = False
        self._base_requested = False
        self._auto_requested = False
        self._last_base_mode_id = 0
        self._last_mode_id = 0
        # 新进程只处理本次启动后的确认和使能请求。停机期间保存的参数已从 TOML 重读。
        self.control_queue = cast(FaultOnFullQueue, self.queue_limits.create("control", nonblocking=True))
        self.ui_status_queue = self.queue_limits.create("ui_status")
        self._faults.clear()
        if self.control_type != 3:
            manage_log_files(log_directory)
        self.mode_config = mode_config
        spray_mode = int(self.mode_config.get("spray_mode", 0) or 0)
        txt_frame_replay = self.control_type == 1 and self.strategy_name == "frame_by_frame"
        realtime_overflow = multiprocessing.Event() if self.control_type == 2 else None
        raw_channel = "txt_frames" if txt_frame_replay else "realtime_frames" if self.strategy_name == "frame_by_frame" else "raw_workpieces"
        raw_data_queue = self.queue_limits.create(raw_channel, drop_oldest=txt_frame_replay, overflow=realtime_overflow)
        acquisition_output = PreprogramInput(raw_data_queue) if self.preprogram_enabled else raw_data_queue
        pulse_queue = self.queue_limits.create("pulse", drop_oldest=True)
        viz_queue = self.queue_limits.create("preview")
        self.collector.set_visualization_queue(viz_queue)
        machine_data_queue = None
        if self.control_type == 1:
            from control.DataProcessWorker import DataProcessWorker
            heartbeat = self._heartbeat()
            loader = DataProcessWorker(acquisition_output, pulse_queue, viz_queue, self.data_path,
                                       data_name=self.data_name, strategy_name=self.strategy_name,
                                       config_dir=self.toml_path, heartbeat=heartbeat,
                                       heartbeat_interval_s=self.process_heartbeat_interval_s)
            if not loader._discover_point_cloud_datasets():
                raise ValueError("未找到符合原点配置的 TXT 数据集；独立原点请使用 left_/right_ 等方向前缀")
            self.running = True
            loader.stdout = SubprocessRedirect(self.log_queue)
            loader.stderr = SubprocessRedirect(self.log_queue, is_stderr=True)
            loader.start()
            self.file_loader = loader
            self._register(loader, heartbeat)
        elif self.control_type == 3:
            heartbeat = self._heartbeat()
            loader = PointCloudFileProcess(files, viz_queue, self.ui_status_queue, heartbeat, self.process_heartbeat_interval_s,
                                           read_data_config=self.read_data_config, replay_directory=bool(self.data_path and os.path.isdir(self.data_path)))
            self.running = True
            loader.start()
            self.file_loader = loader
            self._register(loader, heartbeat)
            return
        else:
            self.running = True
        if self.control_type == 2 and spray_mode == 0:
            self.save_service = PointCloudSaveService.from_config_file(self.read_data_config_path, os.path.join(os.getcwd(), "data", "points"), viz_queue,)
            self.save_service.start()
            self._register(self.save_service.worker, self.save_service.heartbeat)
            heartbeat = self._heartbeat()
            lidar = LidarAcquisitionProcess(
                pulse_queue=pulse_queue, raw_data_queue=acquisition_output, viz_queue=viz_queue,
                lidar_config=get_active_lidar_config(self.sys_config), config_dir=self.toml_path,
                strategy_name=self.strategy_name, heartbeat=heartbeat,
                heartbeat_interval_s=self.process_heartbeat_interval_s,
                save_pool_descriptor=self.save_service.pool.descriptor, save_task_queue=self.save_service.task_queue,
                save_ack_queue=self.save_service.ack_queue, save_status_queue=self.save_service.status_queue,
                stop_event=self.save_service.stop_event,
            )
            self.lidar_acquisition = lidar
            lidar.daemon = True
            lidar.ui_status = UiStatusPublisher(self.ui_status_queue, "lidar")
            lidar.stdout = SubprocessRedirect(self.log_queue)
            lidar.stderr = SubprocessRedirect(self.log_queue, is_stderr=True)
            lidar.start()
            self._register(lidar, heartbeat)
        if is_complete_workpiece_mode(self.strategy_name):
            from control.DataProcessingProcess import DataProcessingProcess
            machine_data_queue = self.queue_limits.create("processed_workpieces", overflow=realtime_overflow)
            heartbeat = self._heartbeat()
            processor = DataProcessingProcess(raw_data_queue, machine_data_queue, viz_queue, self.toml_path, heartbeat,
                                              self.process_heartbeat_interval_s, cabinet_config=self.cabinet_config)
            processor.daemon = True
            processor.stdout = SubprocessRedirect(self.log_queue)
            processor.stderr = SubprocessRedirect(self.log_queue, is_stderr=True)
            processor.start()
            self.data_processor = processor
            self._register(processor, heartbeat)
        heartbeat = self._heartbeat()
        plc = PlcCommunicationProcess.create(
            strategy_name=self.strategy_name, raw_data_queue=raw_data_queue, pulse_queue=pulse_queue,
            control_queue=self.control_queue, machine_data_queue=machine_data_queue, heartbeat=heartbeat,
            heartbeat_interval_s=self.process_heartbeat_interval_s, config_dir=self.toml_path,
        )
        if self.preprogram_enabled:
            plc.preprogram_snapshot = self.preprogram_snapshot
        plc.lidar_status_queue = getattr(self.lidar_acquisition, "lidar_status_queue", None)
        plc.daemon = True
        plc.txt_frame_replay = txt_frame_replay
        if isinstance(raw_data_queue, DropOldestQueue):
            plc.txt_replay_queue_limit = raw_data_queue.capacity
        plc.realtime_overflow = realtime_overflow
        plc.ui_status = UiStatusPublisher(self.ui_status_queue, "plc")
        plc.stdout = SubprocessRedirect(self.log_queue)
        plc.stderr = SubprocessRedirect(self.log_queue, is_stderr=True)
        plc.start()
        self.plc_handler = plc
        self._register(plc, heartbeat)
        logger.info("PySide6 production pipeline started")

    def stop_pipeline(self) -> list[str]:
        if not self.running and not self.processes and self.save_service is None:
            return []
        self.running = False
        if self.save_service is not None:
            self.save_service.stop_event.set()
        errors = []
        plc = self.plc_handler
        if (self._manual_chain_requested or self._base_requested or self._auto_requested) and plc is not None and plc.is_alive():
            plc.manual_chain_shutdown.set()
            if not plc.manual_chain_stop_sent.wait(timeout=3):
                errors.append("软件停止前未能确认设备和链条停止命令已发送")
        errors.extend(stop_pipeline(
            list(self.processes), self.lidar_acquisition, self.save_service,
            int(self.read_data_config.get("point_cloud_acquisition_stop_timeout_s", 15)),
            int(self.read_data_config.get("point_cloud_save_shutdown_timeout_s", 120)),
        ) or [])
        if self.has_live_workers():
            return list(errors or []) + ["部分进程未退出，共享资源已保留"]
        self.processes = []
        self.process_heartbeats = {}
        self.save_service = None
        self.lidar_acquisition = None
        self.plc_handler = None
        self.data_processor = None
        self.file_loader = None
        self._ui_feedback.clear()
        self.collector.set_visualization_queue(None)
        return errors

    def has_live_workers(self) -> bool:
        return any(process.is_alive() for process in self.processes)

    def poll(self) -> dict[str, Any]:
        snapshot = self.collector.poll()
        for _ in range(32):
            try:
                message = self.ui_status_queue.get_nowait()
            except queue.Empty:
                break
            if isinstance(message, dict) and message.get("source") in {"plc", "lidar", "files"}:
                self._ui_feedback[message["source"]] = message
                if message.get("device_enable_error") and message.get("device_enable_request_id") == self._enable_request_id:
                    self._requested_device_enable_mask = int(message.get("device_enable_mask", 0))
        fault = self.health_monitor.check(self.processes, self.process_heartbeats, self.save_service, now=time.monotonic()) if self.running else None
        if fault is not None:
            if not self._faults or self._faults[-1] != fault.detail:
                self._faults.append(fault.detail)
            snapshot["fault"] = fault.detail
        snapshot["chain_speed"] = self.chain_speed
        snapshot["chain_status"] = "运行中" if self.running else "待机"
        snapshot["lidars"] = self.configured_lidars
        if self.control_type == 3:
            feedback = self._ui_feedback.get("files", {})
            detail = feedback.get("detail", "等待导入 TXT 点云" if self.running else "待机")
            if feedback.get("state") == "error":
                snapshot["fault"] = detail
                if detail not in self._faults:
                    self._faults.append(detail)
            snapshot["chain_status"] = detail
            snapshot["task"] = TaskState(name="TXT 点云查看", stage=detail)
            snapshot["devices"] = tuple(DeviceState(name, False, "文件查看 · 不启用") for name in ("PLC", "激光", "伺服"))
            snapshot["alarms"] = tuple(self._faults)
            return snapshot
        now = time.monotonic()

        def device_feedback(source, worker):
            feedback = self._ui_feedback.get(source, {})
            alive = worker is not None and worker.is_alive()
            fresh = bool(feedback) and 0 <= now - float(feedback.get("timestamp", 0)) <= 5
            online = bool(alive and fresh and feedback.get("connected"))
            detail = "通讯正常" if online else ("等待通讯反馈" if alive else "未连接")
            if alive and fresh and not feedback.get("connected"):
                detail = "仿真模式" if feedback.get("simulated") else "设备通讯异常"
            return online, detail
        plc_online, plc_detail = device_feedback("plc", self.plc_handler)
        lidar_online, lidar_detail = device_feedback("lidar", self.lidar_acquisition)
        if self.control_type == 2 and self.lidar_acquisition is not None and self.lidar_acquisition.is_alive():
            samples = self._ui_feedback.get("lidar", {}).get("lidar_samples", {})
            snapshot["lidars"] = self._lidars_with_samples(samples, now)
        if self.control_type == 1:
            lidar_online, lidar_detail = False, "TXT 联调 · 不启用激光"
        plc_feedback = self._ui_feedback.get("plc", {})
        base = plc_feedback.get("base", BaseState())
        snapshot["base"] = base if plc_online else replace(base, positions=(), speeds=(), ready_error="等待 PLC 连接")
        snapshot["chain_speed_mm_s"] = float(plc_feedback["chain_speed_mm_s"]) if plc_online and "chain_speed_mm_s" in plc_feedback else None
        snapshot["manual_chain_control"] = plc_feedback.get("manual_chain_control", 0) if plc_online else 0
        snapshot["manual_chain_set_speed"] = plc_feedback.get("manual_chain_set_speed", 25) if plc_online else 25
        snapshot["manual_chain_sent_speed"] = plc_feedback.get("manual_chain_sent_speed") if plc_online else None
        snapshot["chain_stopped"] = plc_feedback.get("chain_stopped") if plc_online else None
        snapshot["plc_connection_generation"] = plc_feedback.get("plc_generation") if plc_online else None
        snapshot["device_enable_mask"] = self._device_mask(plc_online, plc_feedback, base)
        feedback_task = plc_feedback.get("task")
        snapshot["task"] = feedback_task if plc_online and isinstance(feedback_task, TaskState) else TaskState(stage="等待 PLC 任务反馈" if self.running else "待机")
        if plc_online:
            snapshot["chain_position"] = int(plc_feedback.get("pulse", 0))
            if self.running:
                motion = plc_feedback.get("motion", "stopped")
                snapshot["chain_status"] = {"moving_forward": "链条前进", "moving_reverse": "链条后退", "stopped": "链条停止"}.get(motion, "运行中")
        plc_status = plc_feedback.get("plc_status") if plc_online else None
        snapshot["pc_auto_mode"] = plc_online and plc_feedback.get("pc_auto_mode") is True
        snapshot["cleaning_mode"] = plc_online and plc_feedback.get("cleaning_mode") is True
        snapshot["cleaning_returning"] = snapshot["cleaning_mode"] and plc_feedback.get("cleaning_returning") is True
        snapshot["cleaning_return_complete"] = plc_online and not snapshot["cleaning_mode"] and plc_feedback.get("cleaning_return_complete") is True
        snapshot["cleaning_error"] = plc_feedback.get("cleaning_error", "等待清理条件反馈") if plc_online else ""
        snapshot["mode_request_id"] = plc_feedback.get("mode_request_id", 0) if plc_online else 0
        snapshot["all_devices_safe"] = bool(plc_online and plc_feedback.get("all_devices_safe", False))
        snapshot["unsafe_device_axes"] = plc_feedback.get("unsafe_device_axes", ()) if plc_online else ()
        servo_ready = plc_status is not None and bool(int(plc_status) & 1)
        servo_detail = "伺服状态待反馈" if plc_online else "等待 PLC"
        if plc_status is not None:
            servo_detail = "正常" if servo_ready else "异常"
        snapshot["devices"] = (
            DeviceState("PLC", plc_online, plc_detail),
            DeviceState("激光", lidar_online, lidar_detail),
            DeviceState("伺服", servo_ready, servo_detail),
        )
        snapshot["alarms"] = self._device_alarms(plc_online, plc_feedback, snapshot["all_devices_safe"], servo_ready)
        return snapshot

    def _device_mask(self, online: bool, feedback: dict, base: BaseState) -> int:
        if not online or base.finished or feedback.get("pc_auto_mode") is False:
            self._requested_device_enable_mask = 0
            self._last_mode_id = -1
        elif base.adjusting or feedback.get("cleaning_mode") or base.mode_request_id != self._last_base_mode_id or feedback.get("mode_request_id", 0) != self._last_mode_id:
            # 清理和底座接管会清空单机选择，以控制进程确认的掩码为准。
            self._requested_device_enable_mask = int(feedback.get("device_enable_mask", 0))
            if base.adjusting or feedback.get("cleaning_mode"):
                self._requested_device_enable_mask &= 1
            self._last_base_mode_id = base.mode_request_id
            self._last_mode_id = feedback.get("mode_request_id", 0)
        return self._requested_device_enable_mask

    def _lidars_with_samples(self, samples, now) -> tuple[LidarState, ...]:
        rows = []
        for row in self.configured_lidars:
            sample = samples.get(row.lidar_id)
            if sample is not None and 0 <= now - sample[1] <= 5:
                row = replace(row, occlusion_count=sample[0])
            rows.append(row)
        return tuple(rows)

    def _device_alarms(self, plc_online, plc_feedback, all_devices_safe, servo_ready) -> tuple[str, ...]:
        alarms = tuple(self._faults)
        base = plc_feedback.get("base", BaseState())
        if base.stage == "failed":
            alarms = (base.message, *alarms)
        replay_fault = plc_feedback.get("txt_replay_fault")
        if replay_fault:
            alarms = (replay_fault,) + alarms
        realtime_fault = plc_feedback.get("realtime_queue_fault")
        if realtime_fault:
            alarms = (realtime_fault,) + alarms
        if plc_feedback.get("preprogram_error"):
            alarms = (plc_feedback["preprogram_error"], *alarms)
        if plc_online and self.strategy_name == "frame_by_frame":
            lidar_status = plc_feedback.get("lidar_status")
            fault_text = {1: "激光有遮挡", 2: "激光异常", 3: "激光断连"}.get(lidar_status)
            returning = plc_feedback.get("lidar_fault_return_pending", False)
            if fault_text:
                if all_devices_safe and not returning:
                    lidar_notice = f"{fault_text}，设备已回到安全位置。"
                elif servo_ready:
                    lidar_notice = f"{fault_text}，设备正在回安全位置。"
                else:
                    lidar_notice = f"{fault_text}，等待确认设备安全位置。"
                alarms = (lidar_notice,) + alarms
            elif lidar_status == 0 and plc_feedback.get("lidar_recovered"):
                if returning:
                    lidar_notice = "激光已恢复正常，设备正在回安全位置。" if servo_ready else "激光已恢复正常，等待确认设备安全位置。"
                    alarms = (lidar_notice,) + alarms
                elif plc_feedback.get("lidar_recovery_required"):
                    alarms = ("激光已恢复正常，正在确认工件通过。",) + alarms
        return alarms

    def save_chain_speed(self, speed: int) -> None:
        if self.control_type == 3:
            raise RuntimeError("文件查看模式不能修改生产配置")
        self.configuration_service.save_chain_speed(speed)
        self.read_data_config["lidar_scan_speed"] = speed
        self.chain_speed = speed

    def send_control(self, command: dict[str, Any]) -> None:
        if self.control_type == 3:
            raise RuntimeError("文件查看模式不能发送设备命令")
        is_enable_request = "device_enable_mask" in command
        if is_enable_request:
            command = {**command, "device_enable_request_id": self._enable_request_id + 1}
        try:
            self.control_queue.put_nowait(command)
        except queue.Full:
            raise RuntimeError("PLC 命令队列已满，请等待 PLC 处理后重试") from None
        if command.get("manual_chain_action") == "open":
            self._manual_chain_requested = True
        if command.get("pc_auto_mode") is True:
            self._auto_requested = True
        if "base_targets" in command or command.get("base_adjustment") is True:
            self._base_requested = True
        if is_enable_request:
            self._enable_request_id += 1
            mask = int(command["device_enable_mask"]) & DEVICE_ENABLE_MASK
            self._requested_device_enable_mask = mask if mask & 1 else 0

    def is_password_required(self) -> bool:
        if self.control_type == 3:
            return False
        return self.configuration_service.is_password_required()

    def verify_password(self, password: str) -> bool:
        return password == self.configuration_service.get_configured_password()
