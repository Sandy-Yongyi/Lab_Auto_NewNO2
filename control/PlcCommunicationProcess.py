import os
import sys
import time
import copy
import math
import queue
import multiprocessing
from queue import Empty
from typing import Any, cast
from acquisition_sdk import BlockData
from acquisition_sdk import PlcManager
from acquisition_sdk import AxisFrameData
from multiprocessing.synchronize import Event
from model.utils.TomlLoader import TomlLoader
from acquisition_sdk import FrameQueueManager
from model.telemetry.UiState import TaskState
from model.utils.UiTelemetry import UiStatusPublisher
from model.motionplan.BasePositionConfig import constrain_spray_strokes
from model.motionplan.MotionBasePlanning import MotionBasePlanning
from model.utils.UiTaskFeedback import build_task_summary
from model.utils.ProcessHeartbeat import ProcessHeartbeat
from model.utils.LoggerUtil import check_and_rotate_log, logger
from model.utils.QueueUtil import DEFAULT_QUEUE_LIMITS, DropOldestQueue
from model.motionplan.complete_workpiece.gun_distributors.GunDistributor import GunDistributor
from model.motionplan.motionutil.DeviceEnableHelper import AUTO_MODE_BIT, CLEAN_MODE_BIT, DEVICE_ENABLE_MASK, validate_enable_transition
from model.motionplan.motionutil.MotionCleaningPlanning import hold_axes, position_x_axes, spray_position_tolerance, workpiece_queue_occupied
from model.motionplan.frame_by_frame.FrameSearchHelper import get_frame_fifo_step_mm
from model.motionplan.continuous_bidirectional.ContinuousLidarScan import ContinuousLidarScan
from model.MovingFrameData import LIDAR_LIST_COUNT, ReceiveMovingFrameData, SendMovingFrameData
from model.motionplan.frame_by_frame.MotionFrameByFramePlanning import MotionFrameByFramePlanning
from model.motionplan.complete_workpiece.MotionCompleteWorkpiecePlanning import MotionCompleteWorkpiecePlanning
from model.preprogram.PreProgramRepository import ProgramSnapshot
from model.utils.StrategyUtil import is_complete_workpiece_mode, is_continuous_bidirectional_mode, validate_strategy_name
from model.motionplan.continuous_bidirectional.MotionContinuousBidirectionalPlanning import MotionContinuousBidirectionalPlanning
from model.utils.MachineConfigUtil import MACHINE_OFFSET_KEYS, get_machine_config_path, normalize_machine_config_offsets, normalize_machine_offset_values, resolve_spray_functions


class SimulatedPlcData:
    def __init__(self):
        self.ChainPulse = 0.0
        self.ChainSpeed = 0
        self.ChainStatus = "stopped"
        self.ChainCountCM = 0
        self.HeartBeat = 0
        self.Status = 1
        self.Operate = 0
        self.AxisList = []


class PlcCommunicationProcess(multiprocessing.Process):
    def _text(self, chinese, english):
        return english if is_continuous_bidirectional_mode(self.strategy_name) else chinese

    def __init__(self, raw_data_queue, pulse_queue, control_queue, machine_data_queue=None, strategy_name="frame_by_frame",
                 heartbeat=None, heartbeat_interval_s: float = 1.0, config_dir=None):
        super().__init__()
        self.raw_data_queue = raw_data_queue
        self.pulse_queue = pulse_queue
        self.control_queue = control_queue
        self.device_enable_mask = 0
        self.pc_auto_mode = False
        self.cleaning_mode = False
        self.cleaning_returning = False
        self.cleaning_return_complete = False
        self.mode_request_id = 0
        self._cleaning_interruption = ""
        self.manual_chain_control = 0
        self._manual_chain_direction_bit = 4
        self.manual_chain_speed = 0
        self.manual_chain_set_speed = 25
        self.manual_chain_shutdown = multiprocessing.Event()
        self.manual_chain_stop_sent = multiprocessing.Event()
        self._manual_chain_sent_speed = None
        self._manual_chain_stop_samples = 0
        self._manual_chain_pulses = []
        self._manual_chain_fault_stop = False
        self.machine_data_queue = machine_data_queue  # 用于 complete_workpiece 模式
        self.strategy_name = validate_strategy_name(strategy_name)
        self._heartbeat = ProcessHeartbeat(heartbeat, heartbeat_interval_s)
        self.ui_status = UiStatusPublisher(None, "plc")
        self.lidar_status_queue: DropOldestQueue | None = None
        self.base_planner = MotionBasePlanning()

        self.config_dir = config_dir or os.path.join(os.getcwd(), "model", "tomls")
        self.plc_config_path = os.path.join(self.config_dir, "PlcConfig.toml")
        self.read_data_config_path = os.path.join(self.config_dir, "ReadDataConfig.toml")
        self.machine_config_path = get_machine_config_path(self.config_dir, self.strategy_name)
        self.spray_config_path = os.path.join(self.config_dir, "SprayConfig.toml")
        self.system_config_path = os.path.join(self.config_dir, "SystemConfig.toml")
        self.mode_config_path = os.path.join(self.config_dir, "ModeConfig.toml")

        self.plc_config = cast(dict[str, Any], {})
        self.plc_manager = cast(PlcManager, None)
        self.read_data_config = cast(dict[str, Any], {})
        self.machine_config = cast(dict[str, Any], {})
        self.runtime_spray_config = cast(dict[str, Any], {})
        self.mode_config = cast(dict[str, Any], {})
        self.frame_by_frame_motion_planner = cast(MotionFrameByFramePlanning, None)
        self.complete_workpiece_planner = cast(MotionCompleteWorkpiecePlanning, None)
        self.frame_queue_manager = cast(FrameQueueManager, None)
        self.gun_distributor = cast(GunDistributor, None)
        # None 是自动规划，空快照仍是预编程，不能因此改走自动分枪。
        self.preprogram_snapshot: ProgramSnapshot | None = None
        self.preprogram_error = ""
        self.preprogram_stop = ""
        self._preprogram_cutoff_ns = 0

        self.max_fifo = 0
        self.max_retries = 3
        self.diff_start_pulse = 7
        self.pulse_to_mm = 1
        self.fifo_unit_mm = 2
        self.workpiece_fifo_step_mm = 5
        self.plc_connected = False
        self.plc_reconnect_pending = False
        self.plc_connection_generation = 0
        self.txt_frame_replay = False
        self.txt_replay_queue_limit = DEFAULT_QUEUE_LIMITS["txt_frames"]
        self.txt_replay_applied_fifo = None
        self.txt_replay_fault = ""
        self.realtime_overflow: Event | None = None
        self.realtime_queue_fault = ""
        self._txt_replay_empty_frames: dict[str, AxisFrameData] = {}
        self.pulse_history = []
        self.chain_motion_status = "stopped"
        self.lidar_status = 0
        self.lidar_occlusion_counts = [0] * LIDAR_LIST_COUNT
        self.lidar_recovered = False
        self.lidar_fault_return_pending = False
        self.lidar_recovery_required = False
        self._lidar_recovery_epoch = 0
        self._lidar_recovery_request = None
        self.last_lidar_status_log_time = 0.0
        self.last_synced_chain_fifo = None
        self.current_cycle_raw_shift_steps = 0
        self.last_raw_frame_time = 0.0
        self.last_raw_frame_fifo = None
        self.raw_data_timeout_active = False
        self.raw_data_timeout_s = 10
        self.total_mm = 0.0
        self.last_workpiece_chain_mm = {}
        self.last_workpiece_chain_mm_residual = {}

        # 运行时设备参数
        self.runtime_machine_config = {}
        self.runtime_param_keys = {
            "tracking", "y_move_min", "y_move_max", "spray_functions",
            "x_pos_speed", "x_recip_speed", "y_pos_speed", "y_recip_speed", "z_zeroing_speed",
            "z_spray_position", "x_status_offset", "front_status_offset", "after_status_offset",
            "outside_total_cycles", "inside_total_cycles",
            "recip_reduce_distance",
            "out_front_x_offset", "out_after_x_offset", "in_front_x_offset", "in_after_x_offset",
            "origin_pos", "out_up_y_offset", "out_down_y_offset",
            "in_up_y_offset", "in_down_y_offset", "out_z_front_offset", "out_z_after_offset",
            "search_front_z_offset", "search_after_z_offset", "in_z_front_offset", "in_z_after_offset", "z_back_speed",
        }

        # 计算设备数量
        self.num_devices = 0

        # 模拟模式相关
        self.simulation_mode = False  # 启用模拟模式
        self.last_simulation_time = 0  # 记录上次模拟处理时间

        # 设备运动状态跟踪
        self.device_origin_complete = {}  # 跟踪每个设备是否全部轴回0
        self.last_operate_state = 0  # 记录上一次的Operate状态，用于检测设备状态变化
        self.device_returning_to_origin = {}  # 跟踪每个设备是否正在回原点
        # 标准输出重定向
        self.stdout = sys.stdout
        self.stderr = sys.stderr

    def _pulse_to_chaincountcm(self, pulse):
        """将 pulse 换算为 chaincountcm。"""
        pulse_to_mm = float(self.pulse_to_mm or 1)
        step_mm = get_frame_fifo_step_mm(self.read_data_config)
        return int(round(float(pulse) / pulse_to_mm / step_mm))

    def _resolve_max_fifo(self):
        """基于 pulse 重置阈值推导 chaincountcm 的最大值。"""
        return max(1, self._pulse_to_chaincountcm(self.max_pulse))

    def _get_fifo_step_delta(self, last_fifo: int, current_fifo: int) -> int:
        """计算 FIFO 的有符号步数，支持 max_fifo -> 0 的正常回绕。"""
        ring_size = self.max_fifo + 1
        last_fifo = int(last_fifo) % ring_size
        current_fifo = int(current_fifo) % ring_size
        forward_gap = (current_fifo - last_fifo) % ring_size

        if forward_gap == 0:
            return 0

        # 例如 max_fifo=3018 时：3018 -> 0 的 forward_gap 为 1，视为正常前进一帧。
        if forward_gap <= ring_size // 2:
            return forward_gap

        return forward_gap - ring_size

    @staticmethod
    def create(strategy_name, raw_data_queue, pulse_queue, control_queue, machine_data_queue=None, heartbeat=None, heartbeat_interval_s: float = 1.0, config_dir=None):
        """
        工厂方法：根据采集策略创建 PlcCommunicationProcess 实例
        Args:
            strategy_name: 采集策略名称 ('continuous_bidirectional', 'frame_by_frame', 'complete_workpiece')
            raw_data_queue: 原始数据队列
            pulse_queue: 脉冲数据队列
            machine_data_queue: 机器数据队列（仅用于 complete_workpiece 模式）
        Returns:
            PlcCommunicationProcess 实例
        """
        validate_strategy_name(strategy_name)
        if strategy_name == "complete_workpiece":
            if machine_data_queue is None:
                raise ValueError("machine_data_queue is required for 'complete_workpiece' strategy")
            return PlcCommunicationProcess(
                raw_data_queue,
                pulse_queue,
                control_queue,
                machine_data_queue=machine_data_queue,
                strategy_name=strategy_name,
                heartbeat=heartbeat,
                heartbeat_interval_s=heartbeat_interval_s,
                config_dir=config_dir,
            )
        else:
            # continuous_bidirectional 和 frame_by_frame 使用 raw_data_queue
            return PlcCommunicationProcess(raw_data_queue, pulse_queue, control_queue, strategy_name=strategy_name, heartbeat=heartbeat,
                                           heartbeat_interval_s=heartbeat_interval_s, config_dir=config_dir)

    def run(self):
        logger.info(f"PlcCommunicationProcess.run() entered, pid={os.getpid()}")
        self._heartbeat.touch(force=True)
        # 重定向输出
        if hasattr(self, "stdout"):
            sys.stdout = self.stdout
        if hasattr(self, "stderr"):
            sys.stderr = self.stderr

        try:
            self._initialize_runtime_state()
            # 如果不是模拟模式，初始化PLC连接
            if not self.simulation_mode:
                if not self._initialize_connection():
                    return  # 连接失败退出进程
            # TCP 连接已发出初始帧，首个正常轮询周期即可读取反馈。
            self._run_main_loop()

        except Exception as e:
            logger.error(f"Critical error in PLC handler: {str(e)}")
            self._heartbeat.sleep(1)
        finally:
            if self.plc_connected:
                self.plc.disconnect(self.connection_type)

    def _initialize_runtime_state(self):
        """在子进程内初始化重对象，避免 spawn 时在父进程构造/序列化大量数据。"""
        logger.info(f"Initialize PLC runtime with strategy_name={self.strategy_name}")
        self.plc_config = TomlLoader.load(self.plc_config_path)
        self.read_data_config = TomlLoader.load(self.read_data_config_path)
        self.plc_manager = PlcManager(self.plc_config_path, self.read_data_config)
        self.pulse_to_mm = float(self.read_data_config["pulse_to_mm"])
        if not math.isfinite(self.pulse_to_mm) or self.pulse_to_mm <= 0:
            raise ValueError(self._text("pulse_to_mm必须为正数", "pulse_to_mm must be a positive finite number."))
        self.machine_config = normalize_machine_config_offsets(TomlLoader.load(self.machine_config_path))
        constrain_spray_strokes(self.machine_config)
        if is_continuous_bidirectional_mode(self.strategy_name):
            self.runtime_spray_config = TomlLoader.load(self.spray_config_path)
            self.continuous_scan = ContinuousLidarScan(self.read_data_config, self.runtime_spray_config)
            self.continuous_bidirectional_planner = MotionContinuousBidirectionalPlanning(spray_cfg=self.runtime_spray_config)
            self.frame_queue_manager = self._create_frame_queue_manager()
            self._initialize_device_runtime_state(return_to_safe=False)
            self.continuous_scan_pending = False
            self.continuous_lidar_ready = False
            self.continuous_reported_error = ""
            logger.info("Continuous bidirectional mode initialized; lidar axes home before scanning when required.")
            return
        self.runtime_spray_config = TomlLoader.load(self.spray_config_path)
        self.mode_config = TomlLoader.load(self.mode_config_path)
        if is_complete_workpiece_mode(self.strategy_name):
            self.complete_workpiece_planner = MotionCompleteWorkpiecePlanning(
                self.config_dir, preprogram_snapshot=self.preprogram_snapshot, machine_config=self.machine_config, read_data_cfg=self.read_data_config,
            )
            if self.preprogram_snapshot is None:
                self.gun_distributor = GunDistributor(machine_cfg=self.machine_config, config_dir=self.config_dir)
        else:
            self.frame_by_frame_motion_planner = MotionFrameByFramePlanning(config_dir=self.config_dir)
        spray_mode = int(self.mode_config.get("spray_mode", 0) or 0)
        mode_text = "手动模式" if spray_mode == 1 else "自动模式"
        logger.info(f"PLC runtime spray mode: {mode_text} (spray_mode={spray_mode})")

        self.max_pulse = self.read_data_config.get("max_pulse", 160000)
        self.max_retries = self.read_data_config.get("plc_send_max_retries", 3)
        self.diff_start_pulse = self.read_data_config.get("diff_start_pulse", 7)
        self.fifo_unit_mm = self.read_data_config.get("fifo_unit_mm", 2)
        self.workpiece_fifo_step_mm = float(self.read_data_config.get("workpiece_fifo_step_mm", 5) or 5)
        self.max_fifo = self._resolve_max_fifo()
        self.raw_data_timeout_s = int(self.read_data_config.get("raw_data_timeout_s", 10) or 10)
        self.total_mm = float(self.max_pulse) / float(self.pulse_to_mm or 1)
        self.last_raw_frame_time = time.time()
        self.last_raw_frame_fifo = None
        self.last_synced_chain_fifo = None
        self.current_cycle_raw_shift_steps = 0
        self.raw_data_timeout_active = False
        self.reconnect_raw_packet_floor_fifo = None
        self.last_workpiece_chain_mm = {}
        self.last_workpiece_chain_mm_residual = {}

        self.frame_queue_manager = self._create_frame_queue_manager()

        self._initialize_device_runtime_state(return_to_safe=False)

    def _initialize_device_runtime_state(self, return_to_safe: bool):
        """Initialize configured spray devices for every motion strategy."""
        self.runtime_machine_config = {}
        for sn_str, cfg in self.machine_config.items():
            sn = int(sn_str)
            self.runtime_machine_config[sn] = self._build_runtime_machine_config(cfg)
            runtime_offsets = {
                key: self.runtime_machine_config[sn][key]
                for key in MACHINE_OFFSET_KEYS
                if key in self.runtime_machine_config[sn]
            }
            logger.info(f"SN[{sn}] runtime offsets initialized: {runtime_offsets}")
        self.num_devices = max(int(k) for k in self.machine_config) + 1 if self.machine_config else 0
        self.device_origin_complete = {sn: not return_to_safe for sn in range(self.num_devices)}
        self.device_returning_to_origin = {sn: return_to_safe for sn in range(self.num_devices)}
        self.last_operate_state = 0

    def _build_runtime_machine_config(self, cfg: dict) -> dict:
        runtime_cfg = {}
        for key in self.runtime_param_keys:
            if key in cfg:
                runtime_cfg[key] = cfg[key]

        flat_cfg = cfg.get("flat")
        if isinstance(flat_cfg, dict):
            runtime_cfg["flat"] = {key: value for key, value in flat_cfg.items() if key in self.runtime_param_keys}
        return runtime_cfg

    def _create_frame_queue_manager(self) -> FrameQueueManager:
        """根据当前喷涂策略创建对应参数的 FrameQueueManager。"""
        stack_size = int(self.read_data_config.get(f"{self.strategy_name}_queue_size", 1500))
        y_min = int(self.read_data_config.get("combined_y_min", 1100))
        y_max = int(self.read_data_config.get("combined_y_max", 3800))
        y_threshold = int(self.read_data_config.get("y_threshold", 10))
        x_min = int(self.read_data_config.get("combined_x_min", 0))
        x_max = int(self.read_data_config.get("combined_x_max", 900))
        x_threshold = int(self.read_data_config.get("x_threshold", 10))

        logger.info(
            "Create FrameQueueManager with strategy=%s, stack_size=%s, y=[%s,%s,%s], x=[%s,%s,%s]",
            self.strategy_name,
            stack_size,
            y_min,
            y_max,
            y_threshold,
            x_min,
            x_max,
            x_threshold,
        )

        return FrameQueueManager(
            system_config_path=self.system_config_path,
            stack_size=stack_size,
            y_min=y_min,
            y_max=y_max,
            y_threshold=y_threshold,
            x_min=x_min,
            x_max=x_max,
            x_threshold=x_threshold,
            strategy_name=self.strategy_name,
            machine_config=self.machine_config,
            read_data_config=self.read_data_config,
        )

    def _initialize_connection(self):
        """初始化PLC连接"""
        try:
            # 获取配置信息
            self.connection_type = self.plc_config["1"]["connection_type"]
            self.plc = self.plc_manager.get_plc("1")

            # 初始连接
            if not self._connect_plc(self.plc):
                # 初始连接失败后尝试重连
                if not self._handle_connection_error(self.plc):
                    logger.error("PLC initial connection failed permanently. Exiting process.")
                    print(self._text("PLC连接失败，请检查连接并重新运行软件", "PLC connection failed. Check the connection and restart the software."))
                    return False
            print(self._text("PLC连接成功.", "PLC connected."))
            self.plc_connected = True

            return True

        except Exception as e:
            logger.error(f"Connection initialization failed: {str(e)}")
            return False

    def _connect_plc(self, plc):
        if not plc.connect(connection_type=self.connection_type):
            return False
        if self.connection_type == "tcp":
            # 首次连接与重连都先发完整帧，PLC 按帧反馈时随后可直接读。
            try:
                plc.send_frame(SendMovingFrameData())
            except OSError as e:
                logger.warning(f"Failed to send PLC initial frame: {e}")
                plc.disconnect(connection_type=self.connection_type)
                return False
        return True

    def _run_main_loop(self):
        """主处理循环，同时处理模拟和实际模式"""
        while True:
            time.sleep(0.05)  # 减少CPU占用
            self._heartbeat.touch()
            if not self._update_plc_data():
                continue
            self._process_lidar_status_update()
            receive_data = not self._handle_realtime_queue_overflow()
            complete_mode = is_complete_workpiece_mode(self.strategy_name)
            if receive_data and not complete_mode:
                self._process_pending_scan_data()
            self._protect_manual_chain()
            self._update_enable_value()
            # 整件模式在分枪、入队时固定参数，需先处理本周期收到的更新。
            if receive_data and complete_mode:
                self._process_pending_scan_data()
            stopping_chain = self.manual_chain_shutdown.is_set()
            if stopping_chain:
                self.manual_chain_control &= ~2
                self.manual_chain_speed = 0
            check_and_rotate_log()
            # 处理数据发送，发送给PLC
            self._handle_realtime_queue_overflow()
            moving_frame = self._axis_to_moving_frame()
            if not self.simulation_mode:
                # logger.info(f"PLC Operate=0b{int(self.plc_data.Operate):016b}")
                logger.debug(f"moving now send moving_frame {moving_frame}")
                try:
                    self.plc.send_frame(moving_frame)
                    self.base_planner.record_sent(moving_frame)
                    self._manual_chain_sent_speed = moving_frame.ChainSpeed
                    if stopping_chain:
                        self.manual_chain_stop_sent.set()
                except OSError:
                    if is_continuous_bidirectional_mode(self.strategy_name):
                        self.pulse_queue.put({"pulse": -999, "fifo": 0, "status": "stopped"})
                    raise
            if is_continuous_bidirectional_mode(self.strategy_name):
                self._publish_continuous_scan_state()

    def _process_lidar_status_update(self):
        status_queue = getattr(self, "lidar_status_queue", None)
        if status_queue is None:
            return
        try:
            packet = status_queue.get_nowait()
        except Empty:
            return
        if packet.get("plc_generation", self.plc_connection_generation) != self.plc_connection_generation:
            return
        if is_continuous_bidirectional_mode(self.strategy_name):
            status = self._lidar_status_from_packet(packet)
            if status is not None:
                self.lidar_status = status
                self.continuous_lidar_ready = True
                if status in (1, 2):
                    self.continuous_scan._fault(f"Lidar acquisition fault: status={status}")
                elif status == 3:
                    self.continuous_scan.request_retry()
                if packet.get("reset_queue"):
                    if self.continuous_scan.stage == "retry_wait":
                        self.continuous_scan.retry_acknowledged = True
                    else:
                        self.continuous_scan.request_retry()
        else:
            self._update_lidar_status_from_packet(packet)
            if packet.get("reset_queue"):
                self._clear_all_frame_queues()

    def _process_pending_scan_data(self) -> None:
        if is_continuous_bidirectional_mode(self.strategy_name):
            self._process_continuous_scan_cycle()
        elif is_complete_workpiece_mode(self.strategy_name):
            self._process_workpiece_data()
            self._sync_complete_workpiece_positions()
        else:
            self.current_cycle_raw_shift_steps = 0
            self._process_frame_data()
            self._sync_frame_queue_with_chain_fifo()

    def _handle_realtime_queue_overflow(self) -> bool:
        overflow = self.realtime_overflow
        if overflow is None or not overflow.is_set():
            return False
        if not self.realtime_queue_fault:
            self.realtime_queue_fault = "实时数据队列已满，已进入故障保护，请排查处理速度后重新启动。"
            logger.error(self.realtime_queue_fault)
            if is_continuous_bidirectional_mode(self.strategy_name):
                self.lidar_status = 2
                self.continuous_scan._fault(self.realtime_queue_fault)
            else:
                self._update_lidar_status(2)
        return True

    def _update_plc_data(self):
        try:
            if is_continuous_bidirectional_mode(self.strategy_name):
                if self.simulation_mode:
                    self.plc_data = ReceiveMovingFrameData()
                else:
                    self.plc_data = self.plc.scan(self.connection_type)
                    self._record_manual_chain_feedback()
                logger.info(f"continuous_bidirectional_mode: Status={self.plc_data.Status}, Operate={self.plc_data.Operate}, "
                            f"HeartBeat={self.plc_data.HeartBeat}, AxisList={self.plc_data.AxisList}")
                self._publish_ui_status(connected=True)
                return True

            # 模拟模式处理逻辑
            if self.simulation_mode:
                current_time = time.time()
                # 每0.04秒处理一次, 对应链速1.5
                if current_time - self.last_simulation_time >= 0.3:
                    if not hasattr(self, "simulated_plc_data"):
                        self.simulated_plc_data = SimulatedPlcData()

                    # 当前 fifo 使用 pulse 换算后的 chaincountcm，需与 pulse 同步回绕
                    pulse_step = max(1, int(round(float(self.fifo_unit_mm) * float(self.pulse_to_mm))))

                    self.simulated_plc_data.ChainPulse = self._advance_simulated_pulse(self.simulated_plc_data.ChainPulse, pulse_step)
                    self.simulated_plc_data.ChainCountCM = self._pulse_to_chaincountcm(self.simulated_plc_data.ChainPulse)

                    self.plc_data = self.simulated_plc_data
                    self.last_simulation_time = current_time
                    self._update_chain_status(self.plc_data.ChainCountCM, self.plc_data.ChainPulse)

            # 实际PLC模式处理逻辑
            else:
                # 接收并处理PLC数据
                self.plc_data = self.plc.scan(self.connection_type)
                self._record_manual_chain_feedback()
                chaincountcm = self._pulse_to_chaincountcm(self.plc_data.ChainPulse)
                setattr(self.plc_data, "ChainCountCM", chaincountcm)
                self._update_chain_status(chaincountcm, self.plc_data.ChainPulse)

                logger.info(f"plc tcp recv data: self.plc_data.AxisList: {self.plc_data.AxisList}")
                # # 处理脉冲和定位数据
                # self.pulse_queue.put({'pulse': self.plc_data.ChainPulse, 'fifo': self.plc_data.ChainCountCM})

            self._publish_ui_status(connected=True)
            return True

        except (ConnectionResetError, BrokenPipeError, OSError) as e:
            if is_continuous_bidirectional_mode(self.strategy_name):
                self.continuous_scan._fault("PLC communication lost; current scan discarded.")
                self.pulse_queue.put({"pulse": -999, "fifo": 0, "status": "stopped"})
            # 处理连接异常
            if not self.simulation_mode:
                logger.error(f"Connection error during operation: {str(e)}")
                self._mark_plc_disconnected()
                # 尝试重连
                if not self._handle_connection_error(self.plc):
                    logger.error("Failed to reconnect after connection loss. Exiting process.")
            return False  # 本轮通信失败，不使用旧PLC数据继续计算或发送

        except Exception as e:
            # 处理其他异常
            logger.error(f"Unexpected error: {str(e)}")
            self._publish_ui_status(connected=False, force=True)
            return False

    def _publish_ui_status(self, connected: bool, force: bool = False):
        if not connected:
            self.base_planner.abort("PLC 通讯中断")
            self.device_enable_mask = 0
            self.pc_auto_mode = False
            self.cleaning_mode = False
            self.cleaning_returning = False
            self._cleaning_interruption = ""
            self._reset_device_motion()
            self.manual_chain_control = 0
            self._manual_chain_direction_bit = 4
            self.manual_chain_speed = 0
            self._manual_chain_sent_speed = None
            self._manual_chain_stop_samples = 0
            self._manual_chain_pulses = []
            self._manual_chain_fault_stop = False
        publisher = getattr(self, "ui_status", None)
        if publisher is None or not publisher.is_due(force):
            return
        data = getattr(self, "plc_data", None)
        try:
            task = build_task_summary(self) if connected else TaskState(stage="等待 PLC 通讯恢复")
        except Exception:
            # Optional display feedback must not interrupt the control cycle.
            task = TaskState(stage="分枪计划暂不可用")
        base = getattr(self, "base_planner", None)
        base_fields = {}
        if base is not None:
            base_fields["base"] = base.snapshot(self) if connected and hasattr(data, "AxisList") else base.state
        unsafe_device_axes = PlcCommunicationProcess._unsafe_device_axes(self) if connected else None
        publisher.publish(
            **base_fields,
            force=force, connected=connected and not self.simulation_mode,
            simulated=self.simulation_mode,
            task=task,
            pulse=int(getattr(data, "ChainPulse", 0) or 0),
            chain_speed_mm_s=float(getattr(data, "ChainSpeed", 0) or 0),
            manual_chain_control=PlcCommunicationProcess._chain_command(self)[0] if connected else 0,
            manual_chain_set_speed=getattr(self, "manual_chain_set_speed", 25),
            manual_chain_sent_speed=getattr(self, "_manual_chain_sent_speed", None),
            chain_stopped=PlcCommunicationProcess._manual_chain_is_stopped(self) if connected else None,
            plc_generation=getattr(self, "plc_connection_generation", None),
            plc_status=int(data.Status) if data is not None and hasattr(data, "Status") else None,
            pc_auto_mode=getattr(self, "pc_auto_mode", False),
            cleaning_mode=getattr(self, "cleaning_mode", False),
            cleaning_returning=getattr(self, "cleaning_returning", False),
            cleaning_return_complete=getattr(self, "cleaning_return_complete", False),
            mode_request_id=getattr(self, "mode_request_id", 0),
            cleaning_error=self._cleaning_error() if connected and getattr(self, "pc_auto_mode", False) else "",
            all_devices_safe=unsafe_device_axes == (),
            unsafe_device_axes=unsafe_device_axes or (),
            lidar_status=getattr(self, "lidar_status", 0),
            lidar_fault_return_pending=getattr(self, "lidar_fault_return_pending", False),
            lidar_recovered=getattr(self, "lidar_recovered", False),
            lidar_recovery_required=getattr(self, "lidar_recovery_required", False),
            device_enable_mask=int(getattr(self, "device_enable_mask", 0)),
            device_enable_request_id=getattr(self, "_enable_request_id", None),
            device_enable_error=getattr(self, "_enable_error", ""),
            txt_replay_fault=getattr(self, "txt_replay_fault", ""),
            realtime_queue_fault=getattr(self, "realtime_queue_fault", ""),
            preprogram_error=getattr(self, "preprogram_stop", "") or getattr(self, "preprogram_error", ""),
            motion=(getattr(self.continuous_scan, "motion_status", "stopped")
                    if is_continuous_bidirectional_mode(self.strategy_name) and hasattr(self, "continuous_scan")
                    else self.chain_motion_status),
        )

    def _advance_simulated_pulse(self, current_pulse, pulse_step):
        """仿真脉冲：递增到 max_pulse 时重置为 0。"""
        next_pulse = int(current_pulse) + int(pulse_step)
        reset_threshold = int(self.max_pulse)
        return 0 if next_pulse >= reset_threshold else next_pulse

    def _reset_raw_data_timeout_timer(self, fifo=None):
        """重置激光数据超时计时，供链条重新启动或收到新帧时调用。"""
        self.last_raw_frame_time = time.time()
        if fifo is not None:
            self.last_raw_frame_fifo = fifo
        self.raw_data_timeout_active = False

    def _update_chain_status(self, fifo, pulse):
        self.pulse_history.append(pulse)
        if len(self.pulse_history) > 5:
            self.pulse_history.pop(0)

        status = "stopped"
        if len(self.pulse_history) == 5:
            pulse_delta = float(self.pulse_history[-1]) - float(self.pulse_history[0])
            half_pulse_range = float(self.max_pulse) / 2.0
            # 脉冲计数由最大值回到0时仍是正向运动，例如159997 -> 4的实际增量为7。
            if pulse_delta < -half_pulse_range:
                pulse_delta += float(self.max_pulse)
            elif pulse_delta > half_pulse_range:
                pulse_delta -= float(self.max_pulse)
            # logger.info(f"pulse_history: {self.pulse_history}")
            # 停止
            if len(set(self.pulse_history)) == 1:
                status = "stopped"
            elif pulse_delta > self.diff_start_pulse:
                status = "moving_forward"
            elif pulse_delta < -self.diff_start_pulse:
                status = "moving_reverse"
        motion_status = status
        if self.preprogram_snapshot is not None and len(self.pulse_history) >= 2:
            # 五帧平均方向可能掩盖刚发生的停链或反转，开枪还需最近一次实际位移为正。
            step = self._calc_delta_mm_with_wrap(pulse / self.pulse_to_mm, self.pulse_history[-2] / self.pulse_to_mm)
            if step <= 0:
                motion_status = "moving_reverse" if step < 0 else "stopped"

        last_status = getattr(self, "chain_motion_status", None)
        self.chain_motion_status = status
        if hasattr(self, "plc_data") and self.plc_data is not None:
            setattr(self.plc_data, "ChainStatus", motion_status)

        if last_status != status:
            if status in ("moving_forward", "moving_reverse") and last_status == "stopped":
                self._reset_raw_data_timeout_timer(fifo=fifo)
        logger.info(f"PLC chain status changed: pulse={pulse}, fifo={fifo}, status={status}")
        if self.txt_frame_replay:
            self._sync_txt_replay_position(fifo)
        self._publish_chain_state(fifo, pulse, status)

    def _publish_chain_state(self, fifo, pulse, status):
        self.pulse_queue.put({
            "pulse": pulse,
            "fifo": fifo,
            "status": status,
            "plc_generation": self.plc_connection_generation,
            "lidar_recovery": self._lidar_recovery_request,
            "lidar_occluded": self.lidar_status == 1,
        })

    def _lidar_status_from_packet(self, packet: dict) -> int | None:
        counts = packet.get("lidar_occlusion_counts")
        if counts is None and "lidar_status" not in packet:
            return None

        status = int(packet.get("lidar_status", 0) or 0)
        if counts is not None:
            self.lidar_occlusion_counts = counts
            if status == 0 and max(counts) > self.read_data_config["radius_num"]:
                status = 1
        return status

    def _update_lidar_status_from_packet(self, fifo_data: dict):
        status = self._lidar_status_from_packet(fifo_data)
        if status is not None:
            self._update_lidar_status(status)

    def _should_skip_raw_packet(self) -> bool:
        return self.lidar_status in (1, 2, 3) or self.lidar_fault_return_pending

    def _process_frame_data(self):
        """逐帧处理激光采集队列。"""
        if self.txt_frame_replay:
            self._process_txt_replay_frames()
            return
        if self.lidar_recovery_required and not self._should_skip_raw_packet():
            self._start_lidar_recovery_if_needed()
        try:
            while True:
                try:
                    fifo_data = self.raw_data_queue.get_nowait()
                except Empty:
                    break
                if not isinstance(fifo_data, dict):
                    continue
                if self.realtime_overflow is not None and fifo_data.get("plc_generation", self.plc_connection_generation) != self.plc_connection_generation:
                    continue
                self._update_lidar_status_from_packet(fifo_data)
                if self._should_skip_raw_packet():
                    continue
                if self.lidar_recovery_required:
                    self._start_lidar_recovery_if_needed()
                    if fifo_data.get("lidar_recovery_epoch") != self._lidar_recovery_epoch or "fifo" not in fifo_data:
                        continue
                if self._should_drop_reconnect_raw_packet(fifo_data):
                    continue
                if bool(fifo_data.get("reset_queue", False)):
                    self._clear_all_frame_queues()

                repeat_count = int(fifo_data.get("repeat_count", 1) or 1)
                frame_packet_received = False
                for direction in self.frame_queue_manager.active_directions:
                    frame = fifo_data.get(direction)
                    if not isinstance(frame, AxisFrameData):
                        continue
                    self.frame_queue_manager.push_frame(direction, frame, repeat_count=repeat_count)
                    frame_packet_received = True
                    if direction == "left":
                        logger.debug(f"get raw_data_queue fifo is {fifo_data.get('fifo', 1)}")
                if frame_packet_received:
                    if self.lidar_recovery_required:
                        self.lidar_recovery_required = False
                        self.last_synced_chain_fifo = int(fifo_data["fifo"])
                        logger.info("采集端已完成工件确认，恢复逐帧入队")
                    self._handle_frame_packet_received(fifo_data, repeat_count)
        except Exception as e:
            logger.error(f"Error processing raw data from queue: {e}")

    def _process_txt_replay_frames(self) -> None:
        if self._should_skip_raw_packet():
            return
        manager = self.frame_queue_manager
        replace_frame_range = getattr(type(manager), "replace_frame_range", None)
        for _ in range(self.txt_replay_queue_limit):
            try:
                packet = self.raw_data_queue.get_nowait()
            except Empty:
                return
            repeat_count = int(packet["repeat_count"])
            placement = self._align_txt_replay_packet(packet, repeat_count, self.plc_data.ChainCountCM)
            if placement is None:
                continue
            offset, repeat_count = placement
            if packet.get("empty_frames"):
                self._handle_frame_packet_received(packet, repeat_count)
                continue
            written = False
            for direction in manager.active_directions:
                frame = packet.get(direction)
                if not isinstance(frame, AxisFrameData):
                    continue
                if replace_frame_range is not None:
                    written = replace_frame_range(manager, direction, offset, frame, repeat_count) or written
                    continue
                stack = manager.frame_stack[direction]
                end = min(offset + repeat_count, len(stack))
                if offset < end:
                    stack[offset:end] = [frame] * (end - offset)
                    written = True
            if written:
                self._handle_frame_packet_received(packet, repeat_count)

    def _sync_txt_replay_position(self, fifo: int) -> None:
        """让帧栈跟随实际 PLC 位置，预留在途帧与缺失帧的位置。"""
        previous = self.last_synced_chain_fifo
        advance = 0 if previous is None else self._get_fifo_step_delta(previous, fifo)
        if advance > 0:
            self._push_empty_frames(advance)
        elif advance < 0:
            self._clear_all_frame_queues()
            self.txt_replay_applied_fifo = fifo
        self.last_synced_chain_fifo = fifo
        if self.plc_reconnect_pending:
            self.txt_replay_applied_fifo = fifo
            self.plc_reconnect_pending = False
        elif self.txt_replay_applied_fifo is None:
            self.txt_replay_applied_fifo = fifo

    def _align_txt_replay_packet(self, packet: dict, repeat_count: int, current_fifo: int) -> tuple[int, int] | None:
        """返回包在已同步帧栈中的偏移和有效步数。"""
        end_fifo = packet.get("fifo")
        if end_fifo is None or packet.get("plc_generation") != self.plc_connection_generation or self.txt_replay_applied_fifo is None:
            return None
        lag = self._get_fifo_step_delta(end_fifo, current_fifo)
        if lag < 0:
            return None
        if lag > self.txt_replay_queue_limit:
            self._report_txt_replay_fault(f"TXT 联调帧落后超过 {self.txt_replay_queue_limit} 格，已跳过过期包并等待同步。")
            return None
        advance = self._get_fifo_step_delta(self.txt_replay_applied_fifo, end_fifo)
        if advance <= 0:
            return None
        gap = advance - repeat_count
        if gap > 0:
            self._report_txt_replay_fault(f"TXT 联调缺少 {gap} 格，已补空并按 PLC FIFO 重新对齐。")
        self.txt_replay_applied_fifo = end_fifo
        return lag, min(advance, repeat_count)

    def _report_txt_replay_fault(self, detail: str) -> None:
        if detail != self.txt_replay_fault:
            logger.error(detail)
        self.txt_replay_fault = detail

    def _start_lidar_recovery_if_needed(self):
        if self._lidar_recovery_request is not None:
            return
        pulse = self.plc_data.ChainPulse
        self._clear_all_frame_queues()
        self.last_synced_chain_fifo = self._pulse_to_chaincountcm(pulse)
        self.reconnect_raw_packet_floor_fifo = None
        self.current_cycle_raw_shift_steps = 0
        self.last_raw_frame_fifo = None
        self.last_operate_state = 0
        self._reset_raw_data_timeout_timer()
        self._lidar_recovery_request = (self._lidar_recovery_epoch, pulse)
        self._publish_chain_state(self.last_synced_chain_fifo, pulse, self.chain_motion_status)
        logger.info("激光和设备已就绪，请求采集端重置并确认工件")

    def _should_drop_reconnect_raw_packet(self, fifo_data: dict) -> bool:
        """重连补空后丢弃不晚于同步基准的旧包，避免队列被再次推进。"""
        floor_fifo = getattr(self, "reconnect_raw_packet_floor_fifo", None)
        if floor_fifo is None or "fifo" not in fifo_data:
            return False

        packet_fifo = int(fifo_data.get("fifo", 0) or 0)
        if self._get_fifo_step_delta(floor_fifo, packet_fifo) <= 0:
            logger.warning(
                f"Ignore stale lidar frame after PLC reconnect: floor={floor_fifo}, packet={packet_fifo}"
            )
            return True

        self.reconnect_raw_packet_floor_fifo = None
        return False

    def _process_continuous_scan_cycle(self):
        """处理第三种模式的采数状态和整趟点云；运动帧由统一规划入口生成。"""
        while True:
            try:
                packet = self.raw_data_queue.get_nowait()
            except queue.Empty:
                break
            if not isinstance(packet, dict):
                continue
            status = self._lidar_status_from_packet(packet)
            if status is not None:
                self.lidar_status = status
                self.continuous_lidar_ready = True
                # 遮挡和设备严重异常锁存；断线允许恢复后反向重采。
                if self.lidar_status in (1, 2):
                    self.continuous_scan._fault(f"Lidar acquisition fault: status={self.lidar_status}")
                elif self.lidar_status == 3:
                    self.continuous_scan.request_retry()
                if packet.get("reset_queue"):
                    if self.continuous_scan.stage == "retry_wait":
                        self.continuous_scan.retry_acknowledged = True
                    else:
                        self.continuous_scan.request_retry()
            if "all_data" in packet or any(key.endswith("_data") for key in packet):
                if self.continuous_scan.stage == "fault":
                    continue
                if not self.continuous_scan_pending or self.continuous_scan.stage != "complete":
                    self.continuous_scan._fault("Received complete point cloud in an unexpected scan stage.")
                    continue
                try:
                    stored = self.frame_queue_manager.put_continuous_workpiece(packet, int(self.plc_data.Status))
                except ValueError as exc:
                    self.continuous_scan._fault(str(exc))
                    continue
                if not stored:
                    self.continuous_scan._fault("Laser station is occupied; refusing to overwrite point cloud.")
                    continue
                self.continuous_scan_pending = False
        if self.lidar_status in (1, 2):
            self.continuous_scan._fault(f"Lidar acquisition fault: status={self.lidar_status}")

    def _publish_continuous_scan_state(self):
        """运动帧发送后向采数进程发布合成脉冲、FIFO和扫描状态。"""
        error = self.continuous_scan.error
        if error and error != self.continuous_reported_error:
            self.continuous_reported_error = error
            logger.error(error)
            print(f"Lidar scan fault: {error}; resolve the fault and restart the software.")
        pulse = self.continuous_scan.pulse
        self.pulse_queue.put({
            "pulse": pulse, "fifo": self._pulse_to_chaincountcm(pulse), "status": self.continuous_scan.motion_status,
            "plc_generation": self.plc_connection_generation,
        })

    def _process_workpiece_data(self):
        """complete_workpiece 模式处理整件数据队列。"""
        source_queue = self.machine_data_queue or self.raw_data_queue
        if self.preprogram_snapshot is not None and self.plc_reconnect_pending:
            self._clear_all_frame_queues()
            self.plc_reconnect_pending = False
        try:
            while True:
                machine_data = source_queue.get_nowait()
                if not isinstance(machine_data, dict):
                    continue
                if self.preprogram_snapshot is not None and not self._accept_preprogram_packet(machine_data):
                    continue
                self._update_lidar_status_from_packet(machine_data)
                if self._should_skip_raw_packet():
                    continue
                self._enqueue_workpiece(machine_data)
        except Empty:
            return
        except Exception as e:
            logger.exception("Error processing machine queue")
            if self.preprogram_snapshot is not None:
                self.preprogram_error = f"预编程工件入队失败，{e}"
                self._clear_all_frame_queues()

    def _accept_preprogram_packet(self, packet: dict) -> bool:
        if packet.get("plc_generation", self.plc_connection_generation) != self.plc_connection_generation:
            return False
        if self._preprogram_cutoff_ns and packet.get("preprogram_epoch", 0) <= self._preprogram_cutoff_ns:
            return False
        if packet.get("preprogram_error"):
            self.preprogram_error = str(packet["preprogram_error"])
            self._update_lidar_status_from_packet(packet)
            return False
        if "left" not in packet and "right" not in packet:
            return True
        left, right = packet.get("left"), packet.get("right")
        if isinstance(left, dict) and isinstance(right, dict):
            number, status = left.get("program_number"), left.get("match_status")
            valid = type(number) is int and ((number > 0 and status == "matched") or (number == 0 and status == "unmatched"))
            if valid and (number, status) == (right.get("program_number"), right.get("match_status")):
                self.preprogram_error = ""
                return True
        self.preprogram_error = "预编程工件缺少左右设备数据或工件匹配序号不一致"
        logger.error(self.preprogram_error)
        return False

    def _enqueue_workpiece(self, machine_data: dict) -> None:
        for direction, queues in self.frame_queue_manager.queues.items():
            payload = machine_data.get(direction)
            if not isinstance(payload, dict):
                continue
            for sn in queues:
                # push_workpiece 为每台设备深拷贝工件，输送位置和参数互不影响。
                item = {"stop_pulse": payload.get("stop_pulse"), "machine_cfg": self.machine_config[str(sn)], "runtime_cfg": self.runtime_machine_config[sn]}
                if self.preprogram_snapshot is not None:
                    item.update(data=payload["data"], program_number=payload["program_number"], match_status=payload["match_status"])
                else:
                    item["data"] = self._build_machine_workpiece(payload.get("data"), sn)
                    logger.info("Push complete workpiece data to queue: direction=%s, sn=%s, stop_pulse=%s, block_data=%s", direction, sn, item["stop_pulse"], item["data"])
                success, index, shifted = self.frame_queue_manager.push_workpiece(direction=direction, sn=sn, data=item)
                if not success or index is None:
                    raise ValueError(f"SN {sn} 的完整工件队列不可用")
                self._update_workpiece_tracking_after_push(direction, sn, index, shifted)
                if shifted and self.preprogram_snapshot is not None:
                    self.complete_workpiece_planner._reset_device_motion_state(item["machine_cfg"]["type"], sn)
                    logger.warning("SN %s 工件队列已满，清除被移出工件的轨迹状态", sn)

    def _update_workpiece_tracking_after_push(self, direction: str, sn: int, insert_index: int, shifted: bool):
        """工件队列入队后同步位置跟踪索引，并让新工件首次从自身stop_pulse开始累计。"""
        direction_mm_map = self.last_workpiece_chain_mm.setdefault(direction, {})
        sn_mm_map = direction_mm_map.get(sn, {})
        if shifted:
            sn_mm_map = {int(old_idx) - 1: value for old_idx, value in sn_mm_map.items() if int(old_idx) > 0}
        sn_mm_map.pop(int(insert_index), None)
        direction_mm_map[sn] = sn_mm_map

        direction_residual_map = self.last_workpiece_chain_mm_residual.setdefault(direction, {})
        sn_residual_map = direction_residual_map.get(sn, {})
        if shifted:
            sn_residual_map = {int(old_idx) - 1: value for old_idx, value in sn_residual_map.items() if int(old_idx) > 0}
        sn_residual_map.pop(int(insert_index), None)
        direction_residual_map[sn] = sn_residual_map

    def _build_machine_workpiece(self, block_data, sn: int):
        if not isinstance(block_data, BlockData):
            return block_data

        machine_cfg = self.machine_config.get(str(sn))
        if not machine_cfg or self.gun_distributor is None:
            return copy.deepcopy(block_data)

        machine_block = copy.deepcopy(block_data)
        return self.gun_distributor.distribute_for_machine(blockdata=machine_block, machine_cfg=machine_cfg, machine_id=int(sn))

    def _handle_frame_packet_received(self, fifo_data: dict, repeat_count: int):
        self.current_cycle_raw_shift_steps += repeat_count
        was_timeout_active = self.raw_data_timeout_active
        self._reset_raw_data_timeout_timer(fifo=fifo_data.get("fifo", None))
        if was_timeout_active:
            msg = f"激光采样数据已恢复，最新FIFO={self.last_raw_frame_fifo}，超时阈值={self.raw_data_timeout_s}s"
            print(msg)
            logger.info(msg)
            self.raw_data_timeout_active = False

    def _push_empty_frames(self, repeat_count: int):
        """链条在走但没有新激光帧时，补空帧推动队列前进，避免旧数据停在原位。"""
        if is_complete_workpiece_mode(self.strategy_name):
            return

        if repeat_count <= 0:
            return

        for direction in tuple(self.frame_queue_manager.frame_stack.keys()):
            if self.txt_frame_replay:
                if direction not in self._txt_replay_empty_frames:
                    self._txt_replay_empty_frames[direction] = self.frame_queue_manager.create_empty_frame_for_direction(direction)
                empty_frame = self._txt_replay_empty_frames[direction]
            else:
                empty_frame = self.frame_queue_manager.create_empty_frame_for_direction(direction)
            self.frame_queue_manager.push_frame(direction, empty_frame, repeat_count=repeat_count)

    def _sync_frame_queue_with_chain_fifo(self):
        """以 PLC 当前 FIFO 为准同步 frame_by_frame 帧队列。"""

        if not hasattr(self, "plc_data") or self.plc_data is None:
            return

        current_fifo = int(getattr(self.plc_data, "ChainCountCM", 0) or 0)
        if self.txt_frame_replay:
            was_timeout_active = self.raw_data_timeout_active
            self._update_raw_data_watchdog()
            if self.raw_data_timeout_active and not was_timeout_active:
                self.txt_replay_applied_fifo = current_fifo
            return
        if self._should_skip_raw_packet() or self.lidar_recovery_required:
            self.last_synced_chain_fifo = current_fifo
            self.current_cycle_raw_shift_steps = 0
            return
        if self.last_synced_chain_fifo is None:
            self.last_synced_chain_fifo = current_fifo
            return

        fifo_delta = self._get_fifo_step_delta(self.last_synced_chain_fifo, current_fifo)
        if fifo_delta < 0:
            logger.warning(f"PLC fifo reversed unexpectedly: last_synced={self.last_synced_chain_fifo}, cur={current_fifo}, reset sync base")
            self.last_synced_chain_fifo = current_fifo
            self.current_cycle_raw_shift_steps = 0
            return

        if fifo_delta > 0:
            missing_shift = max(0, fifo_delta - self.current_cycle_raw_shift_steps)
            if missing_shift > 0:
                elapsed = time.time() - self.last_raw_frame_time
                if elapsed >= self.raw_data_timeout_s:
                    self._push_empty_frames(missing_shift)
                    logger.warning(
                        f"Chain fifo advanced without enough lidar frames: last_synced={self.last_synced_chain_fifo}, "
                        f"cur={current_fifo}, fifo_delta={fifo_delta}, raw_shift={self.current_cycle_raw_shift_steps}, "
                        f"inject_empty_shift={missing_shift}, elapsed={elapsed:.3f}s"
                    )
            self.last_synced_chain_fifo = current_fifo

        self.current_cycle_raw_shift_steps = 0
        self._update_raw_data_watchdog()

    def _resync_frame_queue_after_plc_reconnect(self):
        """PLC 重连后按实际 FIFO 缺口补空帧，保留断线前已有帧的位置关系。"""
        if not getattr(self, "plc_reconnect_pending", False):
            return

        current_fifo = int(getattr(self.plc_data, "ChainCountCM", 0) or 0)
        previous_fifo = self.last_synced_chain_fifo
        gap = 0 if previous_fifo is None else self._get_fifo_step_delta(previous_fifo, current_fifo)
        if gap > 0 and not self._should_skip_raw_packet() and not self.lidar_recovery_required:
            self._push_empty_frames(gap)
            logger.warning(
                f"PLC reconnect fifo gap filled with empty frames: last_synced={previous_fifo}, "
                f"cur={current_fifo}, gap={gap}"
            )
        elif gap < 0:
            logger.warning(
                f"PLC reconnect fifo moved backward unexpectedly: last_synced={previous_fifo}, "
                f"cur={current_fifo}, reset sync base"
            )

        self.last_synced_chain_fifo = current_fifo
        self.reconnect_raw_packet_floor_fifo = current_fifo
        self.current_cycle_raw_shift_steps = 0
        self.plc_reconnect_pending = False

    def _sync_complete_workpiece_positions(self):
        """完整工件模式下，按链条当前位置持续更新队列内工件的 `fifo_frame_pos`。"""
        if not hasattr(self, "plc_data") or self.plc_data is None:
            return

        current_pulse = float(getattr(self.plc_data, "ChainPulse", 0) or 0)
        current_mm = current_pulse / float(self.pulse_to_mm or 1)
        step_mm = float(self.workpiece_fifo_step_mm or 5)
        if step_mm <= 0:
            step_mm = 5.0

        for direction, sn_queues in self.frame_queue_manager.queues.items():
            direction_mm_map = self.last_workpiece_chain_mm.setdefault(direction, {})
            direction_residual_map = self.last_workpiece_chain_mm_residual.setdefault(direction, {})
            for sn, queue_data in sn_queues.items():
                prev_mm_map = direction_mm_map.get(sn, {})
                prev_residual_map = direction_residual_map.get(sn, {})
                new_mm_map = {}
                new_residual_map = {}

                for frame_idx, frame_item in enumerate(queue_data):
                    if not isinstance(frame_item, dict):
                        continue

                    block_data = frame_item.get("data")
                    stop_pulse = float(frame_item.get("stop_pulse", 0) or 0)
                    if block_data is None or not isinstance(block_data, BlockData):
                        continue

                    prev_mm = prev_mm_map.get(frame_idx)
                    if prev_mm is None:
                        stop_mm = stop_pulse / float(self.pulse_to_mm or 1)
                        delta_mm = self._calc_delta_mm_with_wrap(current_mm, stop_mm)
                    else:
                        delta_mm = self._calc_delta_mm_with_wrap(current_mm, prev_mm)

                    residual_mm = float(prev_residual_map.get(frame_idx, 0.0) or 0.0)
                    accumulated_mm = residual_mm + float(delta_mm)
                    step_count = int(math.floor(abs(accumulated_mm) / step_mm))
                    applied_mm = 0
                    if step_count > 0:
                        applied_mm = int(math.copysign(step_count * step_mm, accumulated_mm))

                    block_data.fifo_frame_pos = int((block_data.fifo_frame_pos or 0) + applied_mm)
                    new_mm_map[frame_idx] = current_mm
                    new_residual_map[frame_idx] = accumulated_mm - applied_mm

                direction_mm_map[sn] = new_mm_map
                direction_residual_map[sn] = new_residual_map

    def _calc_delta_mm_with_wrap(self, current_mm: float, prev_mm: float) -> float:
        delta = float(current_mm) - float(prev_mm)
        if delta < -(self.total_mm / 2):
            delta += self.total_mm
        elif delta > (self.total_mm / 2):
            delta -= self.total_mm
        return delta

    def _update_raw_data_watchdog(self):
        """frame_by_frame 模式下，长时间没有收到激光帧时触发停链保护。"""

        chain_running = getattr(self, "chain_motion_status", "stopped") == "moving_forward"
        if not chain_running:
            if self.raw_data_timeout_active:
                msg = "链条已停止，清除激光采样超时保护状态"
                print(msg)
                logger.info(msg)
            self.raw_data_timeout_active = False
            return

        elapsed = time.time() - self.last_raw_frame_time
        if elapsed <= self.raw_data_timeout_s:
            return

        if not self.raw_data_timeout_active:
            self.raw_data_timeout_active = True
            self._clear_all_frame_queues()
            msg = f"链条运行中已有 {elapsed:.3f}s 未收到新的激光帧，已清空帧队列并请求停链保护，最后一次FIFO={self.last_raw_frame_fifo}"
            print(msg)
            logger.error(msg)

    def _update_lidar_status(self, new_status: int):
        """更新激光状态，并按要求输出节流日志。"""
        if is_complete_workpiece_mode(self.strategy_name):
            self._update_workpiece_lidar_status(new_status)
            return
        new_status = int(new_status or 0)
        old_status = int(getattr(self, "lidar_status", 0) or 0)
        self.lidar_status = new_status

        if new_status in (1, 2, 3):
            self.lidar_recovered = False
            if old_status not in (1, 2, 3):
                self._clear_all_frame_queues()
                self.lidar_fault_return_pending = True
                self.lidar_recovery_required = True
                self._lidar_recovery_epoch += 1
                self._lidar_recovery_request = None
                self.current_cycle_raw_shift_steps = 0
                self.last_raw_frame_fifo = None
            now = time.time()
            if new_status != old_status:
                self.last_lidar_status_log_time = 0.0
            if now - self.last_lidar_status_log_time >= 10:
                if new_status == 1:
                    msg = "激光有遮挡，已清空数据队列并请求所有设备回安全位"
                elif new_status == 2:
                    msg = "激光异常，已清空数据队列并请求所有设备回安全位"
                else:
                    msg = "激光断连，已清空数据队列并请求所有设备回安全位"
                print(msg)
                logger.warning(msg)
                self.last_lidar_status_log_time = now
        elif new_status == 0 and old_status in (1, 2, 3):
            self.lidar_recovered = True
            msg = "激光状态恢复正常，等待设备回位及工件确认"
            print(msg)
            logger.info(msg)
            self.last_lidar_status_log_time = 0.0

    def _update_workpiece_lidar_status(self, new_status: int):
        """更新激光状态，并按要求输出节流日志。"""
        new_status = int(new_status or 0)
        old_status = int(getattr(self, "lidar_status", 0) or 0)
        self.lidar_status = new_status

        if new_status in (1, 2, 3):
            if old_status not in (1, 2, 3):
                self._clear_all_frame_queues()
                cleared_count = self._clear_pending_raw_data_queue()
                logger.warning(f"Lidar abnormal, cleared frame queues and dropped {cleared_count} pending raw packets")
            now = time.time()
            if new_status != old_status:
                self.last_lidar_status_log_time = 0.0
            if now - self.last_lidar_status_log_time >= 10:
                if new_status == 1:
                    msg = "激光有遮挡，已清空数据队列并禁止设备运动"
                elif new_status == 2:
                    msg = "激光异常，已清空数据队列并禁止设备运动"
                else:
                    msg = "激光断连，已清空数据队列并禁止设备运动"
                print(msg)
                logger.warning(msg)
                self.last_lidar_status_log_time = now
        elif old_status in (1, 2, 3):
            msg = "激光正常了，设备恢复正常运动"
            print(msg)
            logger.info(msg)
            self.last_lidar_status_log_time = 0.0

    def _clear_all_frame_queues(self):
        if getattr(self, "preprogram_snapshot", None) is not None:
            self._preprogram_cutoff_ns = time.perf_counter_ns()
            for cfg in self.machine_config.values():
                self.complete_workpiece_planner._reset_device_motion_state(cfg["type"], cfg["sn"])
        for direction in self.frame_queue_manager.active_directions:
            self.frame_queue_manager.clear(direction)
        self.last_workpiece_chain_mm = {}
        self.last_workpiece_chain_mm_residual = {}

    def _clear_pending_raw_data_queue(self):
        cleared_count = 0
        try:
            while True:
                self.raw_data_queue.get_nowait()
                cleared_count += 1
        except Exception:
            pass
        return cleared_count

    def _record_manual_chain_feedback(self) -> None:
        if self._manual_chain_stop_samples:
            self._manual_chain_stop_samples -= 1
        self._manual_chain_pulses.append(self.plc_data.ChainPulse)
        if len(self._manual_chain_pulses) > 5:
            self._manual_chain_pulses.pop(0)

    def _manual_chain_is_stopped(self) -> bool:
        history = getattr(self, "_manual_chain_pulses", ())
        return (not getattr(self, "_manual_chain_stop_samples", 0) and len(history) == 5 and len(set(history)) == 1
                and getattr(getattr(self, "plc_data", None), "ChainSpeed", None) == 0)

    def chain_stop_confirmed(self) -> bool:
        return not self.manual_chain_control & 2 and self._manual_chain_is_stopped()

    def _stop_manual_chain(self) -> None:
        if self.manual_chain_control & 2:
            self.manual_chain_control &= ~2
            self._manual_chain_stop_samples = 5

    def _protect_manual_chain(self) -> None:
        if self.manual_chain_control & 1 and not self.plc_data.Status & 1:
            self._manual_chain_fault_stop = True
        if self._manual_chain_fault_stop:
            self._stop_manual_chain()
            self.manual_chain_speed = 0
            if self._manual_chain_is_stopped():
                self.manual_chain_control = 0
                self._manual_chain_fault_stop = False

    def _chain_command(self) -> tuple[int, int]:
        """清理和底座调整临时接管链条，保留原手动控制权、方向和设定速度供退出后使用。"""
        control = getattr(self, "manual_chain_control", 0)
        base = getattr(self, "base_planner", None)
        if getattr(self, "preprogram_stop", "") or getattr(self, "cleaning_mode", False) or (base and base.state.exclusive):
            direction = control & 4 if control & 1 else self._manual_chain_direction_bit
            return 1 | direction, 0
        return control, getattr(self, "manual_chain_speed", 0)

    def _apply_manual_chain_command(self, command: dict) -> None:
        if self.simulation_mode or command.get("plc_generation") != self.plc_connection_generation:
            return
        action = command["manual_chain_action"]
        moving = bool(self.manual_chain_control & 2)
        if action != "stop" and (self.cleaning_mode or self.base_planner.state.exclusive or self.preprogram_stop):
            return
        if action not in ("stop", "close") and (self._manual_chain_fault_stop or not self.plc_data.Status & 1):
            return
        if action == "open" and not self.manual_chain_control & 1:
            self.manual_chain_control = 1 | self._manual_chain_direction_bit
            self.manual_chain_speed = self.manual_chain_set_speed
        elif action == "stop" and moving:
            self._stop_manual_chain()
        elif action == "close" and not moving and self._manual_chain_is_stopped():
            self.manual_chain_control = 0
            self.manual_chain_speed = 0
        elif action == "set_speed" and self.manual_chain_control & 1:
            speed = command.get("manual_chain_speed")
            if type(speed) is int and 8 <= speed <= 100:  # 0.5 至 6 m/min 换算为整数 mm/s。
                self.manual_chain_set_speed = speed
                self.manual_chain_speed = speed
        elif self.manual_chain_control & 1 and not moving:
            if action in ("select_forward", "select_reverse"):
                self._manual_chain_direction_bit = 4 if action == "select_forward" else 0
                self.manual_chain_control = 1 | self._manual_chain_direction_bit
            elif action in ("forward", "reverse") and self._manual_chain_is_stopped():
                self.cleaning_return_complete = False
                self._manual_chain_direction_bit = 4 if action == "forward" else 0
                self.manual_chain_control = 3 | self._manual_chain_direction_bit

    def _cleaning_error(self, occupied: bool | None = None) -> str:
        if self._cleaning_interruption:
            return self._cleaning_interruption
        if not self.plc_connected or self.simulation_mode or self.manual_chain_shutdown.is_set():
            return "请启动软件并连接 PLC"
        if self.base_planner.state.exclusive:
            return "请先关闭设备底座调整"
        if not self.pc_auto_mode or not self.device_enable_mask & 1:
            return "请在自动模式下开启设备总使能"
        if not self.plc_data.Status & 1:
            return "请确认伺服正常"
        if not self.chain_stop_confirmed():
            return "请先停止链条，等待停止反馈"
        if self.lidar_status or self.lidar_fault_return_pending or self.lidar_recovery_required or self.raw_data_timeout_active or self.realtime_queue_fault:
            return "激光采集异常或正在恢复"
        if occupied is None:
            occupied = workpiece_queue_occupied(self)
        if occupied:
            return "队列不完整、仍有工件数据或扫描未结束"
        if not self.cleaning_mode:
            try:
                spray_position_tolerance(self)
            except ValueError as exc:
                return str(exc)
        return ""

    def _apply_mode(self, message: dict) -> None:
        request_id = message.get("mode_request_id")
        if type(request_id) is not int or request_id <= self.mode_request_id or message.get("plc_generation") != self.plc_connection_generation:
            return
        self.mode_request_id = request_id
        if self.simulation_mode or not self.plc_connected or self.manual_chain_shutdown.is_set() or self.base_planner.state.exclusive:
            return
        requested_at = message.get("requested_at")
        if not isinstance(requested_at, (int, float)) or not 0 <= time.monotonic() - requested_at <= 2:
            logger.warning("模式切换请求已过期，请重新操作")
            return
        if "pc_auto_mode" in message:
            if type(message["pc_auto_mode"]) is bool and not self.device_enable_mask & 1 and not self.cleaning_mode:
                self.pc_auto_mode = message["pc_auto_mode"]
        elif message["cleaning_mode"] is False and self.cleaning_mode and not self.cleaning_returning:
            if self._cleaning_interruption:
                self.cleaning_mode = False
                self._cleaning_interruption = ""
            else:
                self.cleaning_returning = True
        elif message["cleaning_mode"] is True and not self.cleaning_mode and not self._cleaning_error():
            self.device_enable_mask = 1
            self._reset_device_motion()
            self.cleaning_mode = True

    def _set_base_adjustment(self, message: dict) -> None:
        was_adjusting = self.base_planner.state.adjusting
        self.base_planner.set_adjustment(self, message)
        if was_adjusting or not self.base_planner.state.adjusting:
            return
        self._reset_device_motion()

    def _reset_device_motion(self) -> None:
        """断线、清理或底座接管时丢弃旧规划，避免恢复之前的设备动作。"""
        self.cleaning_return_complete = False
        self.last_operate_state = 0
        for cfg in self.machine_config.values():
            sn = cfg["sn"]
            self.device_returning_to_origin[sn] = False
            self.device_origin_complete[sn] = False
            if self.strategy_name == "frame_by_frame" and self.frame_by_frame_motion_planner is not None:
                self.frame_by_frame_motion_planner._reset_device_motion_state(sn, cfg["type"])
            elif self.strategy_name == "complete_workpiece" and self.complete_workpiece_planner is not None:
                self.complete_workpiece_planner._reset_device_motion_state(cfg["type"], sn)

    def _apply_device_enable(self, msg: dict) -> None:
        if self.cleaning_mode or self.base_planner.state.exclusive:
            return
        mask = msg["device_enable_mask"]
        if type(mask) is not int or not 0 <= mask <= DEVICE_ENABLE_MASK:
            logger.warning("Invalid device enable mask")
            return
        self._enable_request_id = msg.get("device_enable_request_id")
        target = mask if mask & 1 else 0
        try:
            if self.preprogram_stop and target & ~self.device_enable_mask:
                raise ValueError(self.preprogram_stop)
            if msg.get("plc_generation", self.plc_connection_generation) != self.plc_connection_generation:
                raise ValueError("PLC 已重连，请重新操作")
            validate_enable_transition(self.device_enable_mask, target, self.pc_auto_mode, self._all_devices_at_safe())
        except ValueError as exc:
            self._enable_error = str(exc)
            logger.warning(f"Device enable command rejected: {exc}")
            self._publish_ui_status(connected=True, force=True)
            return
        self.cleaning_return_complete = False
        self.device_enable_mask = target
        self._enable_error = ""

    def _update_enable_value(self):
        try:
            while not self.control_queue.empty():
                msg = self.control_queue.get_nowait()
                logger.info(f"control_queue recv: {msg}")
                if not isinstance(msg, dict):
                    logger.warning("control_queue msg is not dict, skipped")
                    continue

                if "pc_auto_mode" in msg or "cleaning_mode" in msg:
                    self._apply_mode(msg)
                    continue
                if "base_adjustment" in msg:
                    self._set_base_adjustment(msg)
                    continue
                if "base_targets" in msg:
                    if not self.cleaning_mode:
                        self.base_planner.request(msg)
                    continue

                if "manual_chain_action" in msg:
                    self._apply_manual_chain_command(msg)
                    continue

                if "device_enable_mask" in msg:
                    self._apply_device_enable(msg)
                    continue

                if "lidar_scan_speed" in msg and is_continuous_bidirectional_mode(self.strategy_name):
                    self.continuous_scan.set_speed(msg["lidar_scan_speed"])
                    logger.info(f"Scan and homing speed updated to {self.continuous_scan.speed} mm/s")
                    continue

                # machine config
                if "machine" in msg:
                    if self.base_planner.state.exclusive:
                        self.base_planner.abort("运动期间设备配置发生变化")
                        continue
                    machine_msg = msg.get("machine")
                    if not isinstance(machine_msg, dict):
                        logger.warning("machine msg is not dict, skipped")
                        continue
                    sn = machine_msg.get("sn")
                    if sn is None:
                        logger.warning("machine msg without sn, skipped")
                        continue
                    config = {k: v for k, v in machine_msg.items() if k != "sn"}
                    self._handle_config_update(sn=sn, config=config)
                    continue

                # spray config
                if "spray" in msg:
                    spray_cfg = msg.get("spray")
                    if not isinstance(spray_cfg, dict):
                        logger.warning("spray msg is not dict, skipped")
                        continue
                    self._handle_spray_update(spray_cfg)
                    continue
                logger.warning(f"Unknown control message type: {msg}")

        except Exception as e:
            logger.error(f"deal control queue error: {str(e)}")

    def _handle_config_update(self, sn: int, config: dict):
        if self.preprogram_snapshot is not None:
            logger.warning("预编程模式忽略运行中的设备参数修改，完整重启软件后生效")
            return
        if "spray_functions" in config:
            resolve_spray_functions(config["spray_functions"])
        config = normalize_machine_offset_values(config, fill_missing=False)
        sn_key = str(sn)
        if sn_key in self.machine_config:
            self.machine_config[sn_key].update(config)
        else:
            logger.warning(f"SN[{sn}] not found in machine_config, create one")
            self.machine_config[sn_key] = {"sn": sn, **config}

        if sn not in self.runtime_machine_config:
            logger.warning(f"SN[{sn}] not found, create runtime config")
            self.runtime_machine_config[sn] = {}
        runtime_cfg = self.runtime_machine_config[sn]
        for key, value in config.items():
            if key == "flat" and isinstance(value, dict):
                flat_runtime_cfg = runtime_cfg.setdefault("flat", {})
                for flat_key, flat_value in value.items():
                    if flat_key in self.runtime_param_keys:
                        flat_runtime_cfg[flat_key] = flat_value
                continue
            if key not in self.runtime_param_keys:
                continue
            runtime_cfg[key] = value
        logger.info(f"SN[{sn}] runtime config updated: {runtime_cfg}")

    def _handle_spray_update(self, spray_cfg: dict):
        if not hasattr(self, "runtime_spray_config"):
            self.runtime_spray_config = {}
        for key, value in spray_cfg.items():
            if key == "base_move_timeout_s":
                # 底座超时仅使用启动时加载的 SprayConfig.toml。
                continue
            self.runtime_spray_config[key] = value
        logger.info(f"Spray runtime config updated: {self.runtime_spray_config}")

    def _strategy_frame(self) -> SendMovingFrameData:
        if is_continuous_bidirectional_mode(self.strategy_name):
            planner = self.continuous_bidirectional_planner
        elif is_complete_workpiece_mode(self.strategy_name):
            planner = self.complete_workpiece_planner
        else:
            planner = self.frame_by_frame_motion_planner
        frame = planner.build_moving_frame(self)
        if not self.pc_auto_mode or not self.device_enable_mask & 1:
            # 即使上次规划还在回位，重连后也必须重新选择自动并开启总使能。
            frame.Operate = AUTO_MODE_BIT if self.pc_auto_mode else 0
            for axis in frame.AxisList:
                axis.Speed = axis.Status = 0
        return frame

    def _hold_frame(self) -> SendMovingFrameData:
        axes = hold_axes(self.plc_data.AxisList)
        return SendMovingFrameData(HeartBeat=self.plc_data.HeartBeat, Status=int(workpiece_queue_occupied(self)), AxisList=axes)

    def _cleaning_frame(self) -> SendMovingFrameData:
        # 整件数据可能在本周期处理开关后才入队，每次发帧前复核。中断后须手动退出，不自动续动。
        frame = self._hold_frame()
        frame.Operate = (AUTO_MODE_BIT | (self.device_enable_mask & 1)) if self.pc_auto_mode else 0
        error = self._cleaning_error(bool(frame.Status))
        if not error:
            try:
                stopped = position_x_axes(self, frame, extend=not self.cleaning_returning, tolerance=spray_position_tolerance(self))
                if not self.cleaning_returning:
                    frame.Operate |= CLEAN_MODE_BIT
                elif stopped:
                    self.cleaning_mode = self.cleaning_returning = False
                    self.cleaning_return_complete = True
                return frame
            except (ValueError, KeyError, IndexError, TypeError, AttributeError, OverflowError) as exc:
                error = str(exc) or "X 轴配置或反馈无效"
        if not self._cleaning_interruption:
            self.cleaning_returning = False
            self._cleaning_interruption = error
            logger.warning(f"清理已中止，{error}，请关闭清理模式")
        return frame

    def _axis_to_moving_frame(self) -> SendMovingFrameData:
        chain_control, chain_speed = self._chain_command()
        if self.manual_chain_shutdown.is_set():
            self.base_planner.abort("软件停止")
            frame = self._hold_frame()
            chain_control &= ~2
            chain_speed = 0
        elif self.cleaning_mode:
            frame = self._cleaning_frame()
        elif (frame := self.base_planner.build_moving_frame(self)) is not None:
            chain_control &= ~2
            chain_speed = 0
            if self.base_planner.state.finished:
                self.device_enable_mask = 0
                self.pc_auto_mode = False
            elif self.pc_auto_mode:
                frame.Operate |= AUTO_MODE_BIT
        else:
            frame = self._strategy_frame()
            if self.preprogram_snapshot is not None and not self.preprogram_stop:
                dispatcher = self.complete_workpiece_planner.preprogram
                if dispatcher is not None and dispatcher.stop_reason:
                    # 同一帧中其他设备可能已计算出开枪指令。先全部保持，随后按原联锁顺序回位。
                    self.preprogram_stop = dispatcher.stop_reason
                    frame.AxisList = hold_axes(self.plc_data.AxisList)
                    chain_control, chain_speed = self._chain_command()
        frame.ChainControl = chain_control
        frame.ChainSpeed = chain_speed
        for lidar, count in zip(frame.LidarList, self.lidar_occlusion_counts, strict=True):
            lidar.OcclPointCount = min(count, 32767)  # PLC 字段为有符号 Int16。
        return frame

    def _all_devices_at_safe(self) -> bool:
        return self._unsafe_device_axes() == ()

    def _unsafe_device_axes(self) -> tuple[tuple[int, tuple[str, ...]], ...] | None:
        planner = (getattr(self, "continuous_bidirectional_planner", None) if getattr(self, "strategy_name", "") == "continuous_bidirectional" else
                   getattr(self, "complete_workpiece_planner", None) if getattr(self, "strategy_name", "") == "complete_workpiece" else
                   getattr(self, "frame_by_frame_motion_planner", None))
        target = getattr(planner, "motion_to_target", None)
        if target is None or not getattr(self, "machine_config", {}):
            return None
        unsafe = []
        try:
            for sn, config in self.machine_config.items():
                axes = target.device_axes_outside_safe_position(config, self.plc_data)
                if axes is None:
                    return None
                if axes:
                    unsafe.append((int(sn), axes))
        except (KeyError, ValueError, TypeError, AttributeError, IndexError):
            return None
        return tuple(sorted(unsafe))

    def after_spray_complete(self, direction: str, sn: int):
        """喷涂完成后删除当前工件，并同步维护 complete_workpiece 的位置跟踪标记。"""
        ok = self.frame_queue_manager.shift_queue(direction, sn)
        if not ok:
            logger.warning(f"shift_queue failed for {direction}, sn={sn}")
            return

        direction_mm_map = self.last_workpiece_chain_mm.get(direction)
        if not direction_mm_map:
            return

        sn_mm_map = direction_mm_map.get(sn)
        if not sn_mm_map:
            return

        new_mm_map = {}
        for old_idx in sorted(sn_mm_map.keys()):
            if int(old_idx) == 0:
                continue
            new_mm_map[int(old_idx) - 1] = sn_mm_map[old_idx]
        direction_mm_map[sn] = new_mm_map

        direction_residual_map = self.last_workpiece_chain_mm_residual.get(direction)
        if not direction_residual_map:
            return

        sn_residual_map = direction_residual_map.get(sn)
        if not sn_residual_map:
            return

        new_residual_map = {}
        for old_idx in sorted(sn_residual_map.keys()):
            if int(old_idx) == 0:
                continue
            new_residual_map[int(old_idx) - 1] = sn_residual_map[old_idx]
        direction_residual_map[sn] = new_residual_map

    def _handle_connection_error(self, plc):
        """处理连接异常，支持初始连接和已连接状态的断开重连"""
        self.device_enable_mask = 0
        self.plc_connected = False
        max_retries = self.read_data_config["plc_connect_max_retries"]
        for attempt in range(max_retries):
            try:
                self._heartbeat.touch()
                print(self._text(f"PLC连接失败，正在尝试第{attempt+1}次重连...", f"PLC connection failed; reconnect attempt {attempt+1}..."))
                try:
                    plc.disconnect(connection_type=self.connection_type)
                except Exception:
                    pass
                self._heartbeat.sleep(10)
                # 尝试重连
                if self._connect_plc(plc):
                    logger.info("PLC reconnected successfully")
                    print(self._text("PLC重连成功.", "PLC reconnected."))
                    self.plc_connected = True
                    return True
            except Exception as e:
                logger.error(f"Reconnect attempt {attempt+1} failed: {str(e)}")

        logger.error(f"Failed to reconnect to PLC after {max_retries} attempts")
        return False

    def _mark_plc_disconnected(self):
        """立即暂停链条相关计时，并通知激光进程 PLC 已断连。"""
        self.plc_connected = False
        self.chain_motion_status = "stopped"
        self._publish_ui_status(connected=False, force=True)
        self.raw_data_timeout_active = False
        self.pulse_history.clear()
        if not self.plc_reconnect_pending:
            self.plc_connection_generation += 1
        self.plc_reconnect_pending = True

        plc_data = getattr(self, "plc_data", None)
        if plc_data is not None:
            setattr(plc_data, "ChainStatus", "stopped")
        fifo = int(getattr(plc_data, "ChainCountCM", 0) or 0)
        self.pulse_queue.put({
            "pulse": -999,
            "fifo": fifo,
            "status": "stopped",
            "plc_generation": self.plc_connection_generation,
        })
        logger.warning(f"PLC disconnected, lidar acquisition paused at fifo={fifo}")
