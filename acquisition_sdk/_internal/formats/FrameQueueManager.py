import copy
from typing import Any, Dict, List
from model.utils.LoggerUtil import logger
from model.utils.StrategyUtil import is_complete_workpiece_mode, is_continuous_bidirectional_mode, validate_strategy_name
from model.utils.TomlLoader import TomlLoader
from model.utils.LidarDirectionUtil import SPLIT_BOTTOM_DIRECTIONS, X_AXIS_DIRECTIONS, get_active_directions, get_point_cloud_directions, get_split_bottom_x_grid
from model.motionplan.motionutil.FrameSearchHelper import FrameSearchHelper
from acquisition_sdk._internal.formats.frame_by_frame.AxisFrameDataFormat import AxisFrameData, AxisData


class FrameQueueManager:
    """
    激光数据帧队列管理器
    功能：
        - frame_by_frame:
            - 根据 SystemConfig.toml 自动创建已配置的激光方向
            - 每个方向一个固定长度 FIFO 队列
            - left / right 按 Y 轴范围初始化全零帧
            - left_upper / right_upper / down 按 X 轴范围初始化全零帧
            - 入队后的帧供只读查询，改写槽位使用 push_frame、replace_frame_range 或 clear
        - complete_workpiece:
            - 根据 machine_config 的安装方向动态创建方向队列
            - 每个方向下按设备 sn 建立固定长度的工件队列，初始值为 None
        - continuous_bidirectional:
            - 按激光方向创建三个原始点云位，依次为激光位、手补位、自动位
            - 到位搬移、放行完成清理，不使用设备SN或链条FIFO移位
    """

    def __init__(self, system_config_path: str, stack_size: int = 1500, y_min: int = 1100, y_max: int = 3800,
                 y_threshold: int = 10, x_min: int = 0, x_max: int = 900, x_threshold: int = 10,
                 strategy_name: str = "frame_by_frame", machine_config: dict | None = None,
                 read_data_config: dict | None = None):
        self.system_config_path = system_config_path
        self.stack_size = stack_size
        self.y_min = y_min
        self.y_max = y_max
        self.y_threshold = y_threshold
        self.x_min = x_min
        self.x_max = x_max
        self.x_threshold = x_threshold
        self.strategy_name = validate_strategy_name(strategy_name)
        self.machine_config = machine_config or {}
        self.read_data_config = read_data_config or {}
        self.frame_stack: Dict[str, List[Any]] = {}
        self._occupied_slots: dict[str, list[bool]] = {}
        self._occupied_counts: dict[str, int] = {}
        self._frame_search_helper = FrameSearchHelper()
        self.queues: Dict[str, Dict[int, List[Any]]] = {}
        self.active_directions = ()
        self._initialize_stacks()

    def _initialize_stacks(self):
        """按策略初始化队列结构。"""
        if is_continuous_bidirectional_mode(self.strategy_name):
            self._initialize_continuous_stacks()
            return
        if is_complete_workpiece_mode(self.strategy_name):
            self._initialize_complete_workpiece_queues()
            return

        self._initialize_frame_stacks()

    def _initialize_continuous_stacks(self):
        """每个激光方向固定三个原始点云位：激光、手补、自动。"""
        system_cfg = TomlLoader.load(self.system_config_path)
        self.active_directions = tuple(get_point_cloud_directions(get_active_directions(system_cfg), self.read_data_config.get("translate_data_origin", 1)))
        if not self.active_directions:
            raise ValueError("No lidar directions configured for continuous mode.")
        self.stack_size = 3
        self.frame_stack = {direction: [None, None, None] for direction in self.active_directions}
        self.continuous_phases = ["empty", "empty", "empty"]
        self.continuous_ack_armed = [False, False, False]
        self.continuous_arrival_consumed = [False, False, False]

    def continuous_slot_empty(self, index: int) -> bool:
        return all(stack[index] is None for stack in self.frame_stack.values())

    def put_continuous_workpiece(self, packet: dict, plc_status: int) -> bool:
        """完整工件一次性写入各方向第0位，不覆盖尚未移走的数据。"""
        if self.continuous_phases[0] != "empty" or not self.continuous_slot_empty(0):
            return False
        same_origin = int(packet.get("translate_data_origin", 2)) == 1
        points_by_direction = {}
        for direction in self.active_directions:
            points = packet.get("all_data") if same_origin else packet.get(f"{direction}_data")
            if points is None:
                raise ValueError(f"Complete point cloud is missing direction: {direction}")
            points_by_direction[direction] = points
        for direction, points in points_by_direction.items():
            self.frame_stack[direction][0] = points
        self._start_continuous_release(0, plc_status)
        logger.info("第三模式整趟原始点云已写入激光位[0]")
        return True

    def _start_continuous_release(self, index: int, plc_status: int):
        self.continuous_phases[index] = "release"
        # 放行完成必须先为0再变为1，不能把上个工件残留的高电平当成本次完成。
        self.continuous_ack_armed[index] = not bool(plc_status & (1 << (2 + index * 2)))

    def update_continuous_stations(self, plc_status: int) -> int:
        """根据放行完成和下一站到位反馈搬移数据，返回PC Status放行位掩码。"""
        for index in range(3):
            arrived = bool(plc_status & (1 << (1 + index * 2)))
            if not arrived:
                self.continuous_arrival_consumed[index] = False
            completed = bool(plc_status & (1 << (2 + index * 2)))
            if self.continuous_phases[index] != "release":
                continue
            if not completed:
                self.continuous_ack_armed[index] = True
            elif self.continuous_ack_armed[index]:
                if index == 2:
                    for stack in self.frame_stack.values():
                        stack[2] = None
                    self.continuous_phases[2] = "empty"
                    logger.info("自动位放行完成，清空原始点云位[2]")
                else:
                    self.continuous_phases[index] = "transit"
                self.continuous_ack_armed[index] = False

        # 从下游往上游搬移，允许不同工件占用三个位置，禁止一份数据同周期跨两站。
        for source, target in ((1, 2), (0, 1)):
            arrived = bool(plc_status & (1 << (1 + target * 2)))
            if self.continuous_phases[source] != "transit" or not arrived or self.continuous_arrival_consumed[target]:
                continue
            if self.continuous_phases[target] != "empty" or not self.continuous_slot_empty(target):
                continue
            for stack in self.frame_stack.values():
                stack[target], stack[source] = stack[source], None
            self.continuous_phases[source] = "empty"
            self.continuous_arrival_consumed[target] = True
            self._start_continuous_release(target, plc_status)
            logger.info(f"第三模式点云位[{source}]移至[{target}]，请求对应工位放行")

        return sum(1 << (index + 1) for index, phase in enumerate(self.continuous_phases) if phase == "release")

    def _initialize_frame_stacks(self):
        """初始化 frame_by_frame 模式的帧队列。"""

        try:
            system_cfg = TomlLoader.load(self.system_config_path)
        except Exception as e:
            logger.error(f"Failed to load SystemConfig.toml: {e}")
            return

        self.active_directions = tuple(get_point_cloud_directions(
            get_active_directions(system_cfg), self.read_data_config.get("translate_data_origin", 1)
        ))

        for direction in self.active_directions:
            self._reset_frame_stack(direction)

        if not self.frame_stack:
            logger.warning("SystemConfig.toml has no lidar directions; no stacks created.")

    def _initialize_complete_workpiece_queues(self):
        """根据 machine_config 初始化 complete_workpiece 模式的按方向/设备队列。"""
        direction_map: Dict[str, Dict[int, List[Any]]] = {}

        for sn_str, cfg in self.machine_config.items():
            orientation = str(cfg.get("install_orietation", "") or "").strip()
            if not orientation:
                logger.warning(f"SN {sn_str} missing install_orietation, skipped in complete_workpiece queues")
                continue

            sn = int(sn_str)
            direction_map.setdefault(orientation, {})[sn] = [None for _ in range(self.stack_size)]

        self.queues = direction_map
        self.active_directions = tuple(direction_map.keys())

        if not self.queues:
            logger.warning("machine_config has no valid orientations; no complete_workpiece queues created.")

    def _create_empty_stack(self, direction: str) -> List[AxisFrameData]:
        """生成一个 stack_size 长度的空 AxisFrameData 队列"""
        return [self.create_empty_frame_for_direction(direction) for _ in range(self.stack_size)]

    def _reset_frame_stack(self, direction: str) -> None:
        self.frame_stack[direction] = self._create_empty_stack(direction)
        self._occupied_slots[direction] = [False] * self.stack_size
        self._occupied_counts[direction] = 0

    def has_any_frame_data(self) -> bool:
        """检查逐帧队列中是否有任意非零坐标帧。"""
        return any(self._occupied_counts.values())

    def create_empty_frame_for_direction(self, direction: str) -> AxisFrameData:
        if direction in SPLIT_BOTTOM_DIRECTIONS:
            return self.create_empty_frame_x(get_split_bottom_x_grid(self.read_data_config))
        if direction in X_AXIS_DIRECTIONS:
            return self.create_empty_frame_x()
        return self.create_empty_frame_y()

    def create_empty_frame_y(self) -> AxisFrameData:
        """
        创建空 AxisFrameData（Y 轴范围，用于 left / right）：
        - 按 y_min ~ y_max, y_threshold 步长生成行
        - 所有值初始化为 0
        """
        frame_list = [AxisData(H_Axis=0, V_Axis_Max=0, V_Axis_Min=0) for _ in range(self.y_min, self.y_max, self.y_threshold)]
        return AxisFrameData(FrameData=frame_list)

    def create_empty_frame_x(self, grid: tuple[int, int, int] | None = None) -> AxisFrameData:
        """
        创建空 AxisFrameData（X 轴范围，用于 left_upper / right_upper / down）：
        - 按 x_min ~ x_max, x_threshold 步长生成行
        - 所有值初始化为 0
        """
        x_min, x_max, threshold = grid if grid is not None else (self.x_min, self.x_max, self.x_threshold)
        frame_list = [AxisData(H_Axis=0, V_Axis_Max=0, V_Axis_Min=0) for _ in range(x_min, x_max, threshold)]
        return AxisFrameData(FrameData=frame_list)

    def create_empty_frame(self) -> AxisFrameData:
        """向后兼容：等同于 create_empty_frame_y"""
        return self.create_empty_frame_y()

    def push_frame(self, direction: str, frame_data: Any, repeat_count: int = 1):
        """
        向 frame_by_frame 队列写入新帧。

        Args:
            direction: 方向
            frame_data: AxisFrameData
            repeat_count: 需要连续补入的帧数。
                - 正常情况下为 1
                - 若 FIFO 跳变，则可将当前帧重复补齐多个位置
        """
        if direction not in self.frame_stack:
            logger.error(f"push_frame failed: direction '{direction}' not initialized.")
            return

        stack = self.frame_stack[direction]
        shift_count = min(int(repeat_count), self.stack_size)
        if shift_count <= 0:
            return

        # 批量前插当前帧，再截断尾部，避免逐帧循环右移
        keep = self.stack_size - shift_count
        occupancy = self._occupied_slots.get(direction)
        if occupancy is not None:
            occupied = self._frame_search_helper.frame_has_data(frame_data)
            self._occupied_counts[direction] += int(occupied) * shift_count - sum(occupancy[keep:])
            self._occupied_slots[direction] = [occupied] * shift_count + occupancy[:keep]
        self.frame_stack[direction] = [frame_data] * shift_count + stack[:keep]

    def replace_frame_range(self, direction: str, offset: int, frame_data: Any, repeat_count: int = 1) -> bool:
        """按槽位覆盖逐帧数据并更新非空计数，槽位保持原位置。"""
        if direction not in self._occupied_slots or offset < 0:
            return False
        stack = self.frame_stack[direction]
        end = min(offset + int(repeat_count), len(stack))
        if end <= offset:
            return False
        slots = self._occupied_slots[direction]
        occupied = self._frame_search_helper.frame_has_data(frame_data)
        count = end - offset
        self._occupied_counts[direction] += int(occupied) * count - sum(slots[offset:end])
        slots[offset:end] = [occupied] * count
        stack[offset:end] = [frame_data] * count
        return True

    def push_workpiece(self, direction: str, sn: int, data: Any) -> tuple[bool, int | None, bool]:
        """
        complete_workpiece 模式下向指定方向/设备队列追加工件。

        返回值：
        (是否成功, 插入索引, 是否因队列已满而左移)
        """
        if direction not in self.queues:
            logger.error(f"Direction {direction} not found in queues")
            return False, None, False

        if sn not in self.queues[direction]:
            logger.error(f"SN {sn} not found in {direction} queues")
            return False, None, False

        data_copy = copy.deepcopy(data) if data is not None else None
        queue = self.queues[direction][sn]

        all_empty = all(item is None or self._is_empty_data(item) for item in queue)

        if all_empty:
            queue[0] = data_copy
            return True, 0, False

        if queue[-1] is not None and not self._is_empty_data(queue[-1]):
            self.shift_queue(direction, sn)
            queue[-1] = data_copy
            return True, len(queue) - 1, True

        for i in range(len(queue)):
            if queue[i] is None or self._is_empty_data(queue[i]):
                queue[i] = data_copy
                return True, i, False

        return False, None, False

    def _is_empty_data(self, data: Any) -> bool:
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

    def shift_queue(self, direction: str, sn: int):
        """complete_workpiece 模式下队列整体左移，丢弃最旧工件。"""
        if direction not in self.queues or sn not in self.queues[direction]:
            return False

        queue = self.queues[direction][sn]
        for i in range(len(queue) - 1):
            queue[i] = queue[i + 1]
        queue[-1] = None
        return True

    def clear(self, direction: str):
        """按当前模式清空指定方向队列。"""
        if is_complete_workpiece_mode(self.strategy_name):
            self.clear_workpieces(direction)
            return

        self.clear_frames(direction)

    def clear_frames(self, direction: str):
        """清空 frame_by_frame / continuous_bidirectional 模式的帧队列。"""
        if is_continuous_bidirectional_mode(self.strategy_name):
            # 三个工位的所有方向属于同一批工件，不能只清一个方向造成错位。
            raise ValueError("Continuous slots are cleared by station arrival and release completion signals.")
        if is_complete_workpiece_mode(self.strategy_name):
            logger.error("clear_frames is not available in complete_workpiece mode")
            return

        if direction in self.frame_stack:
            self._reset_frame_stack(direction)

    def clear_workpieces(self, direction: str):
        """清空 complete_workpiece 模式的某个方向工件队列。"""
        if direction in self.queues:
            for sn in self.queues[direction]:
                self.queues[direction][sn] = [None for _ in range(self.stack_size)]
