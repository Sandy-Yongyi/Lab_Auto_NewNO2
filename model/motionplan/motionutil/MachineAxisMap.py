"""本项目收发共用的 80 轴映射，按设备 SN 和配置中的 axis_type 排列。"""

from model.utils.LoggerUtil import logger
from model.motionplan.motionutil.MotionUtil import MotionUtil
from model.MovingFrameData import AxisData


INT16_MIN = -32768
INT16_MAX = 32767


def read_axis_position(plc_data, idx: int) -> int | None:
    """保留反馈缺失状态，不能把缺少位置的轴判作已到安全位。"""
    axis_list = getattr(plc_data, "AxisList", None)
    if axis_list is None or idx >= len(axis_list):
        return None

    axis_item = axis_list[idx]
    if isinstance(axis_item, (list, tuple)) and axis_item:
        position = axis_item[0]
    elif isinstance(axis_item, dict):
        position = axis_item.get("Pos")
    else:
        position = getattr(axis_item, "Pos", None)
    try:
        return int(position) if position is not None else None
    except (TypeError, ValueError, OverflowError):
        return None


def get_axis_current_pos(plc_data, idx: int) -> int:
    """兼容无需判断反馈有效性的旧调用。"""
    return read_axis_position(plc_data, idx) or 0


AXIS_LIMIT_KEY: dict[str, dict[str, int]] = {
    "in_rotate": {"z": 0, "y": 1, "x": 2, "r1": 3, "r2": 4},
    "xn_side": {"z": 0, "y": 1, "x": 2, "r": 3},
    "xn_updown": {"z": 0, "y": 1, "x": 2, "r": 3},
    "H2D_XYservo": {"y": 0, "x": 1, "r": 2},
}


SIDE_AXES = ("z", *(f"{axis}{gun}" for gun in range(1, 9) for axis in "yxr"))
MACHINE_AXIS_MAP = {
    kind: {side: dict(zip(axes, range(start + offset, start + offset + len(axes)))) for side, offset in (("left", 0), ("right", 40))}
    for kind, start, axes in (
        ("in_rotate", 0, ("z", "y", "x", "r1", "r2")),
        ("xn_side", 5, SIDE_AXES),
        ("xn_updown", 30, SIDE_AXES[:7]),
        ("H2D_XYservo", 37, ("y", "x", "r")),
    )
}

# 九个激光字段在独立的 LidarList 中，80 个 AxisList 槽位均属于喷涂设备。
LIDAR_AXIS_MAP: dict[str, int] = {}


def get_axis_config_index(machine_type: str, axis_name: str) -> int | None:
    """获取轴在 max_limit_speed / min_limit_pos / max_limit_pos 中的索引。"""
    limit_key = AXIS_LIMIT_KEY.get(machine_type, {})
    return limit_key.get(axis_name.rstrip("0123456789") if machine_type in ("xn_side", "xn_updown") else axis_name)


def get_axis_config_value(machine_cfg: dict, axis_name: str, config_key: str, default: int = 0) -> int:
    """按设备通用轴定义读取配置值，如 safe_pos / max_limit_speed / min_limit_pos / max_limit_pos。"""
    machine_type = machine_cfg.get("type", "")
    values = machine_cfg.get(config_key, [])
    idx = get_axis_config_index(machine_type, axis_name)
    if idx is not None and isinstance(values, (list, tuple)) and idx < len(values):
        return int(values[idx])
    return default


def get_axis_speed_limit(machine_cfg: dict, axis_name: str, default: int = 300) -> int:
    """获取设备指定轴的最大速度。"""
    return get_axis_config_value(machine_cfg, axis_name, "max_limit_speed", default)


def get_axis_position_limits(machine_cfg: dict, axis_name: str, default_min: int = 0, default_max: int = 1000) -> tuple[int, int]:
    """获取设备指定轴的位置最小/最大限位。"""
    if axis_name == "z":
        # 所有设备的 Z 上限配置为从安全位起算的行程，PLC 收发均使用绝对位置。
        start = get_axis_safe_pos(machine_cfg, axis_name)
        return start, start + get_axis_config_value(machine_cfg, axis_name, "max_limit_pos", default_max - start)
    min_limit = get_axis_config_value(machine_cfg, axis_name, "min_limit_pos", default_min)
    max_limit = get_axis_config_value(machine_cfg, axis_name, "max_limit_pos", default_max)
    return min_limit, max_limit


def get_axis_safe_pos(machine_cfg: dict, axis_name: str, default: int = 0) -> int:
    """获取设备指定轴的安全位置。"""
    return get_axis_config_value(machine_cfg, axis_name, "safe_pos", default)


def get_axis_map(machine_type: str, orientation: str) -> dict[str, int]:
    """获取指定设备类型和安装方向的完整轴映射字典。"""
    if machine_type not in MACHINE_AXIS_MAP:
        raise ValueError(f"未知设备类型: {machine_type}, 可用类型: {list(MACHINE_AXIS_MAP.keys())}")
    type_map = MACHINE_AXIS_MAP[machine_type]
    if orientation not in type_map:
        raise ValueError(f"设备 '{machine_type}' 不支持方向 '{orientation}', 可用方向: {list(type_map.keys())}")
    return type_map[orientation]


def get_axis_index(machine_type: str, orientation: str, axis_name: str) -> int:
    """获取指定设备某个轴在 PLC AxisList 中的索引。"""
    axis_map = get_axis_map(machine_type, orientation)
    if axis_name not in axis_map:
        raise ValueError(f"轴 '{axis_name}' 不存在于 {machine_type}/{orientation}, 可用轴: {list(axis_map.keys())}")
    return axis_map[axis_name]


def has_axis(machine_type: str, orientation: str, axis_name: str) -> bool:
    """判断指定设备是否拥有某个轴。"""
    axis_map = get_axis_map(machine_type, orientation)
    return axis_name in axis_map


def build_limited_axis_command(machine_cfg: dict, axis_name: str, axis_data: AxisData) -> AxisData:
    """在写入 PLC 报文前统一限制单轴位置和速度。"""
    min_position, max_position = get_axis_position_limits(machine_cfg, axis_name, INT16_MAX + 1, INT16_MIN - 1)
    if not INT16_MIN <= min_position <= max_position <= INT16_MAX:
        raise ValueError(f"轴 {axis_name} 的位置限位无效: {min_position} ~ {max_position}")
    max_speed = get_axis_speed_limit(machine_cfg, axis_name, -1)
    if not 0 <= max_speed <= INT16_MAX:
        raise ValueError(f"轴 {axis_name} 的速度上限无效: {max_speed}")
    target = MotionUtil.clamp_position(int(axis_data.Pos), min_position, max_position)
    return MotionUtil.build_axis(target, int(axis_data.Speed), int(axis_data.Status), max_speed)


def apply_to_axis_list(machine_data: dict, machine_cfg: dict, axis_list: list):
    """将设备运动指令字典应用到 PLC AxisList 中。"""
    machine_type = machine_cfg.get("type", "")
    orientation = machine_cfg.get("install_orietation", "")
    axis_map = get_axis_map(machine_type, orientation)
    updates = {}
    for axis_name, axis_data in machine_data.items():
        if axis_name == "y" and axis_name not in axis_map:
            for mapped_axis, index in axis_map.items():
                if mapped_axis.startswith("y"):
                    updates[index] = build_limited_axis_command(machine_cfg, mapped_axis, axis_data)
        elif axis_name in axis_map:
            updates[axis_map[axis_name]] = build_limited_axis_command(machine_cfg, axis_name, axis_data)
    if any(index >= len(axis_list) for index in updates):
        raise ValueError("AxisList 长度不足，无法写入设备轴指令")
    for index, command in updates.items():
        axis_list[index] = command


def apply_device_axes_to_list(machine_config: dict, sn: int, axis_cmds: dict, axis_list: list):
    """按设备配置将单台设备的轴运动指令写入 AxisList。"""
    machine_cfg = machine_config.get(str(sn))
    if not machine_cfg:
        return

    try:
        apply_to_axis_list(axis_cmds, machine_cfg, axis_list)
    except Exception as e:
        logger.error(f"将 SN[{sn}] 的轴数据应用到 AxisList 时出错: {e}")
