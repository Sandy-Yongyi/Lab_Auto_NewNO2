"""项目 PLC 报文定义；修改 ModeConfig 后重启，底层始终使用相同收发类名。"""
from dataclasses import dataclass, field
from typing import Annotated, ClassVar
from acquisition_sdk import Int16, Int32, PlcFrame, Repeat


# 字节序配置: '>' = 大端序 (Big-Endian), '<' = 小端序 (Little-Endian)
_BYTE_ORDER = ">"
AXIS_LIST_COUNT = 78
LIDAR_LIST_COUNT = 9


@dataclass
class AxisData(PlcFrame):
    """单轴数据。"""
    BYTE_ORDER = _BYTE_ORDER
    Pos: Annotated[int, Int16()] = 0
    Speed: Annotated[int, Int16()] = 0
    Status: Annotated[int, Int16()] = 0


@dataclass
class LidarData(PlcFrame):
    """单个激光被遮挡点数"""
    BYTE_ORDER = _BYTE_ORDER
    OcclPointCount: Annotated[int, Int16()] = 0


def create_axis_list() -> list[AxisData]:
    """按已确认 PLC 顺序创建收发共用伺服轴。"""
    return [AxisData() for _ in range(AXIS_LIST_COUNT)]


def create_Lidar_list() -> list[LidarData]:
    """按已确认 PLC 顺序创建收发共用伺服轴。"""
    return [LidarData() for _ in range(LIDAR_LIST_COUNT)]


@dataclass
class SendMovingFrameData(PlcFrame):
    """发送帧数据结构。"""
    BYTE_ORDER = _BYTE_ORDER
    FRAME_SIZE: ClassVar[int] = 498
    Operate: Annotated[int, Int32()] = 0       # bit0=使能, bit1=左侧翻转轴, bit2=左侧侧面仿形, bit3=左侧顶底仿形, bit4=左侧二维, bit5=右侧翻转轴, bit6=右侧侧面仿形， bit7=右侧顶底仿形, bit8=右侧二维, bit15各轴清理模式
    ChainControl: Annotated[int, Int16()] = 0  # 链条控制位：bit0=使能链条控制权，bit1=链条运行，bit2=链条正转
    ChainSpeed: Annotated[int, Int16()] = 0    # 链条速度
    HeartBeat: Annotated[int, Int16()] = 0     # 心跳递增：最大值30000 重置0
    Status: Annotated[int, Int16()] = 0        # bit0=粉房有工件数据
    LidarList: Annotated[list[LidarData], Repeat(LIDAR_LIST_COUNT)] = field(default_factory=create_Lidar_list)
    AxisList: Annotated[list[AxisData], Repeat(AXIS_LIST_COUNT)] = field(default_factory=create_axis_list)


@dataclass
class ReceiveMovingFrameData(PlcFrame):
    """接收帧数据结构。"""
    BYTE_ORDER = _BYTE_ORDER
    FRAME_SIZE: ClassVar[int] = 498
    ChainPulse: Annotated[int, Int32()] = 0     # 链条脉冲计数（最大值160000pulse）
    ChainSpeed: Annotated[int, Int16()] = 0     # 链条速度
    HeartBeat: Annotated[int, Int16()] = 0      # 心跳递增：最大值30000 重置0
    Status: Annotated[int, Int16()] = 0         # 公共状态位（bit0=1是伺服正常，bit1=1是PC自动模式，bit1=0是PLC点动模式）
    Operate: Annotated[int, Int16()] = 0        # （保留）
    LidarList: Annotated[list[LidarData], Repeat(LIDAR_LIST_COUNT)] = field(default_factory=create_Lidar_list)
    AxisList: Annotated[list[AxisData], Repeat(AXIS_LIST_COUNT)] = field(default_factory=create_axis_list)


START = bytes([2, 2, 2, 2])
END = bytes([3, 3, 3, 3])
ReadCommon = b'\x02\x02\x02\x02\x01\x03\x03\x03\x03'
