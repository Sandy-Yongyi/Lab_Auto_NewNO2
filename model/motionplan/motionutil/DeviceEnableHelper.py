"""界面请求与规划器实际使能分开，返回途中不撤销设备使能。"""


DEVICE_ENABLE_MASK = 0x1FF
DEVICE_BITS = DEVICE_ENABLE_MASK & ~1
AUTO_MODE_BIT = 1 << 14
CLEAN_MODE_BIT = 1 << 15


def requested_operate(proc) -> int:
    """接收帧的 Operate 为保留字段，设备和模式指令均由上位机产生。"""
    if not proc.pc_auto_mode:
        return 0
    mask = proc.device_enable_mask & DEVICE_ENABLE_MASK
    return AUTO_MODE_BIT | (mask if mask & 1 else 0)


def final_operate(requested: int, planned: int) -> int:
    if not requested & AUTO_MODE_BIT:
        return 0
    # 总使能关闭后，仍保留返回设备的电使能，直至最后一台完成安全返回。
    devices = planned & DEVICE_BITS
    return AUTO_MODE_BIT | devices | int(bool(requested & 1 or devices))


def validate_enable_transition(current: int, target: int, pc_auto: bool | None, all_safe: bool) -> None:
    if target & 1 and not current & 1 and pc_auto is not True:
        raise ValueError("请先切换到自动模式，再开启设备总使能")
    if current & 1 and not target & 1 and (current & DEVICE_BITS or not all_safe):
        raise ValueError("设备未全部关闭并安全回位，无法关闭使能")
