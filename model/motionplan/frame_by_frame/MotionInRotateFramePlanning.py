class MotionInRotateFramePlanning:
    """内翻转轴暂时只执行安全回位。"""

    def __init__(self, motion_to_target):
        self.motion_to_target = motion_to_target

    def auto_in_rotate_move(self, machine_cfg, runtime_cfg, plc_data, frame_queue_manager):
        return self.motion_to_target.move_to_origin_safe(machine_cfg, runtime_cfg, plc_data)
