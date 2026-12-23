import os
from model.MovingFrameData import AxisData
from model.utils.TomlLoader import TomlLoader


class MotionUtil:
    def __init__(self, *, spray_cfg=None):
        if spray_cfg is None:
            config_path = os.path.join(os.getcwd(), "model", "tomls", "SprayConfig.toml")
            spray_cfg = TomlLoader.load(config_path)
        self.spray_cfg = spray_cfg
        self.spray_pos_tolerance = self.spray_cfg.get("spray_pos_tolerance", 10)
        self.r_tolerance = int(self.spray_cfg.get("r_tolerance", 1))
        self.spray_width_distance = self.spray_cfg.get("spray_width_distance", 50)

    @staticmethod
    def clamp_speed(speed: int | None, max_speed: int | None) -> int:
        """
        保证速度在 [0, max_speed] 范围内
        """
        if speed is None:
            return 0
        if max_speed is None:
            return max(0, speed)
        return max(0, min(speed, max_speed))

    @staticmethod
    def clamp_position(value: int | None, min_limit: int, max_limit: int) -> int:
        """按指定的最小值和最大值裁剪轴位置。"""
        if value is None:
            return 0
        return max(min_limit, min(value, max_limit))

    @staticmethod
    def build_axis(target, speed, status, max_speed=None):
        """
        生成 AxisData 指令
        自动对速度做安全限制
        """
        if max_speed is not None:
            speed = MotionUtil.clamp_speed(speed, max_speed)
        return AxisData(Pos=target, Speed=speed, Status=status)

    def is_axis_at_upper_limit(self, machine_cfg: dict, plc_data, axis_name: str) -> bool:
        """按 PLC 位置反馈判断指定轴是否到达配置的行程上限。"""
        from model.motionplan.motionutil.MachineAxisMap import MACHINE_AXIS_MAP, get_axis_map, get_axis_position_limits, read_axis_position

        machine_type = machine_cfg.get("type", "")
        if machine_type not in MACHINE_AXIS_MAP:
            return False

        axis_map = get_axis_map(machine_type, machine_cfg.get("install_orietation", "left"))
        axis_index = axis_map.get(axis_name)
        if axis_index is None:
            return False
        _, upper_limit = get_axis_position_limits(machine_cfg, axis_name)
        current_position = read_axis_position(plc_data, axis_index)
        tolerance = self.r_tolerance if axis_name.startswith("r") else self.spray_pos_tolerance
        return current_position is not None and current_position >= upper_limit - tolerance

    def has_arrived_z(self, machine_z, chain_z):
        """检测Z轴是否到达目标"""
        return (machine_z - self.spray_pos_tolerance) <= chain_z <= (machine_z + self.spray_pos_tolerance)

    def has_over_arrive_z(self, machine_z, chain_z):
        """检测Z轴已经超过目标"""
        return chain_z > (machine_z - self.spray_pos_tolerance)

    def check_if_cabinet(self, blockdata, x_range, y_range, z_range):
        """
        检查是否为柜体:outside_x_range的长宽高必须全部大于配置的x_range, y_range, z_range
        """
        if not blockdata.outside_data or len(blockdata.outside_data) == 0:
            return False

        # 取第一个外侧数据进行检查
        outside_data = blockdata.outside_data[0]

        # 计算实际的长宽高
        actual_x_range = (outside_data.outside_x_max or 0) - (outside_data.outside_x_min or 0)
        actual_y_range = (outside_data.outside_y_max or 0) - (outside_data.outside_y_min or 0)
        actual_z_range = (outside_data.outside_z_max or 0) - (outside_data.outside_z_min or 0)

        # 判断是否全部大于配置的阈值
        return (actual_x_range >= x_range and actual_y_range >= y_range and actual_z_range >= z_range)
