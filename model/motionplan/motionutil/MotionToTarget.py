import os
from model.utils.TomlLoader import TomlLoader
from model.motionplan.motionutil.MotionUtil import MotionUtil
from model.motionplan.motionutil.MachineAxisMap import MACHINE_AXIS_MAP, get_axis_map, get_axis_current_pos, get_axis_position_limits, get_axis_safe_pos
from model.motionplan.motionutil.MachineAxisMap import get_axis_speed_limit, read_axis_position


class MotionToTarget:
    def __init__(self, *, spray_cfg=None):
        if spray_cfg is None:
            config_path = os.path.join(os.getcwd(), "model", "tomls", "SprayConfig.toml")
            spray_cfg = TomlLoader.load(config_path)
        self.spray_cfg = spray_cfg
        self.tolerance = self.spray_cfg.get("spray_pos_tolerance", 10)
        self.r_tolerance = int(self.spray_cfg.get("r_tolerance", 1))
        self.x_pre_distance = self.spray_cfg.get("x_pre_distance", 30)

    def is_axis_at_target(self, axis_name: str, current: int | None, target: int) -> bool:
        """R 轴按角度判断到位，直线轴按毫米判断。"""
        tolerance = self.r_tolerance if axis_name.startswith("r") else self.tolerance
        return current is not None and abs(current - target) <= tolerance

    def hold_current_position(self, machine_cfg, plc_data):
        """
        安全维持当前位置：
        - 遍历设备的所有轴，读取当前实际位置作为目标位置
        - 所有轴速度设为 0，设备不会发生任何运动
        - 适用于需要设备"冻结"在当前状态的场景

        Returns:
            dict[str, AxisData]: 轴名称 → 维持当前位置的运动指令
        """
        machine_type = machine_cfg.get("type", "")
        if machine_type not in MACHINE_AXIS_MAP:
            return {}

        orientation = machine_cfg.get("install_orietation", "left")
        axis_type_list = machine_cfg.get("axis_type", [])
        axis_map = get_axis_map(machine_type, orientation)

        axis_cmds = {}
        for axis_name in axis_type_list:
            if axis_name not in axis_map:
                continue
            idx = axis_map[axis_name]
            cur_pos = read_axis_position(plc_data, idx)
            if cur_pos is None:
                cur_pos = get_axis_safe_pos(machine_cfg, axis_name)
            min_limit, max_limit = get_axis_position_limits(machine_cfg, axis_name)
            cur_pos = MotionUtil.clamp_position(cur_pos, min_limit, max_limit)
            # 目标位置 = 当前位置，速度 = 0，设备保持不动
            axis_cmds[axis_name] = MotionUtil.build_axis(cur_pos, 0, 0)

        return axis_cmds

    def move_x_axes_to_target(self, machine_cfg, plc_data, target, speed, status=0):
        """将设备全部 X 轴移动到统一限位目标，并返回是否全部到位。"""
        machine_type = machine_cfg.get("type", "")
        if machine_type not in MACHINE_AXIS_MAP:
            return {}, False

        orientation = machine_cfg.get("install_orietation", "left")
        axis_map = get_axis_map(machine_type, orientation)
        axis_cmds = {}
        all_ready = True

        for axis_name in machine_cfg.get("axis_type", []):
            if not axis_name.startswith("x") or axis_name not in axis_map:
                continue

            min_limit, max_limit = get_axis_position_limits(machine_cfg, axis_name)
            limited_target = MotionUtil.clamp_position(int(target or 0), min_limit, max_limit)
            speed_limit = get_axis_speed_limit(machine_cfg, axis_name)
            axis_cmds[axis_name] = MotionUtil.build_axis(limited_target, int(speed or 0), int(status or 0), speed_limit)
            current = get_axis_current_pos(plc_data, axis_map[axis_name])
            if abs(current - limited_target) > int(self.tolerance or 0):
                all_ready = False

        return axis_cmds, all_ready

    def move_to_origin_safe(self, machine_cfg, runtime_cfg, plc_data):
        """
        安全回安全位：
        基于 axis_type 和 MACHINE_AXIS_MAP 泛型处理
          - 如果 X 型轴未到位 -> 优先让关键轴回到配置 safe_pos，其余轴按安全策略保持/等待
          - 如果 X 型轴已到位 -> 所有轴回到配置 safe_pos
        """
        machine_type = machine_cfg.get("type", "")
        if machine_type not in MACHINE_AXIS_MAP:
            return None, False
        if "z" in machine_cfg.get("axis_type", []) and not self.has_position_feedback(machine_cfg, plc_data):
            return self.hold_current_position(machine_cfg, plc_data), False
        axis_cmds = self._build_device_origin_move(machine_cfg, runtime_cfg, plc_data)
        all_ready = self._check_device_axes_arrived(machine_cfg, plc_data)
        return axis_cmds, all_ready

    def build_return_z_axis(self, machine_cfg, runtime_cfg, plc_data, *, x_ready=None, return_target=None):
        """全部 X 收回前，Z 按链速朝行程上限前进。收回后才以回位速度返回配置位置。"""
        if x_ready is None:
            x_ready = self._check_x_axes_arrived_by_type(machine_cfg, plc_data)
        safe_pos, upper_limit = get_axis_position_limits(machine_cfg, "z")
        speed_limit = get_axis_speed_limit(machine_cfg, "z")
        if not x_ready:
            return MotionUtil.build_axis(upper_limit, self._resolve_follow_z_speed(plc_data), 0, speed_limit)
        target = safe_pos if return_target is None else MotionUtil.clamp_position(return_target, safe_pos, upper_limit)
        speed = runtime_cfg.get("z_zeroing_speed", machine_cfg.get("z_zeroing_speed", 150))
        return MotionUtil.build_axis(target, speed, 0, speed_limit)

    def _build_device_origin_move(self, machine_cfg, runtime_cfg, plc_data):
        """
        通用设备回安全位运动指令构建

        默认逻辑 (非 out_rotate / in_rotate):
        - X 型轴 (x, x1~x5): 直接回各自 safe_pos
        - Z 轴:   X 未到位时先朝最大限制位置运动; X 已到位后回 safe_pos
        - Y 轴:   X 未到位时保持当前位置; X 已到位后回 safe_pos
        - R 轴:   X 未到位时保持当前位置; X 已到位后回 safe_pos

        out_rotate / in_rotate 逻辑:
        - Y 轴:   直接回 safe_pos
        - X 轴:   Y 未到位时保持当前位置; Y 已到位后回 safe_pos
        - Z 轴:   Y 未到位时保持当前位置; Y 已到位后回 safe_pos
        - R 轴:   Y 未到位时保持当前位置; Y 已到位后回 safe_pos

        Returns:
            dict[str, AxisData]: 轴名称 → 运动指令
        """
        machine_type = machine_cfg.get("type", "")
        orientation = machine_cfg.get("install_orietation", "left")
        axis_type_list = machine_cfg.get("axis_type", [])
        x_pos_speed = runtime_cfg.get("x_pos_speed", machine_cfg.get("x_pos_speed", 300))
        y_pos_speed = runtime_cfg.get("y_pos_speed", 100)
        z_zeroing_speed = runtime_cfg.get("z_zeroing_speed", 150)
        chain_speed = self._resolve_follow_z_speed(plc_data)

        axis_map = get_axis_map(machine_type, orientation)
        is_rotate = machine_type in ("out_rotate", "in_rotate")

        axis_cmds = {}

        if is_rotate:
            # out_rotate / in_rotate: 先确保 Y 轴回安全位，再回其余轴
            y_ready = self._check_y_axes_arrived_by_type(machine_cfg, plc_data)

            for axis_name in axis_type_list:
                if axis_name not in axis_map:
                    continue
                idx = axis_map[axis_name]
                cur_pos = get_axis_current_pos(plc_data, idx)
                min_limit, max_limit = get_axis_position_limits(machine_cfg, axis_name)
                safe_pos = self._get_axis_safe_pos(machine_cfg, axis_name)
                safe_target = MotionUtil.clamp_position(safe_pos, min_limit, max_limit)
                axis_speed_limit = self._get_axis_speed_limit(machine_cfg, axis_name)

                if axis_name.startswith("y"):
                    # Y 轴始终直接回安全位
                    cmd = MotionUtil.build_axis(safe_target, y_pos_speed, 0, axis_speed_limit)
                elif axis_name == "z":
                    if not y_ready:
                        cmd = MotionUtil.build_axis(MotionUtil.clamp_position(cur_pos, min_limit, max_limit), chain_speed, 0, axis_speed_limit)
                    else:
                        cmd = MotionUtil.build_axis(safe_target, z_zeroing_speed, 0, axis_speed_limit)
                elif axis_name.startswith("x"):
                    if not y_ready:
                        cmd = MotionUtil.build_axis(MotionUtil.clamp_position(cur_pos, min_limit, max_limit), x_pos_speed, 0, axis_speed_limit)
                    else:
                        cmd = MotionUtil.build_axis(safe_target, x_pos_speed, 0, axis_speed_limit)
                elif axis_name.startswith("r"):
                    if not y_ready:
                        cmd = MotionUtil.build_axis(MotionUtil.clamp_position(cur_pos, min_limit, max_limit), axis_speed_limit, 0, axis_speed_limit)
                    else:
                        cmd = MotionUtil.build_axis(safe_target, axis_speed_limit, 0, axis_speed_limit)
                else:
                    cmd = MotionUtil.build_axis(safe_target, x_pos_speed, 0, axis_speed_limit)

                axis_cmds[axis_name] = cmd
        else:
            # 默认逻辑: 先确保 X 轴回安全位，再回其余轴
            x_ready = self._check_x_axes_arrived_by_type(machine_cfg, plc_data)

            for axis_name in axis_type_list:
                if axis_name not in axis_map:
                    continue
                idx = axis_map[axis_name]
                cur_pos = get_axis_current_pos(plc_data, idx)
                min_limit, max_limit = get_axis_position_limits(machine_cfg, axis_name)
                safe_pos = self._get_axis_safe_pos(machine_cfg, axis_name)
                safe_target = MotionUtil.clamp_position(safe_pos, min_limit, max_limit)
                axis_speed_limit = self._get_axis_speed_limit(machine_cfg, axis_name)

                if axis_name == "z":
                    if not x_ready:
                        cmd = MotionUtil.build_axis(max_limit, chain_speed, 0, axis_speed_limit)
                    else:
                        cmd = MotionUtil.build_axis(safe_target, z_zeroing_speed, 0, axis_speed_limit)
                elif axis_name.startswith("y"):
                    if not x_ready:
                        cmd = MotionUtil.build_axis(MotionUtil.clamp_position(cur_pos, min_limit, max_limit), y_pos_speed, 0, axis_speed_limit)
                    else:
                        cmd = MotionUtil.build_axis(safe_target, y_pos_speed, 0, axis_speed_limit)
                elif axis_name.startswith("x"):
                    cmd = MotionUtil.build_axis(safe_target, x_pos_speed, 0, axis_speed_limit)
                elif axis_name.startswith("r"):
                    if not x_ready:
                        cmd = MotionUtil.build_axis(MotionUtil.clamp_position(cur_pos, min_limit, max_limit), axis_speed_limit, 0, axis_speed_limit)
                    else:
                        cmd = MotionUtil.build_axis(safe_target, axis_speed_limit, 0, axis_speed_limit)
                else:
                    cmd = MotionUtil.build_axis(safe_target, x_pos_speed, 0, axis_speed_limit)

                axis_cmds[axis_name] = cmd

        return axis_cmds

    def _resolve_follow_z_speed(self, plc_data):
        chain_speed = int(getattr(plc_data, "ChainSpeed", 0) or 0)
        if not self._is_chain_running(plc_data):
            return 0
        return chain_speed if chain_speed != 0 else 0

    @staticmethod
    def _is_chain_running(plc_data):
        return getattr(plc_data, "ChainStatus", "stopped") == "moving_forward"

    def _check_y_axes_arrived_by_type(self, machine_cfg, plc_data):
        """
        检查设备类型的 Y 轴是否已到达配置安全位

        用于 out_rotate / in_rotate 设备回安全位时判断 Y 轴是否先到位
        """
        tol = self.tolerance
        machine_type = machine_cfg.get("type", "")
        orientation = machine_cfg.get("install_orietation", "left")
        axis_type_list = machine_cfg.get("axis_type", [])
        axis_map = get_axis_map(machine_type, orientation)
        for axis_name in axis_type_list:
            if axis_name.startswith("y") and axis_name in axis_map:
                cur_pos = get_axis_current_pos(plc_data, axis_map[axis_name])
                min_limit, max_limit = get_axis_position_limits(machine_cfg, axis_name)
                target_pos = MotionUtil.clamp_position(self._get_axis_safe_pos(machine_cfg, axis_name), min_limit, max_limit)
                if abs(cur_pos - target_pos) > tol:
                    return False
        return True

    def _check_x_axes_arrived_by_type(self, machine_cfg, plc_data):
        """
        检查设备类型的所有 X 型轴是否已到达配置安全位

        X 型轴: axis_type 中以 "x" 开头的轴 (x, x1, x2, ..., x5)
        """
        tol = self.tolerance
        machine_type = machine_cfg.get("type", "")
        orientation = machine_cfg.get("install_orietation", "left")
        axis_type_list = machine_cfg.get("axis_type", [])
        axis_map = get_axis_map(machine_type, orientation)
        for axis_name in axis_type_list:
            if axis_name.startswith("x") and axis_name in axis_map:
                cur_pos = get_axis_current_pos(plc_data, axis_map[axis_name])
                min_limit, max_limit = get_axis_position_limits(machine_cfg, axis_name)
                target_pos = MotionUtil.clamp_position(self._get_axis_safe_pos(machine_cfg, axis_name), min_limit, max_limit)
                if abs(cur_pos - target_pos) > tol:
                    return False
        return True

    @staticmethod
    def has_position_feedback(machine_cfg, plc_data):
        axis_map = get_axis_map(machine_cfg["type"], machine_cfg.get("install_orietation", "left"))
        return all(read_axis_position(plc_data, index) is not None for index in axis_map.values())

    def _check_device_axes_arrived(self, machine_cfg, plc_data):
        """
        检查设备类型的所有轴是否均已到达配置安全位
        """
        machine_type = machine_cfg.get("type", "")
        orientation = machine_cfg.get("install_orietation", "left")
        axis_type_list = machine_cfg.get("axis_type", [])
        axis_map = get_axis_map(machine_type, orientation)
        if not axis_type_list or any(name not in axis_map for name in axis_type_list):
            return False
        for axis_name in axis_type_list:
            cur_pos = read_axis_position(plc_data, axis_map[axis_name])
            min_limit, max_limit = get_axis_position_limits(machine_cfg, axis_name)
            target_pos = MotionUtil.clamp_position(self._get_axis_safe_pos(machine_cfg, axis_name), min_limit, max_limit)
            if not self.is_axis_at_target(axis_name, cur_pos, target_pos):
                return False
        return True

    def _get_axis_safe_pos(self, machine_cfg, axis_name):
        return get_axis_safe_pos(machine_cfg, axis_name, default=0)

    def _get_axis_speed_limit(self, machine_cfg, axis_name):
        return get_axis_speed_limit(machine_cfg, axis_name, default=300)
