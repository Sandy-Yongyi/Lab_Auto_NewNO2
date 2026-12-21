import os

from model.motionplan.frame_by_frame.Motion2DXYServoFramePlanning import Motion2DXYServoFramePlanning
from model.motionplan.frame_by_frame.MotionInRotateFramePlanning import MotionInRotateFramePlanning
from model.motionplan.frame_by_frame.MotionXNSideFramePlanning import MotionXNSideFramePlanning
from model.motionplan.frame_by_frame.MotionXNUpdownFramePlanning import MotionXNUpdownFramePlanning
from model.motionplan.motionutil.DeviceEnableHelper import final_operate, requested_operate
from model.motionplan.motionutil.MachineAxisMap import MACHINE_AXIS_MAP, apply_device_axes_to_list
from model.motionplan.motionutil.MotionCleaningPlanning import MotionCleaningPlanning
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.MovingFrameData import SendMovingFrameData, create_axis_list
from model.utils.TomlLoader import TomlLoader


def _iter_devices(proc):
    """按设备编号遍历已配置且具有轴映射的设备。"""
    for sn in range(proc.num_devices):
        machine_cfg = proc.machine_config.get(str(sn))
        if machine_cfg and machine_cfg.get("type") in MACHINE_AXIS_MAP:
            yield sn, machine_cfg


class MotionFrameByFramePlanning:
    """frame_by_frame 模式运动执行。"""

    def __init__(self, config_dir=None):
        config_dir = config_dir or os.path.join(os.getcwd(), "model", "tomls")
        spray_cfg = TomlLoader.load(os.path.join(config_dir, "SprayConfig.toml"))
        read_data_cfg = TomlLoader.load(os.path.join(config_dir, "ReadDataConfig.toml"))
        process_cfg = TomlLoader.load(os.path.join(config_dir, "ProcessConfig.toml"))
        self.motion_to_target = MotionToTarget(spray_cfg=spray_cfg)
        frame_cfg = dict(spray_cfg=spray_cfg, read_data_cfg=read_data_cfg, motion_to_target=self.motion_to_target)
        self.in_rotate_planner = MotionInRotateFramePlanning(motion_to_target=self.motion_to_target)
        self.xn_side_planner = MotionXNSideFramePlanning(**frame_cfg)
        self.xn_updown_planner = MotionXNUpdownFramePlanning(process_cfg=process_cfg, **frame_cfg)
        self.xy_servo_planner = Motion2DXYServoFramePlanning(**frame_cfg)
        self.cleaning_planner = MotionCleaningPlanning()
        self.stop_chain_requested = False

    def build_moving_frame(self, proc) -> SendMovingFrameData:
        moving_frame = SendMovingFrameData()
        plc_enable = (requested_operate(proc) & 0x01) == 1
        axis_list = create_axis_list()
        servo_alarm = not bool(int(proc.plc_data.Status) & 1)
        lidar_abnormal = int(getattr(proc, "lidar_status", 0) or 0) in (1, 2, 3)
        raw_data_timeout = bool(getattr(proc, "raw_data_timeout_active", False))
        force_disable_all = (not plc_enable) or servo_alarm or lidar_abnormal or raw_data_timeout
        stop_chain = lidar_abnormal or raw_data_timeout

        lidar_interlock = (
            lidar_abnormal
            or getattr(proc, "lidar_fault_return_pending", False)
            or getattr(proc, "lidar_recovery_required", False)
        )

        has_frame_data = self.cleaning_planner.has_any_frame_data(proc.frame_queue_manager)
        clean_mode_enabled, clean_mode_ready = self._resolve_clean_mode_state(proc, force_disable_all, has_frame_data)
        clean_mode_just_closed = self._is_clean_mode_just_closed(proc, clean_mode_enabled)
        if clean_mode_enabled and clean_mode_ready:
            stop_chain = True

        if lidar_interlock:
            enable_value = self._build_lidar_fault_return(proc, axis_list, servo_alarm)
        elif clean_mode_enabled:
            self.xn_side_planner.reset_motion_state()
            self.xn_updown_planner.reset_motion_state()
            enable_value = self._build_clean_mode_enable_and_axes(proc, clean_mode_ready, axis_list)
        else:
            enable_value, auto_stop_chain = self._build_auto_mode_enable_and_axes(
                proc=proc,
                force_disable_all=force_disable_all,
                clean_mode_just_closed=clean_mode_just_closed,
                axis_list=axis_list,
            )
            stop_chain = stop_chain or auto_stop_chain

        self.stop_chain_requested = stop_chain
        proc.last_operate_state = requested_operate(proc)

        moving_frame.AxisList = axis_list
        moving_frame.Operate = final_operate(requested_operate(proc), enable_value)
        moving_frame.HeartBeat = proc.plc_data.HeartBeat
        moving_frame.Status = int(has_frame_data)
        return moving_frame

    def _build_lidar_fault_return(self, proc, axis_list, servo_alarm):
        enable_value = 0
        complete = True
        for sn, cfg in _iter_devices(proc):
            self._reset_device_motion_state(sn, cfg.get("type", ""))
            if servo_alarm:
                commands, ready = self.motion_to_target.hold_current_position(cfg, proc.plc_data), False
            else:
                commands, ready = self.motion_to_target.move_to_origin_safe(cfg, proc.runtime_machine_config.get(sn, {}), proc.plc_data)
                if not ready:
                    enable_value |= 1 << (sn + 1)
            proc.device_origin_complete[sn] = ready
            proc.device_returning_to_origin[sn] = not ready
            complete = complete and ready
            if commands:
                apply_device_axes_to_list(proc.machine_config, sn, commands, axis_list)

        proc.lidar_fault_return_pending = not complete
        return enable_value

    def _reset_device_motion_state(self, sn, machine_type):
        if machine_type == "H2D_XYservo":
            self.xy_servo_planner.reset_motion_state(sn)
        elif machine_type == "xn_side":
            self.xn_side_planner.reset_motion_state(sn)
        elif machine_type == "xn_updown":
            self.xn_updown_planner.reset_motion_state(sn)

    def _build_auto_mode_enable_and_axes(self, proc, force_disable_all, clean_mode_just_closed, axis_list):
        """逐台规划运动，故障时关闭有效设备位并执行安全返回。"""
        enable_value = 0
        stop_chain = False
        effective_operate = 0 if force_disable_all else requested_operate(proc)

        # 旧配置仍选择手动模式时，只允许已开启设备回安全位。
        return_only = int(proc.mode_config.get("spray_mode", 0) or 0) == 1
        for sn, machine_cfg in _iter_devices(proc):
            runtime_cfg = proc.runtime_machine_config.get(sn, {})
            machine_type = machine_cfg.get("type", "")
            device_bit = sn + 1
            device_operate_enabled = (effective_operate & (1 << device_bit)) != 0
            last_device_operate = (proc.last_operate_state & (1 << device_bit)) != 0
            device_just_closed = last_device_operate and not device_operate_enabled
            should_return_safe = device_just_closed or clean_mode_just_closed or proc.device_returning_to_origin[sn] or (return_only and device_operate_enabled)

            if not device_operate_enabled or should_return_safe:
                axis_cmds, all_ready = self._build_inactive_device_axes(proc, sn, machine_cfg, runtime_cfg, machine_type, should_return_safe)
                proc.device_origin_complete[sn] = all_ready
                device_enable = device_operate_enabled or (should_return_safe and not all_ready)
            else:
                axis_cmds, device_stop_chain = self._build_active_device_axes(proc, sn, machine_cfg, runtime_cfg, machine_type)
                stop_chain = stop_chain or device_stop_chain
                device_enable = True

            if axis_cmds:
                apply_device_axes_to_list(proc.machine_config, sn, axis_cmds, axis_list)
            if device_enable:
                enable_value |= 1 << device_bit

        if not force_disable_all:
            enable_value |= 0x01
        return enable_value, stop_chain

    def _build_inactive_device_axes(self, proc, sn, machine_cfg, runtime_cfg, machine_type, should_return_safe):
        """为关闭或正在安全返回的设备生成命令。"""
        if machine_type == "xn_side":
            self.xn_side_planner.reset_motion_state(sn)
        elif machine_type == "xn_updown":
            self.xn_updown_planner.reset_motion_state(sn)

        if not should_return_safe:
            return self.motion_to_target.hold_current_position(machine_cfg, proc.plc_data), proc.device_origin_complete.get(sn, False)

        if machine_type == "H2D_XYservo":
            axis_cmds, all_ready = self.xy_servo_planner.build_zero_commands(machine_cfg, runtime_cfg, proc.plc_data)
        else:
            axis_cmds, all_ready = self.motion_to_target.move_to_origin_safe(machine_cfg, runtime_cfg, proc.plc_data)
        proc.device_returning_to_origin[sn] = not all_ready
        return axis_cmds, all_ready

    def _build_active_device_axes(self, proc, sn, machine_cfg, runtime_cfg, machine_type):
        """为已开启设备分发对应的自动运动规划器。"""
        proc.device_returning_to_origin[sn] = False
        proc.device_origin_complete[sn] = False

        device_stop_chain = False
        if machine_type == "in_rotate":
            axis_cmds, all_ready = self.in_rotate_planner.auto_in_rotate_move(machine_cfg, runtime_cfg, proc.plc_data, proc.frame_queue_manager)
            proc.device_returning_to_origin[sn] = not all_ready
            proc.device_origin_complete[sn] = all_ready
        elif machine_type == "xn_side":
            axis_cmds, _, device_stop_chain = self.xn_side_planner.auto_xn_side_move(machine_cfg, runtime_cfg, proc.plc_data, proc.frame_queue_manager)
        elif machine_type == "xn_updown":
            axis_cmds = self.xn_updown_planner.auto_xn_updown_move(machine_cfg, runtime_cfg, proc.plc_data, proc.frame_queue_manager)
        elif machine_type == "H2D_XYservo":
            axis_cmds, _ = self.xy_servo_planner.auto_xy_servo_move(machine_cfg, runtime_cfg, proc.plc_data, proc.frame_queue_manager)
        else:
            axis_cmds, all_ready = self.motion_to_target.move_to_origin_safe(machine_cfg, runtime_cfg, proc.plc_data)
            proc.device_returning_to_origin[sn] = not all_ready
            proc.device_origin_complete[sn] = all_ready

        return axis_cmds, device_stop_chain

    def _build_clean_mode_enable_and_axes(self, proc, clean_mode_ready: bool, axis_list: list) -> int:
        enable_value = 0x01 | self.cleaning_planner.CLEAN_MODE_BIT
        for sn, machine_cfg in _iter_devices(proc):
            runtime_cfg = proc.runtime_machine_config.get(sn, {})
            enable_value = self._handle_clean_mode_device(proc, sn, machine_cfg, runtime_cfg, clean_mode_ready, axis_list, enable_value)

        return enable_value

    def _resolve_clean_mode_state(self, proc, force_disable_all, has_frame_data):
        clean_mode_enabled = (not force_disable_all) and self.cleaning_planner.is_clean_mode_enabled(requested_operate(proc))
        clean_mode_ready = clean_mode_enabled and not has_frame_data
        if clean_mode_enabled and not clean_mode_ready:
            self.cleaning_planner.log_clean_mode_blocked("当前按帧队列中仍有点云，请关闭清理模式")
        return clean_mode_enabled, clean_mode_ready

    def _handle_clean_mode_device(self, proc, sn, machine_cfg, runtime_cfg, clean_mode_ready, axis_list, enable_value):
        if not requested_operate(proc) & (1 << (sn + 1)):
            return self._handle_unrequested_device(proc, sn, machine_cfg, runtime_cfg, axis_list, enable_value)
        if machine_cfg.get("type") == "H2D_XYservo":
            self.xy_servo_planner.reset_motion_state(sn)
        proc.device_returning_to_origin[sn] = False
        proc.device_origin_complete[sn] = False
        axis_cmds = self.cleaning_planner.build_device_axis_cmds(machine_cfg, runtime_cfg, clean_mode_ready)
        if axis_cmds:
            apply_device_axes_to_list(proc.machine_config, sn, axis_cmds, axis_list)
        return enable_value | (1 << (sn + 1))

    def _is_clean_mode_just_closed(self, proc, clean_mode_enabled):
        last_clean_mode_enabled = self.cleaning_planner.is_clean_mode_enabled(proc.last_operate_state)
        return last_clean_mode_enabled and not clean_mode_enabled

    def _handle_unrequested_device(self, proc, sn, machine_cfg, runtime_cfg, axis_list, enable_value):
        returning = proc.device_returning_to_origin.get(sn, False) or bool(proc.last_operate_state & (1 << (sn + 1)))
        commands, ready = self._build_inactive_device_axes(proc, sn, machine_cfg, runtime_cfg, machine_cfg.get("type", ""), returning)
        proc.device_origin_complete[sn] = ready
        if commands:
            apply_device_axes_to_list(proc.machine_config, sn, commands, axis_list)
        return enable_value | ((1 << (sn + 1)) if returning and not ready else 0)
