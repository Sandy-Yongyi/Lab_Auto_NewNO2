import os

from model.motionplan.frame_by_frame.MotionInOutUpPlanning import MotionInOutUpPlanning
from model.motionplan.frame_by_frame.MotionInOutDownPlanning import MotionInOutDownPlanning
from model.motionplan.motionutil.DeviceEnableHelper import final_operate, requested_operate
from model.motionplan.motionutil.MachineAxisMap import apply_device_axes_to_list
from model.motionplan.motionutil.MotionCleaningPlanning import MotionCleaningPlanning
from model.motionplan.frame_by_frame.MotionManualOutFxPlanning import MotionManualOutFxPlanning
from model.motionplan.frame_by_frame.MotionOut2DServoFramePlanning import MotionOut2DServoFramePlanning
from model.motionplan.frame_by_frame.Motion2DXYServoFramePlanning import Motion2DXYServoFramePlanning
from model.motionplan.frame_by_frame.MotionOutFxFramePlanning import MotionOutFxFramePlanning
from model.motionplan.frame_by_frame.MotionOutLiftFramePlanning import MotionOutLiftFramePlanning
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.motionplan.frame_by_frame.MotionXNUpdown2FramePlanning import MotionXNUpdown2FramePlanning
from model.motionplan.frame_by_frame.MotionXNUpdown4FramePlanning import MotionXNUpdown4FramePlanning
from model.MovingFrameData import SendMovingFrameData, create_axis_list
from model.utils.TomlLoader import TomlLoader


def _iter_machine_cfgs_by_type(machine_config: dict, machine_type: str):
    """按设备类型遍历逐帧模式的设备配置。"""
    for sn_str, machine_cfg in machine_config.items():
        if str(machine_cfg.get("type", "") or "").strip() != machine_type:
            continue
        yield int(sn_str), machine_cfg


class MotionFrameByFramePlanning:
    """frame_by_frame 模式运动执行。"""

    def __init__(self, config_dir=None):
        config_dir = config_dir or os.path.join(os.getcwd(), "model", "tomls")
        spray_cfg = TomlLoader.load(os.path.join(config_dir, "SprayConfig.toml"))
        read_data_cfg = TomlLoader.load(os.path.join(config_dir, "ReadDataConfig.toml"))
        process_cfg = TomlLoader.load(os.path.join(config_dir, "ProcessConfig.toml"))
        self.motion_to_target = MotionToTarget(spray_cfg=spray_cfg)
        frame_cfg = dict(spray_cfg=spray_cfg, read_data_cfg=read_data_cfg, motion_to_target=self.motion_to_target)
        self.out_fx_planner = MotionOutFxFramePlanning(**frame_cfg)
        self.manual_out_fx_planner = MotionManualOutFxPlanning(spray_cfg=spray_cfg, motion_to_target=self.motion_to_target)
        self.inout_up_planner = MotionInOutUpPlanning(process_cfg=process_cfg, **frame_cfg)
        self.inout_down_planner = MotionInOutDownPlanning(process_cfg=process_cfg, **frame_cfg)
        self.out_2d_servo_planner = MotionOut2DServoFramePlanning(**frame_cfg)
        self.xy_servo_planner = Motion2DXYServoFramePlanning(**frame_cfg)
        self.out_lift_planner = MotionOutLiftFramePlanning(read_data_cfg=read_data_cfg)
        self.xn_updown2_planner = MotionXNUpdown2FramePlanning(process_cfg=process_cfg, spray_cfg=spray_cfg)
        self.xn_updown4_planner = MotionXNUpdown4FramePlanning(**frame_cfg)
        self.cleaning_planner = MotionCleaningPlanning()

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
        if not lidar_interlock and self._has_machine_type(proc.machine_config, "out_lift"):
            self._handle_out_lift(proc, moving_frame)

        has_frame_data = self.cleaning_planner.has_any_frame_data(proc.frame_queue_manager)
        clean_mode_enabled, clean_mode_ready = self._resolve_clean_mode_state(proc, force_disable_all, has_frame_data)
        clean_mode_just_closed = self._is_clean_mode_just_closed(proc, clean_mode_enabled)
        if clean_mode_enabled and clean_mode_ready:
            stop_chain = True

        if lidar_interlock:
            enable_value = self._build_lidar_fault_return(proc, axis_list, servo_alarm)
        elif clean_mode_enabled:
            self.inout_up_planner.reset_motion_state()
            self.inout_down_planner.reset_motion_state()
            enable_value = self._build_clean_mode_enable_and_axes(proc, clean_mode_ready, axis_list)
        elif self._is_manual_mode_enabled(proc) and not force_disable_all:
            self.inout_up_planner.reset_motion_state()
            self.inout_down_planner.reset_motion_state()
            enable_value = self._build_manual_mode_enable_and_axes(proc, axis_list)
        else:
            enable_value, auto_stop_chain = self._build_auto_mode_enable_and_axes(
                proc=proc,
                force_disable_all=force_disable_all,
                clean_mode_just_closed=clean_mode_just_closed,
                axis_list=axis_list,
            )
            stop_chain = stop_chain or auto_stop_chain

        proc.last_operate_state = requested_operate(proc)

        moving_frame.AxisList = axis_list
        moving_frame.Operate = final_operate(requested_operate(proc), enable_value)
        moving_frame.HeartBeat = proc.plc_data.HeartBeat
        moving_frame.Status = int(has_frame_data)
        return moving_frame

    def _build_lidar_fault_return(self, proc, axis_list, servo_alarm):
        devices = [
            (sn, cfg) for sn in range(proc.num_devices)
            if (cfg := proc.machine_config.get(str(sn))) and cfg.get("type") != "out_lift"
        ]
        enable_value = 0
        complete = True
        for sn, cfg in devices:
            self._reset_device_motion_state(sn, cfg.get("type", ""))
            if servo_alarm:
                commands, ready = self.motion_to_target.hold_current_position(cfg, proc.plc_data), False
            else:
                commands, ready = self.motion_to_target.move_to_origin_safe(
                    cfg, proc.runtime_machine_config.get(sn, {}), proc.plc_data
                )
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
        if machine_type == "inout_up":
            self.inout_up_planner.reset_motion_state(sn)
        elif machine_type == "inout_down":
            self.inout_down_planner.reset_motion_state(sn)
        elif machine_type == "H2D_XYservo":
            self.xy_servo_planner.reset_motion_state(sn)
        elif machine_type == "out_fx":
            self.out_fx_planner.reset_motion_state(sn)
            self.manual_out_fx_planner.reset_motion_state(sn)
        elif machine_type == "out_2d_servo":
            self.out_2d_servo_planner.reset_motion_state(sn)
        elif machine_type == "xn_updown2":
            self.xn_updown2_planner.reset_motion_state(sn)
        elif machine_type == "xn_updown4":
            self.xn_updown4_planner.reset_motion_state(sn)

    def _build_auto_mode_enable_and_axes(self, proc, force_disable_all, clean_mode_just_closed, axis_list):
        """自动模式逐设备规划；故障时通过关闭有效设备位进入安全返回。"""
        enable_value = 0
        stop_chain = False
        effective_operate = 0 if force_disable_all else requested_operate(proc)

        for sn in range(proc.num_devices):
            machine_cfg = proc.machine_config.get(str(sn))
            if not machine_cfg or machine_cfg.get("type", "") == "out_lift":
                continue

            runtime_cfg = proc.runtime_machine_config.get(sn, {})
            machine_type = machine_cfg.get("type", "")
            device_bit = sn + 1
            device_operate_enabled = (effective_operate & (1 << device_bit)) != 0
            last_device_operate = (proc.last_operate_state & (1 << device_bit)) != 0
            device_just_closed = last_device_operate and not device_operate_enabled
            should_return_safe = self._should_return_safe_before_idle(
                device_operate_enabled=device_operate_enabled,
                device_just_closed=device_just_closed,
                clean_mode_just_closed=clean_mode_just_closed,
                device_returning=proc.device_returning_to_origin[sn],
            )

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
        if machine_type == "inout_up":
            self.inout_up_planner.reset_motion_state(sn)
        elif machine_type == "inout_down":
            self.inout_down_planner.reset_motion_state(sn)
        if machine_type == "xn_updown4":
            self.xn_updown4_planner.reset_motion_state(sn)

        if not should_return_safe:
            return self.motion_to_target.hold_current_position(machine_cfg, proc.plc_data), proc.device_origin_complete.get(sn, False)

        if machine_type == "xn_updown2":
            self.xn_updown2_planner.reset_motion_state(sn, preserve_safe_return=True)
            axis_cmds, all_ready = self.xn_updown2_planner.request_safe_return(machine_cfg, runtime_cfg, proc.plc_data)
            proc.device_returning_to_origin[sn] = not all_ready
        elif machine_type == "out_2d_servo":
            axis_cmds, all_ready = self.out_2d_servo_planner.build_zero_commands(machine_cfg, runtime_cfg, proc.plc_data)
            proc.device_returning_to_origin[sn] = not all_ready
        elif machine_type == "H2D_XYservo":
            axis_cmds, all_ready = self.xy_servo_planner.build_zero_commands(machine_cfg, runtime_cfg, proc.plc_data)
            proc.device_returning_to_origin[sn] = not all_ready
        elif should_return_safe:
            axis_cmds, all_ready = self.motion_to_target.move_to_origin_safe(machine_cfg, runtime_cfg, proc.plc_data)
            proc.device_returning_to_origin[sn] = not all_ready
        else:
            axis_cmds = self.motion_to_target.hold_current_position(machine_cfg, proc.plc_data)
            all_ready = proc.device_origin_complete.get(sn, False)

        return axis_cmds, all_ready

    def _build_active_device_axes(self, proc, sn, machine_cfg, runtime_cfg, machine_type):
        """为已开启设备分发对应的自动运动规划器。"""
        proc.device_returning_to_origin[sn] = False
        proc.device_origin_complete[sn] = False

        if machine_type == "inout_up":
            axis_cmds = self.inout_up_planner.auto_inout_up_move(machine_cfg, runtime_cfg, proc.plc_data, proc.frame_queue_manager)
            device_stop_chain = False
        elif machine_type == "inout_down":
            axis_cmds = self.inout_down_planner.auto_inout_down_move(machine_cfg, runtime_cfg, proc.plc_data, proc.frame_queue_manager)
            device_stop_chain = False
        elif machine_type == "xn_updown2":
            axis_cmds = self.xn_updown2_planner.auto_xn_updown2_move(machine_cfg, runtime_cfg, proc.plc_data, proc.frame_queue_manager)
            device_stop_chain = False
        elif machine_type == "xn_updown4":
            axis_cmds = self.xn_updown4_planner.auto_xn_updown4_move(machine_cfg, runtime_cfg, proc.plc_data, proc.frame_queue_manager)
            device_stop_chain = False
        elif machine_type == "out_2d_servo":
            axis_cmds, device_stop_chain = self.out_2d_servo_planner.auto_out_2d_servo_move(machine_cfg, runtime_cfg, proc.plc_data, proc.frame_queue_manager)
        elif machine_type == "H2D_XYservo":
            axis_cmds, _ = self.xy_servo_planner.auto_xy_servo_move(machine_cfg, runtime_cfg, proc.plc_data, proc.frame_queue_manager)
            device_stop_chain = False
        elif machine_type == "out_fx":
            axis_cmds, _, device_stop_chain = self.out_fx_planner.auto_out_fx_move(
                machine_cfg=machine_cfg,
                runtime_cfg=runtime_cfg,
                plc_data=proc.plc_data,
                frame_queue_manager=proc.frame_queue_manager,
            )
        else:
            # 尚无自动轨迹的设备统一回安全位置。
            axis_cmds, all_ready = self.motion_to_target.move_to_origin_safe(
                machine_cfg, runtime_cfg, proc.plc_data
            )
            proc.device_returning_to_origin[sn] = not all_ready
            proc.device_origin_complete[sn] = all_ready
            device_stop_chain = False

        return axis_cmds, device_stop_chain

    def _build_clean_mode_enable_and_axes(self, proc, clean_mode_ready: bool, axis_list: list) -> int:
        enable_value = 0x01 | self.cleaning_planner.CLEAN_MODE_BIT
        for sn in range(proc.num_devices):
            machine_cfg = proc.machine_config.get(str(sn))
            if not machine_cfg or machine_cfg.get("type") == "out_lift":
                continue

            runtime_cfg = proc.runtime_machine_config.get(sn, {})
            enable_value = self._handle_clean_mode_device(
                proc=proc,
                sn=sn,
                machine_cfg=machine_cfg,
                runtime_cfg=runtime_cfg,
                clean_mode_ready=clean_mode_ready,
                axis_list=axis_list,
                enable_value=enable_value,
            )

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
        if machine_cfg.get("type") == "xn_updown4":
            self.xn_updown4_planner.reset_motion_state(sn)
        if machine_cfg.get("type") == "xn_updown2":
            self.xn_updown2_planner.reset_motion_state(sn)
        if machine_cfg.get("type") == "out_2d_servo":
            axis_cmds, all_ready = self.out_2d_servo_planner.build_zero_commands(machine_cfg, runtime_cfg, proc.plc_data)
            proc.device_returning_to_origin[sn] = not all_ready
            proc.device_origin_complete[sn] = all_ready
        else:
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

    @staticmethod
    def _should_return_safe_before_idle(device_operate_enabled, device_just_closed, clean_mode_just_closed, device_returning):
        if device_returning:
            return True
        if device_just_closed:
            return True
        if clean_mode_just_closed:
            return True
        return False

    def _is_manual_mode_enabled(self, proc) -> bool:
        spray_mode = int(proc.mode_config.get("spray_mode", 0) or 0)
        return spray_mode == 1

    @staticmethod
    def _has_machine_type(machine_config: dict, machine_type: str) -> bool:
        return any(str(machine_cfg.get("type", "") or "").strip() == machine_type for machine_cfg in machine_config.values())

    def _build_manual_mode_enable_and_axes(self, proc, axis_list: list) -> int:
        enable_value = 0x01
        for sn in range(proc.num_devices):
            machine_cfg = proc.machine_config.get(str(sn))
            if not machine_cfg:
                continue
            if machine_cfg.get("type") == "out_lift":
                continue
            runtime_cfg = proc.runtime_machine_config.get(sn, {})
            machine_type = machine_cfg.get("type", "")
            device_bit = sn + 1
            device_operate_enabled = (requested_operate(proc) & (1 << device_bit)) != 0
            if not device_operate_enabled or proc.device_returning_to_origin.get(sn, False):
                enable_value = self._handle_unrequested_device(proc, sn, machine_cfg, runtime_cfg, axis_list, enable_value)
                continue
            enable_value |= 1 << device_bit
            if machine_type == "H2D_XYservo":
                self.xy_servo_planner.reset_motion_state(sn)
            if machine_type == "xn_updown4":
                self.xn_updown4_planner.reset_motion_state(sn)
            if machine_type == "xn_updown2":
                self.xn_updown2_planner.reset_motion_state(sn, preserve_safe_return=True)
                axis_cmds, all_ready = self.xn_updown2_planner.request_safe_return(machine_cfg, runtime_cfg, proc.plc_data)
                proc.device_returning_to_origin[sn] = not all_ready
                proc.device_origin_complete[sn] = all_ready
                if axis_cmds:
                    apply_device_axes_to_list(proc.machine_config, sn, axis_cmds, axis_list)
                if not all_ready:
                    enable_value |= 1 << device_bit
                continue

            if machine_type == "out_2d_servo":
                axis_cmds, all_ready = self.out_2d_servo_planner.build_zero_commands(machine_cfg, runtime_cfg, proc.plc_data)
                proc.device_returning_to_origin[sn] = not all_ready
                proc.device_origin_complete[sn] = all_ready
                if axis_cmds:
                    apply_device_axes_to_list(proc.machine_config, sn, axis_cmds, axis_list)
                if not all_ready:
                    enable_value |= 1 << device_bit
                continue

            if machine_type == "xn_updown4" and device_operate_enabled:
                axis_cmds = self.motion_to_target.hold_current_position(machine_cfg, proc.plc_data)
                proc.device_returning_to_origin[sn] = False
                proc.device_origin_complete[sn] = False
                if axis_cmds:
                    apply_device_axes_to_list(proc.machine_config, sn, axis_cmds, axis_list)
                enable_value |= 1 << device_bit
                continue

            if machine_type == "out_fx" and device_operate_enabled:
                axis_cmds = self.manual_out_fx_planner.auto_manual_out_fx_move(
                    machine_cfg=machine_cfg, runtime_cfg=runtime_cfg, spray_cfg=proc.runtime_spray_config, plc_data=proc.plc_data
                )
                proc.device_returning_to_origin[sn] = False
                proc.device_origin_complete[sn] = False
                if axis_cmds:
                    apply_device_axes_to_list(proc.machine_config, sn, axis_cmds, axis_list)
                enable_value |= 1 << device_bit
                continue

            axis_cmds, all_ready = self.motion_to_target.move_to_origin_safe(machine_cfg, runtime_cfg, proc.plc_data)
            proc.device_returning_to_origin[sn] = not all_ready
            proc.device_origin_complete[sn] = all_ready
            if axis_cmds:
                apply_device_axes_to_list(proc.machine_config, sn, axis_cmds, axis_list)
            if not all_ready:
                enable_value |= 1 << device_bit

        return enable_value

    def _handle_out_lift(self, proc, moving_frame):
        for lift_sn, lift_machine_cfg in _iter_machine_cfgs_by_type(proc.machine_config, "out_lift"):
            lift_direction = str(lift_machine_cfg.get("install_orietation", "") or "").strip()
            if lift_direction not in ("left", "right"):
                continue
            runtime_cfg = proc.runtime_machine_config.get(lift_sn, {})
            lift_axis = self.out_lift_planner.auto_out_lift_machine_move(lift_machine_cfg, runtime_cfg, proc.frame_queue_manager)
            if lift_direction == "left":
                moving_frame.Left2DLiftData = lift_axis
            elif lift_direction == "right":
                moving_frame.Right2DLiftData = lift_axis
