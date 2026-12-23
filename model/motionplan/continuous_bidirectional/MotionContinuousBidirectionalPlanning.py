import copy

from model.motionplan.motionutil.DeviceEnableHelper import final_operate, requested_operate
from model.motionplan.motionutil.MachineAxisMap import apply_device_axes_to_list
from model.motionplan.motionutil.MotionCleaningPlanning import MotionCleaningPlanning
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.MovingFrameData import SendMovingFrameData
from model.utils.LoggerUtil import logger


class MotionContinuousBidirectionalPlanning:
    """第三模式统一运动规划入口。"""

    def __init__(self, spray_cfg=None):
        self.occupancy = MotionCleaningPlanning()
        self.motion_to_target = MotionToTarget(spray_cfg=spray_cfg)

    def build_moving_frame(self, proc) -> SendMovingFrameData:
        """生成包含激光轴、工位放行和全部喷涂设备轴的PLC运动帧。"""
        operate = requested_operate(proc)
        if proc.continuous_scan.stage != "fault":
            proc.frame_queue_manager.update_continuous_stations(int(proc.plc_data.Status))
        allow_scan = proc.frame_queue_manager.continuous_slot_empty(0) and not proc.continuous_scan_pending
        scan_feedback = copy.copy(proc.plc_data)
        scan_feedback.Operate = operate
        moving_frame = proc.continuous_scan.update(scan_feedback, ready=proc.continuous_lidar_ready and proc.lidar_status == 0, allow_scan=allow_scan)
        if proc.continuous_scan.stage == "scanning":
            proc.continuous_scan_pending = True

        self._build_device_safe_motion(proc, moving_frame, operate)
        moving_frame.Status = int(self.occupancy.has_any_continuous_workpiece(proc.frame_queue_manager))
        return moving_frame

    def _build_device_safe_motion(self, proc, moving_frame: SendMovingFrameData, plc_operate: int):
        """生成安全回位指令，不修改激光轴。"""
        plc_status = int(proc.plc_data.Status or 0)
        plc_enable = bool(plc_operate & 0x01)
        servo_alarm = not bool(plc_status & 0x01)
        lidar_abnormal = int(getattr(proc, "lidar_status", 0) or 0) in (1, 2, 3)
        force_disable_all = (not plc_enable) or servo_alarm or lidar_abnormal or proc.continuous_scan.stage == "fault"

        device_operate = 0
        effective_operate = 0 if force_disable_all else plc_operate
        for sn in range(proc.num_devices):
            machine_cfg = proc.machine_config.get(str(sn))
            if not machine_cfg:
                continue
            runtime_cfg = self._safe_return_runtime_config(proc.runtime_machine_config.get(sn, {}), machine_cfg)

            device_bit = sn + 1
            device_operate_enabled = bool(effective_operate & (1 << device_bit))
            last_device_operate = bool(proc.last_operate_state & (1 << device_bit))
            device_just_closed = last_device_operate and not device_operate_enabled
            should_return_safe = proc.device_returning_to_origin.get(sn, False) or device_just_closed

            if device_operate_enabled or should_return_safe:
                axis_cmds, all_ready = self.motion_to_target.move_to_origin_safe(machine_cfg, runtime_cfg, proc.plc_data)
                proc.device_origin_complete[sn] = bool(all_ready)
                proc.device_returning_to_origin[sn] = not bool(all_ready)
                if device_operate_enabled or not all_ready:
                    device_operate |= 1 << device_bit
            else:
                axis_cmds = self.motion_to_target.hold_current_position(machine_cfg, proc.plc_data)

            if axis_cmds:
                apply_device_axes_to_list(proc.machine_config, sn, axis_cmds, moving_frame.AxisList)

        moving_frame.Operate = final_operate(plc_operate, device_operate)
        proc.last_operate_state = plc_operate
        logger.debug("Continuous motion frame: servo_alarm=%s, Operate=%s", servo_alarm, moving_frame.Operate)

    @staticmethod
    def _safe_return_runtime_config(runtime_cfg: dict, machine_cfg: dict) -> dict:
        """把第三模式的Z回位速度转换为通用安全回位规划器使用的参数。"""
        result = dict(runtime_cfg or {})
        if "z_zeroing_speed" not in result:
            result["z_zeroing_speed"] = result.get("z_back_speed", machine_cfg.get("z_back_speed", 100))
        return result
