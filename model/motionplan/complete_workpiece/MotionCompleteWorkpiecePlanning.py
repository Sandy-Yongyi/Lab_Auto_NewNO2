from __future__ import annotations

import os

from model.motionplan.motionutil.DeviceEnableHelper import final_operate, requested_operate

from model.motionplan.motionutil.MachineAxisMap import apply_device_axes_to_list
from model.motionplan.motionutil.MotionCleaningPlanning import MotionCleaningPlanning
from model.motionplan.complete_workpiece.MotionOutFxCompleteWorkpiecePlanning import MotionOutFxCompleteWorkpiecePlanning
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.motionplan.complete_workpiece.MotionXNSidePlanning import MotionXNSidePlanning
from model.motionplan.complete_workpiece.PreProgramDispatcher import PreProgramDispatcher
from model.motionplan.complete_workpiece.WorkpieceMotionHelper import WorkpieceMotionHelper
from model.MovingFrameData import SendMovingFrameData, create_axis_list
from model.utils.LoggerUtil import logger
from model.motionplan.motionutil.MotionUtil import MotionUtil
from model.utils.TomlLoader import TomlLoader


def _get_device_queue(machine_config: dict, frame_queue_manager, sn: int):
    """按设备安装方向和 SN 获取完整工件队列。"""
    machine_cfg = machine_config.get(str(int(sn)))
    if not machine_cfg:
        return None
    direction = str(machine_cfg.get("install_orietation", "") or "").strip()
    if not direction:
        return None
    return frame_queue_manager.queues.get(direction, {}).get(int(sn))


class MotionCompleteWorkpiecePlanning:
    """完整工件模式下的统一运动规划入口。"""

    def __init__(self, config_dir=None, *, preprogram_snapshot=None, machine_config=None, read_data_cfg=None):
        config_dir = config_dir or os.path.join(os.getcwd(), "model", "tomls")
        spray_cfg = TomlLoader.load(os.path.join(config_dir, "SprayConfig.toml"))
        process_cfg = TomlLoader.load(os.path.join(config_dir, "ProcessConfig.toml"))
        self.motion_to_target = MotionToTarget(spray_cfg=spray_cfg)
        self.occupancy = MotionCleaningPlanning()
        self.preprogram = None
        if preprogram_snapshot is not None:
            if machine_config is None or read_data_cfg is None:
                raise ValueError("预编程需要设备配置和统一原点采数配置")
            self.preprogram = PreProgramDispatcher(self.motion_to_target, spray_cfg, read_data_cfg, machine_config, preprogram_snapshot)
            return
        motion_cfg = dict(spray_cfg=spray_cfg, motion_to_target=self.motion_to_target, motion_util=MotionUtil(spray_cfg=spray_cfg))
        self.out_fx_planner = MotionOutFxCompleteWorkpiecePlanning(**motion_cfg)
        self.xn_side_planner = MotionXNSidePlanning(process_cfg=process_cfg, **motion_cfg)

    def build_moving_frame(self, proc) -> SendMovingFrameData:
        """
        根据接收的报文 ReceiveMovingFrameData 生成发送的报文 SendMovingFrameData

        逻辑流程：
        1. 当 Operate 的 bit0（使能位）为 0 时，所有设备都需要回原点
        2. 当使能打开时，检查 Status 的 bit0（伺服正常）
           - 如果伺服报警（bit0=0），所有设备回原点
           - 如果伺服正常，根据 Operate 的各设备位来控制设备运动
        3. 根据设备的回原点状态设置 Operate 的对应位：
           - 如果设备全部轴回0，对应位发 0
           - 如果设备轴未回0，对应位发 1
        4. 将所有设备的轴数据拼接到 AxisList 中
        5. 当任意设备返回当前工件可删除时，立即调用 `after_spray_complete()` 删除当前工件

        Returns:
            SendMovingFrameData: 包含运动指令的发送帧
        """
        moving_frame = SendMovingFrameData()
        enable_value = 0
        operate = requested_operate(proc)
        plc_enable = bool(operate & 1)
        axis_list = create_axis_list()
        # 检查伺服状态
        servo_alarm = not bool(int(proc.plc_data.Status) & 1)
        logger.debug(f"plc_enable={plc_enable}, servo_alarm={servo_alarm}, Operate={operate}, {operate:016b}")
        lidar_abnormal = int(getattr(proc, "lidar_status", 0) or 0) in (1, 2, 3)
        force_disable_all = (not plc_enable) or servo_alarm or lidar_abnormal or bool(self.preprogram and self.preprogram.stop_reason)
        effective_operate = 0 if force_disable_all else operate

        # logger.info("使能打开且伺服正常，处理各设备运动")
        for sn in range(proc.num_devices):
            machine_cfg = proc.machine_config.get(str(sn))
            if not machine_cfg:
                continue
            runtime_cfg = proc.runtime_machine_config.get(sn, {})
            direction = str(machine_cfg.get("install_orietation", "") or "").strip()
            device_queue = _get_device_queue(proc.machine_config, proc.frame_queue_manager, sn)
            done = False

            # 设备序号 0～7 对应 Operate 的 bit1～bit8。
            device_bit = sn + 1
            device_operate_enabled = (effective_operate & (1 << device_bit)) != 0
            machine_type = machine_cfg.get("type", "")

            # 检查设备是否从开启变为关闭（用于对刚才关闭的设备进行回原点处理）
            last_device_operate = (proc.last_operate_state & (1 << device_bit)) != 0
            device_just_closed = last_device_operate and not device_operate_enabled
            if device_just_closed:
                self._reset_device_motion_state(machine_type, sn)
                logger.info(f"SN[{sn}] device closed, reset complete-workpiece motion state")
            should_return_safe = device_just_closed or proc.device_returning_to_origin[sn]
            # logger.debug(f"SN[{sn}] device_operate_enabled={device_operate_enabled}, device_just_closed={device_just_closed}")

            # 设备运动已关闭或刚刚关闭 → 回原点或保持位置
            if not device_operate_enabled or should_return_safe:
                if should_return_safe:
                    # 设备刚从开启变为关闭，或已在回原点途中 → 持续回原点
                    # logger.info(f"SN[{sn}] 设备关闭，持续回原点")
                    axis_cmds, all_ready = self.motion_to_target.move_to_origin_safe(machine_cfg, runtime_cfg, proc.plc_data)
                    proc.device_returning_to_origin[sn] = not all_ready
                else:
                    # 设备一直都是关闭状态 → 保持当前位置
                    # logger.info(f"SN[{sn}] 设备保持当前位置")
                    axis_cmds = self.motion_to_target.hold_current_position(machine_cfg, proc.plc_data)
                    all_ready = proc.device_origin_complete.get(sn, False)

                if axis_cmds:
                    apply_device_axes_to_list(proc.machine_config, sn, axis_cmds, axis_list)

                # 更新设备回原点状态
                proc.device_origin_complete[sn] = all_ready
                if self.preprogram and self.preprogram.expired_while_disabled(machine_cfg, device_queue):
                    proc.after_spray_complete(direction, sn)
                if device_operate_enabled or (should_return_safe and not all_ready):
                    enable_value |= 1 << device_bit

            # 设备运动已开启 → 执行自动运动逻辑
            else:
                # logger.info(f"SN[{sn}] 设备运动开启，执行自动运动")
                proc.device_returning_to_origin[sn] = False
                proc.device_origin_complete[sn] = False

                # 仅自动加工按工件固定参数，关闭回安全位和轴限位始终读取当前配置。
                machine_cfg, runtime_cfg = WorkpieceMotionHelper.queued_config(device_queue, machine_cfg, runtime_cfg)
                axis_cmds, done = self._move_enabled(machine_cfg, runtime_cfg, proc.plc_data, device_queue)

                if axis_cmds:
                    apply_device_axes_to_list(proc.machine_config, sn, axis_cmds, axis_list)

                if done and direction:
                    proc.after_spray_complete(direction, sn)

                # 设备正在运动，Operate 对应位发1
                enable_value |= 1 << device_bit
            if self.preprogram is not None:
                self.preprogram.check_retraction(machine_cfg, proc.plc_data, axis_cmds)
        # 保存当前 Operate 状态作为下一次的 last_operate_state
        proc.last_operate_state = effective_operate if self.preprogram else operate

        moving_frame.AxisList = axis_list
        moving_frame.Operate = final_operate(operate, enable_value)
        moving_frame.HeartBeat = proc.plc_data.HeartBeat
        moving_frame.Status = int(self.occupancy.has_any_workpiece(proc.frame_queue_manager))
        return moving_frame

    def _move_enabled(self, machine_cfg, runtime_cfg, plc_data, device_queue):
        if self.preprogram is not None:
            return self.preprogram.move(machine_cfg, runtime_cfg, plc_data, device_queue)
        if machine_cfg["type"] == "out_fx":
            move = self.out_fx_planner.auto_out_fx_complete_move
        elif machine_cfg["type"] == "xn_side":
            move = self.xn_side_planner.auto_xn_side_machine_move
        else:
            return self.motion_to_target.hold_current_position(machine_cfg, plc_data), False
        commands, done, _ = move(machine_cfg=machine_cfg, runtime_cfg=runtime_cfg, plc_data=plc_data, frame_queue=device_queue)
        return commands, done

    def _reset_device_motion_state(self, machine_type, sn):
        """设备关闭时清理当前工件的主状态与往复子状态，避免重新开启后续喷旧工件。"""
        if self.preprogram is not None:
            self.preprogram.reset_state(sn)
        elif machine_type == "out_fx":
            self.out_fx_planner.reset_motion_state(sn)
        elif machine_type == "xn_side":
            self.xn_side_planner.reset_side_motion_state(sn)
