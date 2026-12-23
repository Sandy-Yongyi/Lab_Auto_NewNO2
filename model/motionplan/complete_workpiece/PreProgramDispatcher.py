"""完整工件预编程分流。只有明确未匹配的完整工件允许左右伺服二维自动喷涂。"""

from math import isfinite

from model.motionplan.BasePositionConfig import base_pairs
from model.motionplan.complete_workpiece.MotionXYFlatPlanning import MotionXYFlatPlanning
from model.motionplan.complete_workpiece.preprogram import MotionPreProgramPlanning
from model.motionplan.motionutil.MachineAxisMap import get_axis_index, get_axis_position_limits, get_axis_safe_pos, get_axis_speed_limit, read_axis_position
from model.preprogram.PreProgramRepository import ProgramSnapshot
from model.preprogram.ProgramParameters import ProgramParameters
from model.utils.LoggerUtil import logger


def validate_preprogram_setup(machines: dict, spray: dict, read_data: dict) -> None:
    """创建采数和 PLC 进程之前核对相同的八台设备布局、行程和对侧平板换算基准。"""
    base_pairs(machines)
    reference = read_data.get("workpiece_origin_reference_x")
    if isinstance(reference, bool) or not isinstance(reference, (int, float)) or not isfinite(reference) or reference <= 0:
        raise ValueError("左右伺服二维平板喷涂需要有效的 workpiece_origin_reference_x")
    if read_data.get("workpiece_origin_side") not in ("left", "right"):
        raise ValueError("预编程要求 workpiece_origin_side 为 left 或 right")
    timeout = spray.get("preprogram_stall_timeout_s", 5)
    if type(timeout) not in (int, float) or not isfinite(timeout) or timeout <= 0:
        raise ValueError("preprogram_stall_timeout_s 必须为正数")
    for sn, machine in machines.items():
        axes = machine["axis_type"]
        if machine["spray_num"] != sum(name.startswith("x") for name in axes):
            raise ValueError(f"SN {sn} 喷枪数量与 X 轴数量不一致")
        for name in axes:
            low, high = get_axis_position_limits(machine, name)
            if not -32768 <= low <= get_axis_safe_pos(machine, name) <= high <= 32767 or not 0 < get_axis_speed_limit(machine, name, 0) <= 32767:
                raise ValueError(f"SN {sn} 的 {name.upper()} 轴安全位、行程或速度上限无效")


class PreProgramDispatcher:
    def __init__(self, target, spray_cfg, read_data_cfg, machines: dict, snapshot: ProgramSnapshot):
        self.target = target
        self.motion = MotionPreProgramPlanning(target, spray_cfg)
        self.flat = MotionXYFlatPlanning(target, spray_cfg, read_data_cfg)
        self.programs: ProgramSnapshot = {}
        self.invalid: dict[tuple[int, int], str] = {}
        self.stages: dict[int, str] = {}
        self.stop_reason = ""
        for key, machine in machines.items():
            sn = int(key)
            parameters = ProgramParameters(machine, spray_cfg)
            self.programs[sn] = {}
            for number, program in snapshot.get(sn, {}).items():
                try:
                    self.programs[sn][number] = parameters.validated(program)
                except (ValueError, KeyError, TypeError, AttributeError, IndexError) as exc:
                    self.invalid[sn, number] = str(exc)
                    logger.error("SN %s 工件匹配序号 %s 参数无效，禁止执行该程序：%s", sn, number, exc)

    def reset_state(self, sn: int) -> None:
        self.motion.reset_state(sn)
        self.flat.reset_state(sn)
        self.stages.pop(sn, None)

    def _stage(self, sn: int, text: str) -> None:
        if self.stages.get(sn) != text:
            self.stages[sn] = text
            logger.info("预编程 SN %s · %s", sn, text)

    def check_retraction(self, machine, plc, commands) -> None:
        """收枪过程中 Z 仍可能被回位逻辑指令跟链，不能越过可用行程。"""
        z = commands.get("z") if commands else None
        if self.stop_reason or z is None or not z.Speed or machine["type"] == "in_rotate":
            return
        _, upper = get_axis_position_limits(machine, "z")
        if z.Pos != upper or self.target._check_x_axes_arrived_by_type(machine, plc):
            return
        current = read_axis_position(plc, get_axis_index(machine["type"], machine["install_orietation"], "z"))
        if current is None or current >= upper - self.target.tolerance:
            self.stop_reason = f"SN {machine['sn']} · X 轴未收回且 Z 轴跟踪行程不足，已请求停链，请排查后重新启动喷涂"
            logger.error(self.stop_reason)

    @staticmethod
    def _past_device(machine, block) -> bool:
        outside = block.outside_data[0]
        tail = int(block.fifo_frame_pos) - int(outside.outside_z_max)
        station = machine["z_position"] + machine.get("out_z_after_offset", 0) + machine.get("spray_radius", 0)
        if "z" in machine["axis_type"]:
            station += get_axis_safe_pos(machine, "z")
        return tail > station

    def expired_while_disabled(self, machine, queue) -> bool:
        """未开启的设备不消耗轨迹，但不能让已过站工件永久占用清理和底座联锁。"""
        if not queue or not queue[0]:
            return False
        item = queue[0]
        block = item["data"]
        program = self.programs[machine["sn"]].get(item["program_number"])
        if program and any(step["buttons"]["spray_enable"] and step["inputs"]["start"] >= block.fifo_frame_pos for step in program["steps"]):
            return False
        return self._past_device(machine, block)

    def move(self, machine, runtime, plc, queue):
        sn = machine["sn"]
        item = queue[0] if queue else None
        if not item:
            self.reset_state(sn)
            return self.target.move_to_origin_safe(machine, runtime, plc)[0], False
        number = item["program_number"]
        block = item["data"]
        program = self.programs[sn].get(number)
        if item.get("finished"):
            commands, safe = self.target.move_to_origin_safe(machine, runtime, plc)
            done, stop = safe and self._past_device(machine, block), False
            stage = item["finished"]
        elif item["match_status"] == "matched" and program is not None:
            commands, done, stop = self.motion.move(machine, runtime, plc, block, program)
            stage = f"序号 {number} · {self.motion.stage_text(sn)}"
        elif item["match_status"] == "unmatched" and number == 0 and sn in (3, 7) and machine["type"] == "H2D_XYservo":
            commands, done, stop = self.flat.move(machine, runtime, plc, block)
            stage = f"未匹配 · 平板 · {self.flat.stage_text(sn)}"
        else:
            reason = self.invalid.get((sn, number), "未配置程序")
            stage = f"序号 {number} · {reason}" if number else "未匹配 · 跳过"
            commands, safe = self.target.move_to_origin_safe(machine, runtime, plc)
            done, stop = safe and self._past_device(machine, block), False
        if done and not self._past_device(machine, block):
            # 提前完成、无启用轨迹或错过定位时仍需保留工件占用，防止清理或底座过早接管。
            item["finished"] = stage = f"{stage} · 等待过站"
            done = False
        self._stage(sn, stage)
        if stop:
            self.stop_reason = f"SN {sn} · {stage}，已请求停链，请排查后重新启动喷涂"
            logger.error(self.stop_reason)
        if done:
            logger.info("预编程 SN %s · 工件出队，输送位置 %s mm", sn, block.fifo_frame_pos)
            self.reset_state(sn)
        return commands, done
