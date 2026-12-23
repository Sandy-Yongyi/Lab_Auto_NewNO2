import os
from dataclasses import dataclass

from model.motionplan.motionutil.MachineAxisMap import get_axis_index, get_axis_position_limits, get_axis_speed_limit, read_axis_position
from model.motionplan.motionutil.MotionToTarget import MotionToTarget
from model.motionplan.motionutil.MotionUtil import MotionUtil
from model.motionplan.frame_by_frame.FrameSearchHelper import FrameSearchHelper, iter_z_rows
from model.utils.LoggerUtil import logger
from model.utils.TomlLoader import TomlLoader


@dataclass(frozen=True)
class XYServoGeometry:
    y_min: int | None = None
    y_max: int | None = None
    x_min: int | None = None
    gun_mask: int = 0


class Motion2DXYServoFramePlanning:
    """横向二维伺服：按帧窗口定位 X，自动往复 Y。"""
    def __init__(self, read_data_cfg=None, spray_cfg=None, motion_to_target=None):
        config_dir = os.path.join(os.getcwd(), "model", "tomls")
        read_data_cfg = read_data_cfg if read_data_cfg is not None else TomlLoader.load(os.path.join(config_dir, "ReadDataConfig.toml"))
        spray_cfg = spray_cfg if spray_cfg is not None else TomlLoader.load(os.path.join(config_dir, "SprayConfig.toml"))
        self.z_threshold = int(read_data_cfg.get("z_threshold", 10))
        self.tolerance = int(spray_cfg.get("spray_pos_tolerance", 10))
        self.frame_helper = FrameSearchHelper(self.z_threshold)
        self.motion_to_target = motion_to_target if motion_to_target is not None else MotionToTarget(spray_cfg=spray_cfg)
        self._toward_max: dict[int, bool] = {}
        self._errors: dict[int, str] = {}

    def reset_motion_state(self, sn):
        self._toward_max.pop(int(sn), None)

    def _rows(self, frames, z_start, z_end):
        for row in iter_z_rows(frames, z_start, z_end, self.z_threshold):
            if self.frame_helper.row_has_data(row):
                yield row

    def scan_geometry(self, machine_cfg, runtime_cfg, frame_queue_manager):
        count = int(machine_cfg.get("spray_num", 0))
        spacing = int(machine_cfg.get("spray_radius", 0))
        if count < 1 or spacing <= 0:
            raise ValueError("H2D_XYservo requires positive spray_num and spray_radius")
        center = int(machine_cfg.get("z_position", 0))
        front = self._parameter(machine_cfg, runtime_cfg, "out_z_front_offset")
        after = self._parameter(machine_cfg, runtime_cfg, "out_z_after_offset")
        if front < 0 or after < 0:
            raise ValueError("Z window offsets must not be negative")
        frames = self.frame_helper.get_side_frames(machine_cfg, frame_queue_manager)
        span = spacing * (count - 1) / 2
        rows = list(self._rows(frames, center - span - front, center + span + after))
        valid = [row for row in rows if row.H_Axis is not None and row.V_Axis_Min is not None]
        half = spacing / 2
        first_band_start = center - half - span
        bands = [(first_band_start + i * spacing, first_band_start + (i + 1) * spacing) for i in range(count)]
        mask = sum(1 << i for i, (start, end) in enumerate(bands) if any(self._rows(frames, start, end)))
        if not valid:
            return XYServoGeometry(gun_mask=mask)
        return XYServoGeometry(min(int(row.H_Axis) for row in valid), max(int(row.H_Axis) for row in valid), min(int(row.V_Axis_Min) for row in valid), mask)

    @staticmethod
    def _parameter(machine_cfg, runtime_cfg, key):
        return int(runtime_cfg.get(key, machine_cfg.get(key, 0)))

    @staticmethod
    def _origin_height(machine_cfg, runtime_cfg):
        value = runtime_cfg.get("origin_pos", machine_cfg.get("origin_pos"))
        if isinstance(value, (list, tuple)):
            if len(value) != 1:
                raise ValueError("H2D_XYservo origin_pos must contain exactly one Y height")
            value = value[0]
        if value is None:
            raise ValueError("H2D_XYservo origin_pos is required")
        return int(value)

    @staticmethod
    def _axis(machine_cfg, name, position, speed):
        lower, upper = get_axis_position_limits(machine_cfg, name)
        lower, upper = max(-32768, lower), min(32767, upper)
        speed_limit = get_axis_speed_limit(machine_cfg, name)
        if lower > upper or speed_limit < 0:
            raise ValueError(f"Invalid {name} position/speed limits")
        return MotionUtil.build_axis(MotionUtil.clamp_position(position, lower, upper), speed, 0, min(32767, speed_limit))

    def build_zero_commands(self, machine_cfg, runtime_cfg, plc_data):
        self.reset_motion_state(machine_cfg["sn"])
        try:
            commands, ready = self.motion_to_target.move_to_origin_safe(machine_cfg, runtime_cfg, plc_data)
            if not commands:
                raise ValueError("Missing XY safe return commands")
            commands = {name: self._axis(machine_cfg, name, axis.Pos, axis.Speed) for name, axis in commands.items()}
            return commands, ready
        except Exception as exc:
            logger.error(f"H2D_XYservo safe return failed; disable motion and guns: {exc}")
            return self.motion_to_target.hold_current_position(machine_cfg, plc_data), False

    def auto_xy_servo_move(self, machine_cfg, runtime_cfg, plc_data, frame_queue_manager):
        """将喷枪局部掩码写入 X 轴 Status。"""
        sn = int(machine_cfg["sn"])
        try:
            geometry = self.scan_geometry(machine_cfg, runtime_cfg, frame_queue_manager)
            if geometry.y_min is None or geometry.y_max is None or geometry.x_min is None:
                return self.build_zero_commands(machine_cfg, runtime_cfg, plc_data)[0], 0
            origin_height = self._origin_height(machine_cfg, runtime_cfg)
            y_low = geometry.y_min - self._parameter(machine_cfg, runtime_cfg, "out_down_y_offset") - origin_height
            y_high = geometry.y_max + self._parameter(machine_cfg, runtime_cfg, "out_up_y_offset") - origin_height
            low = self._axis(machine_cfg, "y", y_low, 0).Pos
            high = self._axis(machine_cfg, "y", y_high, 0).Pos
            if low >= high:
                raise ValueError("Y reciprocation range is empty after applying limits")
            y_index = get_axis_index(machine_cfg["type"], machine_cfg["install_orietation"], "y")
            current = int(plc_data.AxisList[y_index].Pos)
            toward_max = self._toward_max.get(sn, True)
            # Keep the two arrival zones disjoint even when the scan produces a narrow stroke.
            tolerance = min(self.tolerance, (high - low - 1) // 2)
            if current >= high - tolerance:
                toward_max = False
            elif current <= low + tolerance:
                toward_max = True
            self._toward_max[sn] = toward_max
            y_cmd = self._axis(machine_cfg, "y", high if toward_max else low, self._parameter(machine_cfg, runtime_cfg, "y_recip_speed"))
            x_target = geometry.x_min - self._parameter(machine_cfg, runtime_cfg, "out_front_x_offset") - int(machine_cfg["x_position"])
            x_cmd = self._axis(machine_cfg, "x", x_target, self._parameter(machine_cfg, runtime_cfg, "x_pos_speed"))
            r_index = get_axis_index(machine_cfg["type"], machine_cfg["install_orietation"], "r")
            r_pos = read_axis_position(plc_data, r_index)
            if r_pos is None:
                raise ValueError("R 轴位置反馈缺失")
            if y_cmd.Speed > 0 and x_cmd.Speed > 0:
                # PLC AxisData.Status is a signed 16-bit field.
                mask = geometry.gun_mask & 0xFFFF
                x_cmd.Status = mask - 0x10000 if mask >= 0x8000 else mask
            self._errors.pop(sn, None)
            return {"y": y_cmd, "x": x_cmd, "r": self._axis(machine_cfg, "r", r_pos, 0)}, x_cmd.Status
        except Exception as exc:
            self.reset_motion_state(sn)
            message = str(exc)
            if self._errors.get(sn) != message:
                logger.error(f"SN[{sn}] H2D_XYservo planning failed; disable motion and guns: {exc}")
                self._errors[sn] = message
            return self.motion_to_target.hold_current_position(machine_cfg, plc_data), 0
