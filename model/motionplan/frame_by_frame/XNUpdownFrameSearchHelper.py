"""顶底云雀共用同侧查梁与运动窗口，按每组喷涂功能计算目标。"""

from dataclasses import dataclass

from acquisition_sdk import BeamDetector
from model.motionplan.frame_by_frame.FrameSearchHelper import iter_z_rows
from model.motionplan.motionutil.MachineAxisMap import get_axis_position_limits


@dataclass(frozen=True)
class XNUpdownTarget:
    """Y 为离地高度，X 已扣除安装位置及内外侧偏移，保留未限幅的端点。"""

    y_absolute: int
    x_min: int
    x_max: int
    y_min: int
    y_max: int
    inner_heights: frozenset[int]
    margin: int

    def can_reciprocate(self, y_absolute: int) -> bool:
        """在两组间距调整后，按实际采用的目标高度复查梁侧安全距离和内侧遮挡。"""
        if not self.y_min <= y_absolute <= self.y_max:
            return False
        return not any(abs(height - y_absolute) <= self.margin for height in self.inner_heights)


class XNUpdownFrameSearchHelper:
    def __init__(self, beam_detector: BeamDetector, safety_beam: int):
        self.beam_detector = beam_detector
        self.safety_beam = int(safety_beam)
        if self.safety_beam < 0:
            raise ValueError("横梁安全距离不能为负")

    @classmethod
    def from_config(cls, process_cfg, read_data_cfg):
        detection_cfg = dict(process_cfg)
        detection_cfg.update({key: read_data_cfg[key] for key in ("y_threshold", "z_threshold") if key in read_data_cfg})
        return cls(BeamDetector(detection_cfg), process_cfg.get("safety_beam", 80))

    def search(self, cfg, frame_stack, center_z, functions) -> tuple[XNUpdownTarget | None, XNUpdownTarget | None]:
        """center_z 已包含 Z 实际反馈。按 Y1、Y2 的功能顺序返回各自的喷涂目标。"""
        side = cfg["install_orietation"]
        frames = frame_stack.get(side, ())
        front, after = int(cfg["out_z_front_offset"]), int(cfg["out_z_after_offset"])
        search_front, search_after = int(cfg["search_front_z_offset"]), int(cfg["search_after_z_offset"])
        if min(front, after, search_front, search_after) < 0:
            raise ValueError("顶底云雀 Z 搜索偏移不能为负")

        rows = list(self._rows(frames, center_z - front, center_z + after))
        if not rows:
            return None, None
        heights = frozenset(int(row.H_Axis) for row in rows)
        # 查梁窗为空时，外侧仍可用运动窗口的轮廓划分上下半区。
        reference = [int(row.H_Axis) for row in self._rows(frames, center_z - search_front, center_z + search_after)] or heights
        y_center = (min(reference) + max(reference)) / 2
        scans = {}
        targets = []
        for group, function in enumerate(functions, 1):
            kind = "upper" if function.endswith("_up") else "lower"
            if kind not in scans:
                beam = self.beam_detector.find_for_side(side, center_z, search_front, search_after, frame_stack, kind)
                scans[kind] = beam, self._geometry(rows, y_center, kind)
            beam, geometry = scans[kind]
            targets.append(self._target(cfg, group, function, beam, geometry, heights))
        return targets[0], targets[1]

    def _rows(self, frames, start_z, end_z):
        for row in iter_z_rows(frames, start_z, end_z, self.beam_detector.z_threshold):
            if row.H_Axis is not None and row.H_Axis > 0:
                yield row

    @staticmethod
    def _geometry(rows, y_center, kind):
        if kind == "upper":
            half = [row for row in rows if row.H_Axis >= y_center]
        else:
            half = [row for row in rows if row.H_Axis <= y_center]
        xs = [int(value) for row in half for value in (row.V_Axis_Min, row.V_Axis_Max) if value is not None and value != 0]
        if not xs:
            return None
        edge = max if kind == "upper" else min
        return min(xs), max(xs), edge(int(row.H_Axis) for row in half)

    def _target(self, cfg, group, function, beam, geometry, heights):
        inner = function.startswith("in_")
        if geometry is None or (inner and not beam["found"]):
            return None
        x_min, x_max, surface = geometry
        origin = int(cfg["origin_pos"][group - 1])
        y_min, y_max = get_axis_position_limits(cfg, f"y{group}")
        low, high = origin + y_min, origin + y_max
        margin = int(cfg[f"{function}_y_offset"])
        if margin < 0:
            raise ValueError("顶底云雀 Y 偏移不能为负")
        above = function in ("out_up", "in_down")
        if beam["found"]:
            # 外顶、外底仍按横梁安全高度预检行程，实际目标来自外轮廓。内侧目标直接取梁边界及安全距离。
            if above:
                boundary = int(beam["y_top"]) + self.safety_beam
                low = max(low, boundary)
                if boundary + margin > high:
                    return None
            else:
                boundary = int(beam["y_bottom"]) - self.safety_beam
                high = min(high, boundary)
                if boundary - margin < low:
                    return None
            if inner:
                surface = boundary
        y_absolute = surface + margin if above else surface - margin
        if not y_min <= y_absolute - origin <= y_max:
            return None
        prefix = "in" if inner else "out"
        x_position = int(cfg["x_position"])
        x_min -= x_position + int(cfg[f"{prefix}_front_x_offset"])
        x_max -= x_position + int(cfg[f"{prefix}_after_x_offset"])
        return XNUpdownTarget(y_absolute, x_min, x_max, low, high, heights if inner else frozenset(), margin)
