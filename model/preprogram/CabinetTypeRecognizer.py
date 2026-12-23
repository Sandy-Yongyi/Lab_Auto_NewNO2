"""自动分区后按外框和全部内部分区的绝对坐标匹配柜型，单位为毫米。"""

from math import isfinite
from numbers import Real
from operator import itemgetter

from acquisition_sdk import BlockData


_BOUND_NAMES = ("x_min", "x_max", "y_min", "y_max", "z_min", "z_max")
_SPATIAL_ORDER = itemgetter(4, 5, 2, 3, 0, 1)


def _coordinate(value, field: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real) or not isfinite(value):
        raise ValueError(f"{field} 必须是有限数值")
    return float(value)


def _bounds(values, field: str) -> tuple[float, ...]:
    if not isinstance(values, (tuple, list)) or len(values) != 6:
        raise ValueError(f"{field} 必须包含 X、Y、Z 三轴的最小值和最大值")
    box = tuple(_coordinate(value, field) for value in values)
    if any(low > high for low, high in zip(box[::2], box[1::2])):
        raise ValueError(f"{field} 的最小值超过最大值")
    return box


def _measured_bounds(region, prefix: str) -> tuple[float, ...]:
    return _bounds([getattr(region, f"{prefix}_{name}", None) for name in _BOUND_NAMES], prefix)


class CabinetTypeRecognizer:
    def __init__(self, config: dict):
        if not isinstance(config, dict) or not isinstance(config.get("matching"), dict) or not isinstance(config.get("cabinet_types"), list):
            raise ValueError("CabinetTypeConfig.toml 需要 matching 与 cabinet_types 配置")
        self.tolerances = []
        for axis in "xyz":
            key = f"tolerance_{axis}_mm"
            tolerance = _coordinate(config["matching"].get(key), key)
            if tolerance < 0:
                raise ValueError(f"{key} 必须大于或等于 0")
            self.tolerances.extend((tolerance, tolerance))
        self.profiles = {}
        for profile in config["cabinet_types"]:
            if not isinstance(profile, dict) or type(profile.get("enabled", True)) is not bool:
                raise ValueError("柜型配置无效，enabled 必须为布尔值")
            if not profile.get("enabled", True):
                continue
            number = profile.get("type")
            if type(number) is not int or not 0 < number <= 2**63 - 1 or number in self.profiles:
                raise ValueError(f"工件匹配序号无效或重复（{number}）")
            outer = _bounds(profile.get("outside_bounds_mm"), f"柜型 {number} 的 outside_bounds_mm")
            inside = profile.get("inside_bounds_mm")
            if not isinstance(inside, list):
                raise ValueError(f"柜型 {number} 缺少有效的 inside_bounds_mm")
            boxes = [_bounds(part, f"柜型 {number} 的 inside_bounds_mm") for part in inside]
            self.profiles[number] = [outer, *sorted(boxes, key=_SPATIAL_ORDER)]
        if not self.profiles:
            raise ValueError("CabinetTypeConfig.toml 中没有启用的柜型")

    def recognize(self, block: BlockData) -> tuple[int, str]:
        """有效轮廓未命中时可按平板处理，数据异常和多重匹配必须单独上报。"""
        if not isinstance(block, BlockData) or not isinstance(block.outside_data, (list, tuple)) or len(block.outside_data) != 1:
            return 0, "invalid"
        if block.inside_data is not None and not isinstance(block.inside_data, (list, tuple)):
            return 0, "invalid"
        try:
            outside = _measured_bounds(block.outside_data[0], "outside")
            inside = []
            for column in block.inside_data or []:
                if not column.subinside_datalist:
                    return 0, "invalid"
                inside.extend(_measured_bounds(part, "subinside") for part in column.subinside_datalist)
        except (AttributeError, TypeError, ValueError, OverflowError):
            return 0, "invalid"
        measured = [outside, *sorted(inside, key=_SPATIAL_ORDER)]
        matches = [number for number, expected in self.profiles.items() if self._matches(measured, expected)]
        if len(matches) > 1:
            return 0, "ambiguous"
        return (matches[0], "matched") if matches else (0, "unmatched")

    def _matches(self, measured, expected) -> bool:
        if len(measured) != len(expected):
            return False
        return all(abs(a - b) <= limit for actual, target in zip(measured, expected) for a, b, limit in zip(actual, target, self.tolerances))
