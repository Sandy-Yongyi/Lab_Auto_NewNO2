"""三种运动策略共用的底座布局、绝对位置校验和行程保存。"""

import os
import tomllib
from pathlib import Path
from tempfile import NamedTemporaryFile

import tomlkit
from tomlkit.exceptions import TOMLKitError
from tomlkit.items import Array, InlineTable, Table

from model.motionplan.motionutil.MachineAxisMap import INT16_MAX, INT16_MIN, get_axis_config_index, get_axis_map
from model.utils.MachineConfigUtil import MACHINE_CONFIG_FILE_BY_STRATEGY


BASE_TYPES = ("in_rotate", "xn_side", "xn_updown")
SIDES = ("left", "right")
MAX_RAIL_Z = 5000
_SIDE_TYPES = (*BASE_TYPES, "H2D_XYservo")


def _axis_value(device: dict, axis: str, key: str) -> int:
    index = get_axis_config_index(device["type"], axis)
    values = device.get(key)
    if index is None or not isinstance(values, (list, tuple)) or index >= len(values) or type(values[index]) is not int:
        raise ValueError(f"设备 {device['sn']} 的 {axis.upper()} 轴 {key} 配置无效")
    return values[index]


def _validate_positions(device: dict) -> None:
    sn = device["sn"]
    if not INT16_MIN <= _axis_value(device, "x", "min_limit_pos") <= _axis_value(device, "x", "safe_pos") <= _axis_value(device, "x", "max_limit_pos") <= INT16_MAX:
        raise ValueError(f"设备 {sn} 的 X 轴安全位置或限位无效")
    if device["type"] not in BASE_TYPES:
        return
    if type(device.get("z_position")) is not int or device["z_position"] < 0:
        raise ValueError(f"设备 {sn} 的 Z 轴零点距激光距离无效")
    start = _axis_value(device, "z", "safe_pos")
    end = start + _axis_value(device, "z", "max_limit_pos")
    if not 0 <= _axis_value(device, "z", "min_limit_pos") <= start <= end <= MAX_RAIL_Z:
        raise ValueError(f"设备 {sn} 的 Z 轴安全位置或行程无效")
    if type(device.get("z_zeroing_speed")) is not int or not 0 < device["z_zeroing_speed"] <= _axis_value(device, "z", "max_limit_speed") <= INT16_MAX:
        raise ValueError(f"设备 {sn} 的 Z 轴回零速度或速度上限无效")


def base_pairs(config: dict) -> tuple[tuple[dict, dict], ...]:
    """按内翻转、侧面、顶底返回左右设备，并检查包括二维设备在内的 X 轴布局。"""
    if not isinstance(config, dict) or set(config) != {str(sn) for sn in range(8)}:
        raise ValueError("底座控制需要左右各四台设备，设备编号必须为 0 到 7")
    for sn, kind in enumerate(_SIDE_TYPES * 2):
        device = config[str(sn)]
        side = SIDES[sn // 4]
        if not isinstance(device, dict) or type(device.get("sn")) is not int or device["sn"] != sn or device.get("type") != kind or device.get("install_orietation") != side:
            raise ValueError(f"设备 {sn} 的编号、类型或安装方向与 PLC 布局不一致")
        if device.get("axis_type") != list(get_axis_map(kind, side)):
            raise ValueError(f"设备 {sn} 的轴配置与 PLC 映射不一致")
        _validate_positions(device)
    pairs = tuple((config[str(i)], config[str(i + 4)]) for i in range(3))
    for front, rear in zip(pairs, pairs[1:]):
        for device, neighbor in zip(front, rear):
            if device["safe_pos"][0] > neighbor["safe_pos"][0]:
                raise ValueError(f"设备 {device['sn']} 的底座安全位超过后一台设备")
    return pairs


def rail_ends(pairs) -> tuple[int, int]:
    """只有顶底云雀的正向行程延伸到导轨终点，前两台的行程受同侧后一台限制。"""
    return tuple(device["safe_pos"][0] + device["max_limit_pos"][0] for device in pairs[-1])


def remaining_z(positions, end: int) -> tuple[int | None, ...]:
    """内翻转、侧面、顶底的正向可用行程。缺少相邻位置反馈时不推测间距。"""
    limits = (*positions[1:], end)
    return tuple(None if z is None or limit is None else max(0, limit - z) for z, limit in zip(positions, limits))


def constrain_spray_strokes(config: dict) -> None:
    """旧版配置可能把每台的行程都写到导轨终点。启动时只收紧内存中的喷涂行程，保留原值供写盘前核对。"""
    pairs = base_pairs(config)
    for front, rear in zip(pairs, pairs[1:]):
        for device, neighbor in zip(front, rear):
            gap = neighbor["safe_pos"][0] - device["safe_pos"][0]
            if device["max_limit_pos"][0] > gap:
                device["_stored_z_stroke"] = device["max_limit_pos"][0]
                device["max_limit_pos"][0] = gap


def _base_settings(pairs, targets):
    for devices, end in zip(zip(*pairs), rail_ends(pairs)):
        yield from zip(devices, targets, remaining_z(targets, end))


def base_settings_match(pairs, positions, targets) -> bool:
    """原位确认也允许修正旧版行程，无需额外移动轴。"""
    if not targets or positions != tuple((z, z) for z in targets):
        return False
    for device, target, stroke in _base_settings(pairs, targets):
        if device["safe_pos"][0] != target or device.get("_stored_z_stroke", device["max_limit_pos"][0]) != stroke:
            return False
    return True


def normalize_targets(config: dict, targets) -> tuple[int, int, int]:
    """输入及联动修正后的目标均须落在两侧的物理行程内。"""
    if not isinstance(targets, (list, tuple)) or len(targets) != 3 or any(type(target) is not int for target in targets):
        raise ValueError("请为三个底座分别输入整数 Z 轴目标位置")
    normalized = (min(targets), min(targets[1:]), targets[2])
    pairs = base_pairs(config)
    ends = rail_ends(pairs)
    for pair, requested, target in zip(pairs, targets, normalized):
        for device, upper in zip(pair, ends):
            lower = device["min_limit_pos"][0]
            if not lower <= target <= requested <= upper:
                raise ValueError(f"设备 {device['sn']} 的 Z 轴目标或联动调整值超出行程 {lower}～{upper} mm")
    return normalized


def _validated_files(current: Path, config: dict) -> dict[Path, bytes]:
    ends = rail_ends(base_pairs(config))
    paths = [current, *(current.with_name(name) for name in MACHINE_CONFIG_FILE_BY_STRATEGY.values())]
    keys = ("safe_pos", "min_limit_pos", "max_limit_pos", "z_position", "z_zeroing_speed", "max_limit_speed")
    originals = {}
    for path in dict.fromkeys(paths):
        try:
            original = path.read_bytes()
        except FileNotFoundError:
            if path == current:
                raise
            continue
        try:
            disk = tomllib.loads(original.decode("utf-8-sig"))
            if rail_ends(base_pairs(disk)) != ends:
                raise ValueError("左右导轨物理终点与当前策略不一致")
        except ValueError as exc:
            raise ValueError(f"{path.name} 配置无效，{exc}") from exc
        for sn, device in disk.items():
            if path == current:
                loaded = config[sn]
                if "_stored_z_stroke" in loaded:
                    loaded = {**loaded, "max_limit_pos": [loaded["_stored_z_stroke"], *loaded["max_limit_pos"][1:]]}
                if any(device.get(key) != loaded.get(key) for key in keys):
                    raise ValueError(f"{path.name} 设备 {sn} 的配置已变更，请核对底座参数")
            if device["type"] in BASE_TYPES and (device["z_position"] != config[sn]["z_position"] or device["min_limit_pos"][0] != config[sn]["min_limit_pos"][0]):
                raise ValueError(f"{path.name} 设备 {sn} 的 Z 轴零点或物理限位与当前策略不一致")
        originals[path] = original
    return originals


def validate_base_files(machine_config_path: str | Path, config: dict) -> None:
    """运动前核对当前配置与各策略共用的 Z 轴物理参数。"""
    _validated_files(Path(machine_config_path), config)


def _atomic_replace(path: Path, original: bytes, updated: bytes) -> None:
    temporary = NamedTemporaryFile(dir=path.parent, prefix=f".{path.name}.", delete=False)
    try:
        with temporary:
            temporary.write(updated)
            temporary.flush()
            os.fsync(temporary.fileno())
        if path.read_bytes() != original:
            raise ValueError("保存时设备配置文件已被修改，请核对底座参数")
        os.replace(temporary.name, path)
    finally:
        Path(temporary.name).unlink(missing_ok=True)


def _updated_file(original: bytes, pairs, targets) -> bytes:
    encoding = "utf-8-sig" if original.startswith(b"\xef\xbb\xbf") else "utf-8"
    try:
        document = tomlkit.parse(original.decode(encoding))
    except (UnicodeError, TOMLKitError) as exc:
        raise ValueError("无法解析设备配置文件，底座参数未保存") from exc
    for device, target, stroke in _base_settings(pairs, targets):
        section = document.get(str(device["sn"]))
        if not isinstance(section, (Table, InlineTable)):
            raise ValueError(f"设备 {device['sn']} 的底座配置表无效")
        for key, value in (("safe_pos", target), ("max_limit_pos", stroke)):
            values = section.get(key)
            if not isinstance(values, Array) or not values:
                raise ValueError(f"设备 {device['sn']} 的 {key} 缺少 Z 轴配置")
            values[0] = value
    return tomlkit.dumps(document).encode(encoding)


def save_base_positions(machine_config_path: str | Path, config: dict, targets) -> None:
    """同步各策略的安全位与剩余行程，替换失败时按相反顺序恢复已写文件。"""
    normalized = normalize_targets(config, targets)
    originals = _validated_files(Path(machine_config_path), config)
    pairs = base_pairs(config)
    updated = {path: _updated_file(data, pairs, normalized) for path, data in originals.items()}
    written = []
    for path, data in updated.items():
        try:
            _atomic_replace(path, originals[path], data)
        except (OSError, ValueError) as exc:
            if not written:
                raise
            failures = []
            for previous in reversed(written):
                try:
                    _atomic_replace(previous, updated[previous], originals[previous])
                except (OSError, ValueError):
                    failures.append(previous.name)
            status = f"未能恢复 {'、'.join(failures)}，请核对配置" if failures else "其他策略配置已恢复"
            raise OSError(f"{path.name} 保存失败，{status}。{exc}") from exc
        written.append(path)
