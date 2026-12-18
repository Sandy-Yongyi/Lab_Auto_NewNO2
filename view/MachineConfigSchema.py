"""Parameter labels and editable keys shared with the legacy machine editor."""

PARAM_LABELS = {
    "tracking": "是否跟踪(0否/1是)",
    "y_move_min": "Y轴往复下限(mm)",
    "y_move_max": "Y轴往复上限(mm)",
    "out_front_x_offset": "外侧前X轴偏移(mm)",
    "out_after_x_offset": "外侧后X轴偏移(mm)",
    "in_front_x_offset": "内侧前X轴偏移(mm)",
    "in_after_x_offset": "内侧后X轴偏移(mm)",
    "x_pos_speed": "X轴定位速度(mm/s)",
    "x_recip_speed": "X轴往复速度(mm/s)",
    "front_status_offset": "喷枪前出粉偏移(mm)",
    "after_status_offset": "喷枪后出粉偏移(mm)",
    "out_up_y_offset": "外侧上顶Y轴偏移(mm)",
    "out_down_y_offset": "外侧下底Y轴偏移(mm)",
    "in_up_y_offset": "内侧上顶Y轴偏移(mm)",
    "in_down_y_offset": "内侧下底Y轴偏移(mm)",
    "y_pos_speed": "Y轴定位速度(mm/s)",
    "y_recip_speed": "Y轴往复速度(mm/s)",
    "out_z_front_offset": "外侧Z轴前定位偏移(mm)",
    "out_z_after_offset": "外侧Z轴后定位偏移(mm)",
    "search_front_z_offset": "搜索Z数据前偏移(mm)",
    "search_after_z_offset": "搜索Z数据后偏移(mm)",
    "in_z_front_offset": "内侧Z轴前定位偏移(mm)",
    "in_z_after_offset": "内侧Z轴后定位偏移(mm)",
    "z_back_speed": "Z轴反喷速度(mm/s)",
    "z_zeroing_speed": "Z轴归零速度(mm/s)",
    "outside_total_cycles": "外侧往复喷涂次数",
    "inside_total_cycles": "内侧往复喷涂次数",
    "recip_reduce_distance": "往复减少距离(mm)",
}

IN_ROTATE_PARAM_KEYS = [
    "in_front_x_offset", "in_after_x_offset", "x_pos_speed", "x_recip_speed",
    "in_up_y_offset", "in_down_y_offset", "y_pos_speed", "y_recip_speed",
    "in_z_front_offset", "in_z_after_offset", "z_back_speed", "z_zeroing_speed", "inside_total_cycles",
]

XN_SIDE_PARAM_KEYS = {
    1: [
        "tracking",
        "out_front_x_offset", "out_after_x_offset", "x_pos_speed", "x_recip_speed", "front_status_offset", "after_status_offset",
        "out_up_y_offset", "out_down_y_offset", "y_move_min", "y_move_max", "y_pos_speed", "y_recip_speed",
        "out_z_front_offset", "out_z_after_offset", "z_back_speed", "z_zeroing_speed",
        "outside_total_cycles",
    ],
    2: [
        "out_front_x_offset", "out_after_x_offset", "in_front_x_offset", "in_after_x_offset", "x_pos_speed", "x_recip_speed", "front_status_offset", "after_status_offset",
        "out_up_y_offset", "out_down_y_offset", "in_up_y_offset", "in_down_y_offset", "y_pos_speed", "y_recip_speed",
        "out_z_front_offset", "out_z_after_offset", "in_z_front_offset", "in_z_after_offset", "z_back_speed", "z_zeroing_speed",
        "outside_total_cycles", "inside_total_cycles", "recip_reduce_distance",
    ],
    "2.flat": [
        "out_front_x_offset", "x_pos_speed", "x_recip_speed",
        "out_up_y_offset", "out_down_y_offset", "y_pos_speed", "y_recip_speed",
        "out_z_front_offset", "out_z_after_offset", "recip_reduce_distance",
    ],
    3: [
        "out_front_x_offset", "out_after_x_offset", "x_pos_speed", "x_recip_speed", "front_status_offset", "after_status_offset",
        "out_up_y_offset", "out_down_y_offset", "y_pos_speed", "y_recip_speed",
        "out_z_front_offset", "out_z_after_offset", "z_back_speed", "z_zeroing_speed",
        "outside_total_cycles", "inside_total_cycles", "recip_reduce_distance",
    ],
}

SPRAY_FUNCTION_LABELS = {"out_up": "外顶", "in_up": "内顶", "in_down": "内底", "out_down": "外底"}

XN_UPDOWN_PARAM_KEYS = {
    1: [
        "out_front_x_offset", "out_after_x_offset", "in_front_x_offset", "in_after_x_offset", "x_pos_speed", "x_recip_speed",
        "out_up_y_offset", "out_down_y_offset", "in_up_y_offset", "in_down_y_offset", "y_pos_speed",
        "out_z_front_offset", "out_z_after_offset", "z_zeroing_speed",
        "search_front_z_offset", "search_after_z_offset",
    ],
    2: [
        "out_front_x_offset", "out_after_x_offset", "in_front_x_offset", "in_after_x_offset", "x_pos_speed", "x_recip_speed",
        "out_up_y_offset", "out_down_y_offset", "in_up_y_offset", "in_down_y_offset", "y_pos_speed",
        "out_z_front_offset", "out_z_after_offset", "in_z_front_offset", "in_z_after_offset", "z_back_speed", "z_zeroing_speed",
    ],
    3: [
        "out_front_x_offset", "out_after_x_offset", "in_front_x_offset", "in_after_x_offset", "x_pos_speed", "x_recip_speed",
        "out_up_y_offset", "out_down_y_offset", "in_up_y_offset", "in_down_y_offset", "y_pos_speed",
        "out_z_front_offset", "out_z_after_offset", "in_z_front_offset", "in_z_after_offset", "z_back_speed", "z_zeroing_speed",
        "search_front_z_offset", "search_after_z_offset",
    ],
}

XY_SERVO_PARAM_KEYS = [
    "out_z_front_offset", "out_z_after_offset", "out_front_x_offset", "x_pos_speed", "out_up_y_offset", "out_down_y_offset", "y_recip_speed", "y_pos_speed",
]


STRATEGY_MODE = {"frame_by_frame": 1, "complete_workpiece": 2, "continuous_bidirectional": 3}


def parameter_order(sn: int, config: dict, strategy_name: str, *, flat: bool = False) -> list[tuple[str, str]]:
    machine_type = config.get("type", "")
    mode = STRATEGY_MODE.get(strategy_name)
    if flat:
        keys = XN_SIDE_PARAM_KEYS["2.flat"] if machine_type == "xn_side" and mode == 2 else ()
    elif machine_type == "xn_side":
        keys = XN_SIDE_PARAM_KEYS.get(mode, ())
    elif machine_type == "xn_updown":
        keys = XN_UPDOWN_PARAM_KEYS.get(mode, ()) if mode is not None else ()
    else:
        keys = {"in_rotate": IN_ROTATE_PARAM_KEYS, "H2D_XYservo": XY_SERVO_PARAM_KEYS}.get(machine_type, ())
    return [(key, PARAM_LABELS[key]) for key in keys]
