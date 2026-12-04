# -*- coding: utf-8 -*-
"""本地电机预设方案：保存并在常用电机（如 朗宇 5210 / 风机）之间一键切换."""
from copy import deepcopy

DEFAULT_MOTOR_PRESETS = {
    "风机": {
        "pole_pairs": 2.0,
        "phase_r": 0.0975,
        "phase_l_uh": 33.0,
        "flux_mwb": 2.744,
        "vel_lim": 400.0,
        "clim": 8.5,
        "phase_oc": 14.0,
        "ibus_oc": 12.0,
        "curbw": 600.0,
        "vel_kp": 0.20,
        "vel_ki": 3.0,
        "vel_ramp": 300.0,
        "cur_ramp": 200.0,
        "pos_kp": 5.0,
        "uv": 18.0,
        "ov": 28.0,
        "param_mode": 1,
        "use_if": True,
        "if_current": "1.5",
    },
    "朗宇 5210": {
        "pole_pairs": 14.0,
        "phase_r": 0.0192,
        "phase_l_uh": 5.74,
        "flux_mwb": 0.664,
        "vel_lim": 40.0,
        "clim": 8.0,
        "phase_oc": 12.0,
        "ibus_oc": 12.0,
        "curbw": 300.0,
        "vel_kp": 0.66,
        "vel_ki": 20.8,
        "vel_ramp": 50.0,
        "cur_ramp": 200.0,
        "pos_kp": 5.0,
        "uv": 18.0,
        "ov": 28.0,
        "param_mode": 1,
        "use_if": True,
        "if_current": "5.0",
    },
}


def merge_presets(saved):
    """把内置预设与 scope_cfg.json 中保存的方案合并，保留用户修改和自定义方案."""
    presets = deepcopy(DEFAULT_MOTOR_PRESETS)
    if not isinstance(saved, dict):
        return presets
    for name, data in saved.items():
        if not isinstance(name, str) or not name.strip() or not isinstance(data, dict):
            continue
        base = deepcopy(presets.get(name, DEFAULT_MOTOR_PRESETS["风机"]))
        for k, v in data.items():
            if k in base:
                base[k] = v
        presets[name.strip()] = base
    return presets
