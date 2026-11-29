import numpy as np

from caesar.core.clsTrajectoryCalculation import (
    WellTrajectory,
    deg2rad,
    target_reached,
)


def _compute_delta_md(method, align, last_data, values, target):
    inc_rad = deg2rad(last_data["inclination"])
    cos_inc, sin_inc = np.cos(inc_rad), np.sin(inc_rad)

    if align:
        if method == "tvd":
            return (target["tvd"] - last_data["verticalDepth"]) / cos_inc
        dist = target["ns"] * cos_inc + target["ew"] * sin_inc
        return (dist - last_data["displacement"]) / sin_inc

    if method == "md":
        return values["extension"]
    if method == "tvd":
        return (values["tvd"] - last_data["verticalDepth"]) / cos_inc
    return (values["displacement"] - last_data["displacement"]) / sin_inc


def calculate_hold(params):
    method = params["method"]
    last_data = params["last_data"]
    values = params["values"]
    target = params.get("target", {})
    align = params.get("align_on_target", False)

    inc, azi, last_md = last_data["inclination"], last_data["azimuth"], last_data["depth"]
    delta_md = _compute_delta_md(method, align, last_data, values, target)
    md_final = last_md + delta_md

    well = WellTrajectory([last_md, md_final], [inc, inc], [azi, azi])
    well.tvd += last_data["verticalDepth"]
    well.north += last_data["ns"]
    well.east += last_data["ew"]
    well.vs += last_data["displacement"]

    point = {
        "depth": md_final,
        "extension": delta_md,
        "inclination": inc,
        "azimuth": azi,
        "verticalDepth": well.tvd[1],
        "ns": well.north[1],
        "ew": well.east[1],
        "dls": well.dls[1],
        "displacement": well.vs[1],
        "toolface": well.toolface[1],
        "build": well.build[1],
        "turn": well.turn[1],
        "sectionType": f"Hold {method}",
        "target": "",
    }
    if align and target_reached(point, target):
        point["target"] = target.get("name", "")
        print(point["target"])
    return [point]
