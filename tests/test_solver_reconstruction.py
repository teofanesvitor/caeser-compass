import numpy as np
import pytest

from caesar.core.clsTrajectoryCalculation import WellTrajectory
from caesar.methods.dogleg_tf import calculate_trajectory as calculate_dogleg
from caesar.methods.optimum_align import calculate_optimum_align


POSITION_TOL = 1e-3  # 1 mm; solver and reconstructed trajectory must agree
START = {
    "depth": 1000.0,
    "inclination": 10.0,
    "azimuth": 20.0,
    "verticalDepth": 900.0,
    "ns": 100.0,
    "ew": -50.0,
    "displacement": 0.0,
}


def _target_from_survey(md, inc, azi, name="T1"):
    survey = WellTrajectory(md, inc, azi)
    return {
        "name": name,
        "tvd": START["verticalDepth"] + float(survey.tvd[-1]),
        "ns": START["ns"] + float(survey.north[-1]),
        "ew": START["ew"] + float(survey.east[-1]),
    }


def _assert_target_fit(point, target):
    errors = {
        "TVD": abs(point["verticalDepth"] - target["tvd"]),
        "NS": abs(point["ns"] - target["ns"]),
        "EW": abs(point["ew"] - target["ew"]),
    }
    assert max(errors.values()) <= POSITION_TOL, errors


def test_dogleg_curve_solver_solution_reconstructs_with_minimum_curvature():
    target = _target_from_survey(
        [0.0, 320.0], [START["inclination"], 42.0],
        [START["azimuth"], 65.0],
    )
    points = calculate_dogleg({
        "method": "curve",
        "last_data": START,
        "target": target,
        "values": {},
    })
    _assert_target_fit(points[-1], target)


def test_dogleg_curve_hold_solver_solution_reconstructs_with_minimum_curvature():
    target = _target_from_survey(
        [0.0, 200.0, 500.0],
        [START["inclination"], 30.0, 30.0],
        [START["azimuth"], 90.0, 90.0],
    )
    points = calculate_dogleg({
        "method": "curve-hold",
        "last_data": START,
        "target": target,
        "values": {"dls": 3.0},
    })
    _assert_target_fit(points[-1], target)


def test_optimum_align_solver_solution_reconstructs_with_minimum_curvature():
    target = _target_from_survey(
        [0.0, 273.4019694135, 523.4019694135, 891.9155922010],
        [START["inclination"], 35.0, 35.0, 60.0],
        [START["azimuth"], 55.0, 55.0, 80.0],
    )
    points = calculate_optimum_align({
        "last_data": START,
        "plan": {
            "target": target,
            "inclination": 60.0,
            "azimuth": 80.0,
            "dogleg1": 3.0,
            "dogleg2": 2.5,
        },
    })
    _assert_target_fit(points[-1], target)
