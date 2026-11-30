import pytest

from caesar.methods.hold import calculate_hold
from caesar.methods.nudge import calculate_trajectory as calculate_nudge
from caesar.methods.dogleg_tf import calculate_trajectory as calculate_dogleg_toolface


START = {
    "depth": 1000.0,
    "inclination": 0.0,
    "azimuth": 0.0,
    "verticalDepth": 1000.0,
    "ns": 0.0,
    "ew": 0.0,
    "displacement": 0.0,
}


def test_hold_extends_current_tangent():
    points = calculate_hold(START, 1100.0)
    assert len(points) == 2
    assert points[0]["depth"] == 1000.0
    assert points[-1]["depth"] == 1100.0
    assert points[-1]["verticalDepth"] == pytest.approx(1100.0)
    assert points[-1]["ns"] == pytest.approx(0.0)
    assert points[-1]["ew"] == pytest.approx(0.0)
    assert points[-1]["dls"] == pytest.approx(0.0)


def test_nudge_md_inc_azi_builds_segment():
    points = calculate_nudge({
        "last_data": START,
        "method": "MdIncAzi",
        "constraints": {"final_md": 1100.0, "final_inc": 10.0, "final_azi": 90.0},
    })
    endpoint = points[-1]
    assert endpoint["depth"] == 1100.0
    assert endpoint["inclination"] == 10.0
    assert endpoint["azimuth"] == 90.0
    assert endpoint["ew"] > 0.0
    assert endpoint["verticalDepth"] < 1100.0


def test_nudge_rejects_unported_modes_explicitly():
    with pytest.raises(NotImplementedError):
        calculate_nudge({
            "last_data": START,
            "method": "curve",
            "constraints": {},
        })


def test_dogleg_toolface_builds_expected_vertical_build():
    points = calculate_dogleg_toolface({
        "last_data": START,
        "values": {"tool_face": 90.0, "dls": 3.0, "extension": 30.0},
    })
    endpoint = points[-1]
    assert endpoint["depth"] == 1030.0
    assert endpoint["inclination"] == pytest.approx(3.0, abs=1e-8)
    assert endpoint["azimuth"] == pytest.approx(90.0, abs=1e-8)
    assert endpoint["dls"] == pytest.approx(3.0, abs=1e-7)


def test_hold_rejects_non_increasing_md():
    with pytest.raises(ValueError):
        calculate_hold(START, 1000.0)


def test_hold_solver_projects_target_onto_current_tangent():
    from caesar.methods.hold import solve

    target = {"tvd": 1200.0, "ns": 0.0, "ew": 0.0}
    points = solve(START, target)
    assert points[-1]["depth"] == pytest.approx(1200.0)
    assert points[-1]["verticalDepth"] == pytest.approx(target["tvd"])


def test_hold_solver_rejects_target_off_tangent_by_projection():
    from caesar.methods.hold import solve

    target = {"tvd": 1200.0, "ns": 20.0, "ew": 0.0}
    points = solve(START, target)
    # The candidate is projected onto the tangent; the planner's positional
    # evaluator is responsible for rejecting the 20 m cross-track miss.
    assert points[-1]["ns"] == pytest.approx(0.0)
    assert points[-1]["verticalDepth"] == pytest.approx(1200.0)


def test_hold_integrates_with_multi_target_planner():
    from caesar.methods.hold import solve
    from caesar.planner.models import PlanningConstraints
    from caesar.planner.multi_target import MultiTargetPlanner, Target

    planner = MultiTargetPlanner(PlanningConstraints(max_dls=1.0))
    result = planner.plan(
        START,
        [Target(name="T1", tvd=1200.0, ns=0.0, ew=0.0)],
        {"Hold": solve},
    )
    assert result["best"].points[-1]["verticalDepth"] == pytest.approx(1200.0)
    assert result["best"].methods == ("Hold",)



def test_dogleg_toolface_preserves_full_precision_in_survey_points():
    start = {
        "depth": 1000.0,
        "inclination": 10.123456,
        "azimuth": 20.654321,
        "verticalDepth": 900.0,
        "ns": 100.0,
        "ew": -50.0,
        "displacement": 0.0,
    }
    extension = 37.123456
    points = calculate_dogleg_toolface({
        "method": "md",
        "last_data": start,
        "target": {"tvd": -1e6, "ns": -1e6, "ew": -1e6},
        "values": {
            "tool_face": 33.333333,
            "dls": 2.345678,
            "extension": extension,
        },
    })
    endpoint = points[-1]
    assert endpoint["depth"] == pytest.approx(start["depth"] + extension, abs=1e-12)
    assert endpoint["extension"] == pytest.approx(extension, abs=1e-12)
    assert endpoint["inclination"] != round(endpoint["inclination"], 2)
    assert endpoint["azimuth"] != round(endpoint["azimuth"], 2)


def test_nudge_solver_preserves_dls_and_endpoint_precision():
    import numpy as np

    from caesar.core.clsTrajectoryCalculation import WellTrajectory
    from caesar.methods.nudge import solve_align_to_target

    start = {
        "depth": 1000.0,
        "inclination": 10.123456,
        "azimuth": 20.654321,
        "verticalDepth": 900.0,
        "ns": 100.0,
        "ew": -50.0,
        "displacement": 0.0,
    }
    final_inc = 24.567891
    final_azi = 81.234567
    dls = 3.123456
    dogleg = np.degrees(np.arccos(
        np.clip(
            np.cos(np.radians(start["inclination"])) * np.cos(np.radians(final_inc))
            + np.sin(np.radians(start["inclination"])) * np.sin(np.radians(final_inc))
            * np.cos(np.radians(final_azi - start["azimuth"])),
            -1.0, 1.0,
        )
    ))
    curve_md = dogleg * 30.0 / dls
    survey = WellTrajectory(
        [0.0, curve_md, curve_md + 150.0],
        [start["inclination"], final_inc, final_inc],
        [start["azimuth"], final_azi, final_azi],
    )
    target = {
        "tvd": start["verticalDepth"] + float(survey.tvd[-1]),
        "ns": start["ns"] + float(survey.north[-1]),
        "ew": start["ew"] + float(survey.east[-1]),
        "name": "T1",
    }

    result = solve_align_to_target(
        start, target, {"final_inc": final_inc, "dls": dls}
    )

    assert result["success"]
    assert result["dls"] == pytest.approx(dls, abs=1e-12)
    assert result["final_md"] == pytest.approx(start["depth"] + curve_md, abs=1e-3)
    assert result["final_azi"] == pytest.approx(final_azi, abs=1e-3)
