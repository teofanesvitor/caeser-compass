"""Regression tests for historical method-run reconstruction."""
from tools.historical_validation.validate_trajectory_history import method_runs


def station(source_row, method, status, *, md, dls=None, target="", inc=0, azi=0):
    return {
        "source_row": source_row,
        "method": method,
        "method_status": status,
        "section_raw": "OPT AL DLS" if status == "EXPLICIT" else "(ditto)",
        "md": md,
        "tvd": md,
        "ns": -float(source_row),
        "ew": -float(source_row) / 2,
        "inc": inc,
        "azi": azi,
        "dls": dls,
        "target": target,
    }


def test_repeated_optimum_align_labels_start_independent_runs_with_equal_dls():
    stations = [
        station(88, "PROJECT_BACK_TVD", "EXPLICIT", md=3215.05,
                target="P4-16_v8_Alvo2", inc=77, azi=190),
        station(89, "OPTIMUM_ALIGN", "EXPLICIT", md=3345.44, dls=3,
                inc=83.47, azi=178.5),
        station(90, "OPTIMUM_ALIGN", "INHERITED", md=3538.82, dls=0,
                inc=83.47, azi=178.5),
        station(91, "OPTIMUM_ALIGN", "INHERITED", md=3707.09, dls=3,
                target="P4-16_v8_Alvo3", inc=89.41, azi=162.72),
        station(92, "OPTIMUM_ALIGN", "EXPLICIT", md=3707.18, dls=3,
                inc=89.41, azi=162.72),
        station(93, "OPTIMUM_ALIGN", "INHERITED", md=4089.25, dls=0,
                inc=89.41, azi=162.72),
        station(94, "OPTIMUM_ALIGN", "INHERITED", md=4097.73, dls=3,
                target="P4-16_v8_Alvo4", inc=90, azi=163.32),
    ]

    runs = method_runs(stations)
    assert len(runs) == 3  # Project Back + two distinct Optimum Align calls.

    first, second = runs[1:]
    assert first["source_rows"] == [89, 90, 91]
    assert second["source_rows"] == [92, 93, 94]

    assert first["parameters"]["curve_dls"] == [3, 3]
    assert second["parameters"]["curve_dls"] == [3, 3]
    assert first["parameters"]["two_curve_dls_identified"] is True
    assert second["parameters"]["two_curve_dls_identified"] is True

    # Every execution starts from the immediately preceding physical station.
    assert first["start_point"]["source_row"] == 88
    assert first["start_point"]["md"] == 3215.05
    assert second["start_point"]["source_row"] == 91
    assert second["start_point"]["md"] == 3707.09

    assert first["output_point"]["target"] == "P4-16_v8_Alvo3"
    assert first["output_point"]["inc"] == 89.41
    assert first["output_point"]["azi"] == 162.72
    assert second["output_point"]["target"] == "P4-16_v8_Alvo4"
    assert second["output_point"]["inc"] == 90
    assert second["output_point"]["azi"] == 163.32
