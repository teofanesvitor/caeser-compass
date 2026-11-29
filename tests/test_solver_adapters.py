import pytest

from caesar.planner.models import PlanningConstraints
from caesar.planner import solver_adapters as adapters


def start():
    return {"depth": 1000.0, "verticalDepth": 900.0, "ns": 0.0, "ew": 0.0,
            "inclination": 10.0, "azimuth": 20.0}


def target():
    return {"name": "T1", "tvd": 1200.0, "ns": 100.0, "ew": 0.0}


def following():
    return {"name": "T2", "tvd": 1500.0, "ns": 250.0, "ew": 50.0}


def test_optimum_align_adapter_builds_current_method_payload(monkeypatch):
    captured = {}
    def fake(params):
        captured.update(params)
        return [{"depth": 1400.0}]
    monkeypatch.setattr(adapters, "calculate_optimum_align", fake)

    solver = adapters.optimum_align_solver(
        dogleg1=2.0, dogleg2=3.0, project_back=[{"method": "extension"}]
    )
    result = solver(start(), target(), following())

    assert result[0]["depth"] == 1000.0
    assert captured["last_data"]["depth"] == 1000.0
    assert captured["plan"]["dogleg1"] == 2.0
    assert captured["plan"]["dogleg2"] == 3.0
    assert captured["plan"]["project_back"] == [{"method": "extension"}]
    assert captured["plan"]["inclination"] == pytest.approx(27.7913, abs=0.001)
    assert captured["plan"]["azimuth"] == pytest.approx(18.435, abs=0.01)


def test_slant_adapter_sweeps_hold_lengths_and_selects_shortest(monkeypatch):
    calls = []
    def fake(params):
        hold = params["values"]["hold_len"]
        calls.append(hold)
        return [{
            "depth": 1300.0 - hold, "verticalDepth": 1200.0,
            "ns": 100.0, "ew": 0.0, "dls": 2.0,
        }]
    monkeypatch.setattr(adapters, "calculate_slant", fake)
    solver = adapters.slant_solver(
        method_flags={"kop": True, "dls": False, "inclination": False, "hold_len": False},
        values={"kop": 120.0}, hold_lengths=[50.0, 75.0],
        constraints=PlanningConstraints(max_dls=3.0),
    )
    result = solver(start(), target(), None)
    assert calls == [50.0, 75.0]
    assert result[-1]["depth"] == 1225.0


def test_slant_rejects_multiple_known_parameters():
    with pytest.raises(ValueError, match="exatamente um parâmetro"):
        adapters.slant_solver(
            method_flags={"kop": True, "dls": True, "inclination": False, "hold_len": False},
            values={"kop": 120.0, "dls": 2.0}, hold_lengths=[50.0],
            constraints=PlanningConstraints(max_dls=3.0),
        )


def test_nudge_adapter_uses_next_target_direction(monkeypatch):
    captured = {}
    def fake(params):
        captured.update(params)
        return [{"depth": 1300.0}]
    monkeypatch.setattr(adapters, "calculate_nudge", fake)
    solver = adapters.nudge_solver(dls=2.5)
    solver(start(), target(), following())

    assert captured["constraints"]["final_inc"] == pytest.approx(27.7913, abs=0.001)
    assert captured["constraints"]["final_azi"] == pytest.approx(18.435, abs=0.01)
    assert captured["constraints"]["dls"] == 2.5


def test_dogleg_toolface_adapter_binds_current_method_payload(monkeypatch):
    captured = {}
    def fake(params):
        captured.update(params)
        return [{"depth": 1030.0}]
    monkeypatch.setattr(adapters, "calculate_dogleg", fake)
    solver = adapters.dogleg_toolface_solver(tool_face=90, dls=3, extension=30)
    result = solver(start(), target(), None)
    assert result[-1]["depth"] == 1030.0
    assert captured["values"] == {"tool_face": 90.0, "dls": 3.0, "extension": 30.0}


def test_dogleg_curve_hold_adapter_binds_current_method_payload(monkeypatch):
    captured = {}
    def fake(params):
        captured.update(params)
        return [{"depth": 1200.0}]
    monkeypatch.setattr(adapters, "calculate_dogleg", fake)
    solver = adapters.dogleg_curve_hold_solver(dls=2.5, position_tolerance=0.01)
    solver(start(), target(), None)
    assert captured["method"] == "curve-hold"
    assert captured["values"] == {"dls": 2.5, "position_tolerance": 0.01}
