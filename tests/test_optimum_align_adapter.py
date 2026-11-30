import pytest

from caesar.methods import optimum_align


def test_optimum_align_adapter_uses_next_target_direction(monkeypatch):
    start = {
        "depth": 1000.0, "inclination": 10.0, "azimuth": 20.0,
        "verticalDepth": 900.0, "ns": 0.0, "ew": 0.0,
    }
    target = {"name": "T1", "tvd": 1200.0, "ns": 100.0, "ew": 0.0}
    following = {"name": "T2", "tvd": 1500.0, "ns": 250.0, "ew": 50.0}
    captured = {}

    def fake_calculate(params, progress):
        captured.update(params)
        return [{"depth": 1400.0, "inclination": 1.0, "azimuth": 2.0}]

    monkeypatch.setattr(optimum_align, "calculate_optimum_align", fake_calculate)
    result = optimum_align.solve_optimum_align(
        start, target, following, dogleg1=2.0, dogleg2=2.0
    )

    plan = captured["plan"]
    assert plan["inclination"] == pytest.approx(27.7913, abs=0.001)
    assert plan["azimuth"] == pytest.approx(18.435, abs=0.01)
    assert result[0] == start
    assert result[1]["depth"] == 1400.0


def test_final_target_requires_explicit_orientation():
    start = {
        "depth": 1000.0, "inclination": 10.0, "azimuth": 20.0,
        "verticalDepth": 900.0, "ns": 0.0, "ew": 0.0,
    }
    with pytest.raises(ValueError, match="último alvo"):
        optimum_align.solve_optimum_align(
            start, {"name": "Tfinal", "tvd": 1200, "ns": 100, "ew": 0},
            dogleg1=2, dogleg2=2
        )



def test_optimum_align_keeps_input_dls_fixed(monkeypatch):
    calls = []

    def fake_solve(theta0, phi0, theta_f, phi_f, dls1, dls2,
                   trig_consts, x0, delta_tvd, delta_n, delta_e):
        calls.append((dls1, dls2))
        return (1e-7, 40.0, 25.0, 120.0, dls1, dls2, x0)

    monkeypatch.setattr(optimum_align, "_solve_with_dls", fake_solve)
    monkeypatch.setattr(optimum_align, "arc_lengths", lambda *args: (80.0, 90.0))

    result = optimum_align.solve_curve_hold_curve_with_dls_relax(
        10.0, 20.0, 30.0, 40.0, 2.5, 3.0, 500.0, 100.0, 50.0
    )

    assert result[3:] == (2.5, 3.0)
    assert calls
    assert all(pair == (2.5, 3.0) for pair in calls)


def test_optimum_align_rejects_unclosed_fixed_dls(monkeypatch):
    def fake_solve(theta0, phi0, theta_f, phi_f, dls1, dls2,
                   trig_consts, x0, delta_tvd, delta_n, delta_e):
        return (0.01, 40.0, 25.0, 120.0, dls1, dls2, x0)

    monkeypatch.setattr(optimum_align, "_solve_with_dls", fake_solve)

    with pytest.raises(RuntimeError, match="DLS não foram alterados"):
        optimum_align.solve_curve_hold_curve_with_dls_relax(
            10.0, 20.0, 30.0, 40.0, 2.5, 3.0, 500.0, 100.0, 50.0
        )
