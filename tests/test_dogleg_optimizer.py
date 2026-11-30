from types import SimpleNamespace

import numpy as np
import pytest

from caesar.methods import dogleg_tf


START = {
    "depth": 1000.0,
    "inclination": 5.0,
    "azimuth": 20.0,
    "verticalDepth": 900.0,
    "ns": 10.0,
    "ew": 20.0,
    "displacement": 0.0,
}

TARGET = {"tvd": 1200.0, "ns": 100.0, "ew": 80.0}


def test_curve_uses_strict_least_squares_settings_and_position_tolerance(monkeypatch):
    captured = {}

    def fake_least_squares(fun, **kwargs):
        captured.update(kwargs)
        return SimpleNamespace(
            success=True,
            x=np.array([0.2, 0.3, 100.0]),
            fun=np.array([5e-5, -2e-5, 1e-5]),
        )

    monkeypatch.setattr(dogleg_tf, "least_squares", fake_least_squares)

    result = dogleg_tf.solve_curve(START, TARGET)

    assert len(result) == 3
    assert captured["ftol"] == 1e-12
    assert captured["xtol"] == 1e-12
    assert captured["gtol"] == 1e-12
    assert captured["max_nfev"] == 3000


def test_curve_rejects_solution_outside_position_tolerance(monkeypatch):
    def fake_least_squares(fun, **kwargs):
        return SimpleNamespace(
            success=True,
            x=np.array([0.2, 0.3, 100.0]),
            fun=np.array([1.1e-4, 0.0, 0.0]),
        )

    monkeypatch.setattr(dogleg_tf, "least_squares", fake_least_squares)

    with pytest.raises(RuntimeError, match="não fechou o alvo"):
        dogleg_tf.solve_curve(START, TARGET)


def test_curve_hold_uses_strict_least_squares_settings(monkeypatch):
    captured = {}

    def fake_least_squares(fun, **kwargs):
        captured.update(kwargs)
        return SimpleNamespace(
            success=True,
            x=np.array([0.2, 0.3, 100.0]),
            fun=np.array([5e-5, -2e-5, 1e-5]),
        )

    monkeypatch.setattr(dogleg_tf, "least_squares", fake_least_squares)

    result = dogleg_tf.solve_curve_hold(START, 3.0, TARGET)

    assert len(result) == 4
    assert captured["ftol"] == 1e-12
    assert captured["xtol"] == 1e-12
    assert captured["gtol"] == 1e-12
    assert captured["max_nfev"] == 3000
