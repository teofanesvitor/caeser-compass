from math import atan2, cos, hypot, isfinite, sin
import json

import numpy as np
from scipy.optimize import brentq, least_squares

from caesar.core.clsTrajectoryCalculation import (
    WellTrajectory,
    deg2rad,
    rad2deg,
    normalize_angle_deg,
    target_reached,
)

MIN_LEN = 50.0
KOP_FACTOR = 0.3
MAX_INC = 90.0
MAX_DLS = 30.0
BIG = 1e8
ABS_TOL = 1e-6
SINGULAR_TOL = 1e-9
INC_SCAN_POINTS = 361  # passo de 0.25 grau na varredura de inclinacao


def _require_keys(data, required, label):
    missing = [key for key in required if key not in data]
    if missing:
        raise KeyError(f"{label} sem campos obrigatorios: {', '.join(missing)}")


def _validate_numeric(value, label, min_value=None, max_value=None, allow_zero=True):
    if value is None or not isfinite(value):
        raise ValueError(f"{label} deve ser numerico e finito.")
    if min_value is not None:
        if allow_zero and value < min_value:
            raise ValueError(f"{label} deve ser >= {min_value}.")
        if not allow_zero and value <= min_value:
            raise ValueError(f"{label} deve ser > {min_value}.")
    if max_value is not None and value > max_value:
        raise ValueError(f"{label} deve ser <= {max_value}.")


def _validate_solved(name, value):
    if name == "r1":
        _validate_numeric(value, "R1 resolvido", min_value=30.0 / deg2rad(MAX_DLS), allow_zero=False)
    else:
        _validate_numeric(value, f"{name} resolvido", min_value=0.0)


def _build_target(last_data, target_raw):
    delta_ns = target_raw["ns"] - last_data["ns"]
    delta_ew = target_raw["ew"] - last_data["ew"]
    return {
        "tvd": target_raw["tvd"] - last_data["verticalDepth"],
        "departure": hypot(delta_ns, delta_ew),
        "delta_ns": delta_ns,
        "delta_ew": delta_ew,
    }


def _initial_guess(target, known):
    inc0 = min(max(known.get("inclination") or rad2deg(atan2(target["departure"], target["tvd"])), 0.0), MAX_INC)

    dls0 = known.get("dls") or 1.0
    _validate_numeric(dls0, "DLS inicial", min_value=0.0, max_value=MAX_DLS, allow_zero=False)

    r10 = 30.0 / deg2rad(dls0)
    inc0_rad = deg2rad(inc0)
    cos_inc0 = max(cos(inc0_rad), ABS_TOL)
    hold0 = max(MIN_LEN, (target["tvd"] - r10 * sin(inc0_rad) * 1.5) / cos_inc0)
    kop0 = max(MIN_LEN, KOP_FACTOR * max(target["tvd"], 0.0))

    return {"kop": kop0, "inc": inc0, "hold": hold0, "r1": r10}


def _resolve_parameters(last_data, flags, known, guesses):
    fixed = {}
    free = {}
    section_parts = ["Slant"]

    if sum(bool(value) for value in flags.values()) != 2:
        raise ValueError(
            "O metodo slant precisa de exatamente 2 parametros conhecidos entre: "
            "kop, dls, inclination e hold_len."
        )
    for key in ("kop", "dls", "inclination", "hold_len"):
        if key not in flags:
            raise KeyError(f"Campo de metodo ausente: {key}")

    if flags["kop"]:
        _validate_numeric(known.get("kop"), "KOP", min_value=last_data["depth"], allow_zero=False)
        fixed["kop"] = known["kop"] - last_data["depth"]
        section_parts.append("KOP")
    else:
        free["kop"] = guesses["kop"]

    if flags["inclination"]:
        _validate_numeric(known.get("inclination"), "Inclination", min_value=0.0, max_value=MAX_INC)
        fixed["inc"] = known["inclination"]
        section_parts.append("INC")
    else:
        free["inc"] = guesses["inc"]

    if flags["hold_len"]:
        _validate_numeric(known.get("hold_len"), "Hold length", min_value=0.0)
        fixed["hold"] = known["hold_len"]
        section_parts.append("HOLD LEN")
    else:
        free["hold"] = guesses["hold"]

    if flags["dls"]:
        _validate_numeric(known.get("dls"), "DLS", min_value=0.0, max_value=MAX_DLS, allow_zero=False)
        fixed["r1"] = 30.0 / deg2rad(known["dls"])
        section_parts.append("DLS")
    else:
        free["r1"] = guesses["r1"]

    return fixed, free, " ".join(section_parts)


def _linear_coeffs(inc_rad):
    s, c = sin(inc_rad), cos(inc_rad)
    return {"kop": (1.0, 0.0), "hold": (c, s), "r1": (s, 1.0 - c)}  # (coef TVD, coef afastamento)


def _solve_linear(inc_deg, fixed_others, free_names, target):
    """Com a inclinacao conhecida, as equacoes de fechamento (TVD e
    afastamento) sao lineares nos parametros restantes -> algebra direta."""
    coeff = _linear_coeffs(deg2rad(inc_deg))
    rhs = np.array([target["tvd"], target["departure"]], dtype=float)
    for name, value in fixed_others.items():
        rhs -= np.array(coeff[name]) * value

    matrix = np.array([[coeff[n][0] for n in free_names], [coeff[n][1] for n in free_names]])
    if abs(np.linalg.det(matrix)) < SINGULAR_TOL:
        raise RuntimeError(
            "Sistema singular: com essa combinacao de parametros conhecidos e "
            f"inclinacao={inc_deg:.4f} graus a geometria nao fica determinada."
        )

    result = dict(zip(free_names, np.linalg.solve(matrix, rhs)))
    for name, value in result.items():
        _validate_solved(name, value)
    return result


def _partner_value_and_residual(inc_deg, fixed, partner, target):
    """Isola `partner` (kop, hold ou r1) de uma equacao e calcula o residuo
    da outra -- reduz o sistema 2D a uma funcao escalar de inc."""
    s, c = sin(deg2rad(inc_deg)), cos(deg2rad(inc_deg))
    kop, hold, r1 = fixed.get("kop"), fixed.get("hold"), fixed.get("r1")

    if partner == "kop":
        value = target["tvd"] - r1 * s - hold * c
        residual = r1 * (1.0 - c) + hold * s - target["departure"]
    elif partner == "hold":
        if abs(c) < SINGULAR_TOL:
            return None, None
        value = (target["tvd"] - kop - r1 * s) / c
        residual = r1 * (1.0 - c) + value * s - target["departure"]
    elif partner == "r1":
        if abs(1.0 - c) < SINGULAR_TOL:
            return None, None
        value = (target["departure"] - hold * s) / (1.0 - c)
        residual = kop + value * s + hold * c - target["tvd"]
    else:
        raise ValueError(f"Parametro parceiro invalido: {partner}")

    return value, residual


def _solve_nonlinear_with_inc(fixed, partner, target):
    """Inc e a unica variavel nao-linear: varre o intervalo valido atras de
    uma troca de sinal e refina a raiz com brentq; None -> usar fallback."""
    grid = np.linspace(1e-6, MAX_INC - 1e-6, INC_SCAN_POINTS)
    residuals = [_partner_value_and_residual(inc, fixed, partner, target)[1] for inc in grid]

    bracket = next(
        (
            (grid[i], grid[i + 1])
            for i in range(len(grid) - 1)
            if None not in (residuals[i], residuals[i + 1]) and residuals[i] * residuals[i + 1] <= 0.0
        ),
        None,
    )
    if bracket is None:
        return None

    inc_sol = brentq(
        lambda inc: _partner_value_and_residual(inc, fixed, partner, target)[1], *bracket, xtol=1e-10
    )
    partner_val, _ = _partner_value_and_residual(inc_sol, fixed, partner, target)

    _validate_numeric(inc_sol, "Inclinacao resolvida", min_value=0.0, max_value=MAX_INC)
    _validate_solved(partner, partner_val)
    return {"inc": inc_sol, partner: partner_val}


def _residuals(values, fixed, idx, target):
    """Usado apenas pelo fallback iterativo (least_squares)."""
    kop = fixed["kop"] if "kop" in fixed else values[idx["kop"]]
    inc = fixed["inc"] if "inc" in fixed else values[idx["inc"]]
    hold = fixed["hold"] if "hold" in fixed else values[idx["hold"]]
    r1 = fixed["r1"] if "r1" in fixed else values[idx["r1"]]

    if r1 <= 0 or inc < 0 or inc > MAX_INC or hold < 0 or kop < 0:
        return [BIG, BIG]

    inc_rad = deg2rad(inc)
    return [
        kop + r1 * sin(inc_rad) + hold * cos(inc_rad) - target["tvd"],
        r1 * (1 - cos(inc_rad)) + hold * sin(inc_rad) - target["departure"],
    ]


def _solve_geometry_fallback(fixed, free, target):
    """Solver iterativo original -- usado somente se a reducao analitica
    acima nao encontrar solucao (casos de borda)."""
    idx = {name: position for position, name in enumerate(free)}
    x0 = np.array([free[name] for name in free], dtype=float)
    lower_bounds, upper_bounds = zip(
        *(
            (0.0, MAX_INC)
            if name == "inc"
            else (30.0 / deg2rad(MAX_DLS), np.inf) if name == "r1" else (0.0, np.inf)
            for name in free
        )
    )

    result = least_squares(
        lambda values: _residuals(values, fixed, idx, target),
        x0,
        bounds=(np.array(lower_bounds), np.array(upper_bounds)),
        xtol=1e-10,
        ftol=1e-10,
        gtol=1e-10,
    )
    if not result.success:
        raise RuntimeError(f"Solver nao convergiu: {result.message}")

    residual = _residuals(result.x, fixed, idx, target)
    if max(abs(value) for value in residual) > 1e-3:
        raise RuntimeError(
            "Solver convergiu para uma solucao numerica, mas nao fechou a geometria "
            f"(residuos={residual})."
        )

    return {name: result.x[idx[name]] for name in free}


def _solve_geometry(fixed, free, target):
    free_names = list(free.keys())

    if "inc" not in free_names:
        fixed_others = {name: value for name, value in fixed.items() if name != "inc"}
        solved_free = _solve_linear(fixed["inc"], fixed_others, free_names, target)
    else:
        partner = next(name for name in free_names if name != "inc")
        solved_free = _solve_nonlinear_with_inc(fixed, partner, target) or _solve_geometry_fallback(
            fixed, free, target
        )

    return {name: fixed.get(name, solved_free.get(name)) for name in ("kop", "inc", "hold", "r1")}


def _build_results(last_data, target_raw, section_type, md, azimuth):
    incs = [last_data["inclination"], last_data["inclination"], md["inc"], md["inc"]]
    azis = [last_data["azimuth"], last_data["azimuth"], azimuth, azimuth]
    measured_depths = [
        last_data["depth"],
        last_data["depth"] + md["kop"],
        last_data["depth"] + md["kop"] + md["build_len"],
        last_data["depth"] + md["kop"] + md["build_len"] + md["hold"],
    ]

    survey = WellTrajectory(measured_depths, incs, azis).results()
    results = []

    for index in range(1, len(measured_depths)):
        extension = measured_depths[index] - measured_depths[index - 1]
        if extension == 0:
            continue

        point = {
            "depth": survey["MD"][index],
            "extension": extension,
            "inclination": survey["Inclination"][index],
            "azimuth": survey["Azimuth"][index],
            "verticalDepth": survey["TVD"][index] + last_data["verticalDepth"],
            "ns": survey["North"][index] + last_data["ns"],
            "ew": survey["East"][index] + last_data["ew"],
            "displacement": survey["Horizontal Displacement"][index],
            "dls": survey["DLS (deg/30m)"][index],
            "build": survey["Build (deg/30m)"][index],
            "turn": survey["Turn (deg/30m)"][index],
            "toolface": survey["Toolface (deg)"][index],
            "sectionType": section_type,
            "target": "",
        }
        if target_reached(point, target_raw):
            point["target"] = target_raw.get("name", "")
        results.append(point)

    return results


def calculate_slant(params, progress=None):
    _require_keys(params, ("last_data", "target", "method", "values"), "params")

    last_data = params["last_data"]
    target_raw = params["target"]
    flags = params["method"]
    known = params["values"]

    _require_keys(last_data, ("depth", "inclination", "azimuth", "verticalDepth", "ns", "ew"), "last_data")
    _require_keys(target_raw, ("tvd", "ns", "ew"), "target")

    _validate_numeric(last_data["depth"], "Depth atual", min_value=0.0)
    _validate_numeric(last_data["inclination"], "Inclination atual", min_value=0.0, max_value=MAX_INC)
    _validate_numeric(last_data["verticalDepth"], "TVD atual", min_value=0.0)
    _validate_numeric(target_raw["tvd"], "Target TVD", min_value=0.0)

    target = _build_target(last_data, target_raw)
    if target["tvd"] < 0:
        raise ValueError("O target TVD precisa estar abaixo ou no mesmo TVD do ponto atual.")

    azimuth = normalize_angle_deg(rad2deg(atan2(target["delta_ew"], target["delta_ns"])))
    guesses = _initial_guess(target, known)
    fixed, free, section_type = _resolve_parameters(last_data, flags, known, guesses)
    solved = _solve_geometry(fixed, free, target)

    dls = rad2deg(30.0 / solved["r1"])
    build_len = solved["inc"] * 30.0 / dls if dls > 0 else 0.0

    return _build_results(
        last_data,
        target_raw,
        section_type,
        {"kop": solved["kop"], "inc": solved["inc"], "hold": solved["hold"], "build_len": build_len},
        azimuth,
    )



def optimize_slant_hold_lengths(last_data, target, method_flags, values, hold_lengths, constraints):
    """Evaluate Slant over fixed HOLD_LEN values and select the shortest valid result."""
    from caesar.planner.evaluator import evaluate_candidate, select_shortest

    holds = tuple(float(value) for value in hold_lengths)
    if not holds:
        raise ValueError("Informe pelo menos um comprimento de hold.")
    flags = dict(method_flags)
    flags["hold_len"] = True
    if sum(bool(value) for value in flags.values()) != 2:
        raise ValueError(
            "Com HOLD_LEN fixo, informe exatamente mais um parâmetro conhecido entre KOP, DLS e INC."
        )

    candidates, errors = [], {}
    for hold in holds:
        try:
            known = dict(values)
            known["hold_len"] = hold
            segment = calculate_slant({
                "last_data": dict(last_data), "target": dict(target),
                "method": flags, "values": known,
            }, None)
            points = [dict(last_data)] + [dict(point) for point in segment]
            candidates.append(evaluate_candidate(
                method=f"Slant HOLD={hold:g}", points=points,
                target=target, constraints=constraints,
            ))
        except (KeyError, TypeError, ValueError, RuntimeError, ArithmeticError) as exc:
            errors[str(hold)] = str(exc)

    valid = [candidate for candidate in candidates if candidate.valid]
    if not valid:
        raise ValueError(
            "Nenhuma solução Slant válida para os holds avaliados. "
            f"Rejeições: {errors}; inválidas: "
            f"{[item.reasons for item in candidates if not item.valid]}"
        )
    return {"best": select_shortest(valid), "candidates": candidates, "errors": errors}
