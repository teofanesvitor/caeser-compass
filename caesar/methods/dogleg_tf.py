import json
from math import ceil, cos, pi, sin

import numpy as np
from scipy.optimize import least_squares
from clsTrajectoryCalculation import (
    WellTrajectory, deg2rad, spatial_angle, gamma_factor, rad2deg,
    target_reached, normalize_angle_deg
)


POSITION_TOL = 1e-3
CURVE_HOLD_BOUNDS = ([0.0, 0.0, 0.0], [2 * pi / 3, 2 * pi, 1e7])


def _target_direction_guess(dn, de, dtvd):
    horizontal = np.hypot(dn, de)
    theta_guess = np.arctan2(horizontal, dtvd)
    phi_guess = deg2rad(normalize_angle_deg(rad2deg(np.arctan2(de, dn))))
    dist = np.linalg.norm([dn, de, dtvd])
    return theta_guess, phi_guess, dist


def _min_feasible_dls_curve_hold(theta0, phi0, dn, de, dtvd):
    dist = np.linalg.norm([dn, de, dtvd])
    if dist < 1e-12:
        return 0.0

    u0 = np.array([
        sin(theta0) * cos(phi0),
        sin(theta0) * sin(phi0),
        cos(theta0),
    ])
    dp = np.array([dn, de, dtvd])

    cos_alpha = np.clip(np.dot(u0, dp) / dist, -1.0, 1.0)
    alpha = np.arccos(cos_alpha)

    sin_term = sin(alpha) if alpha <= pi / 2 else 1.0
    return rad2deg(60.0 * sin_term / dist)


def _ceil_2dec(value):
    return ceil(value * 100.0 - 1e-12) / 100.0


# =========================
# CURVE
# =========================


def solve_curve(last, target):

    theta0 = deg2rad(last["inclination"])
    phi0 = deg2rad(last["azimuth"])

    dn = target["ns"] - last["ns"]
    de = target["ew"] - last["ew"]
    dtvd = target["tvd"] - last["verticalDepth"]

    def residuals(x):
        theta, phi, arc_length = x

        eps = spatial_angle(theta0, phi0, theta, phi)
        f = gamma_factor(arc_length, eps)

        tvd = (cos(theta0) + cos(theta)) * f
        north = (sin(theta0) * cos(phi0) + sin(theta) * cos(phi)) * f
        east = (sin(theta0) * sin(phi0) + sin(theta) * sin(phi)) * f

        return [
            tvd - dtvd,
            north - dn,
            east - de
        ]

    bounds = (
        [0, 0, 0],
        [2 * pi / 3, 2 * pi, 1e7]
    )

    theta_guess, phi_guess, dist = _target_direction_guess(dn, de, dtvd)
    x0 = np.array([theta_guess, phi_guess, dist], dtype=float)

    res = least_squares(
        residuals,
        x0=x0,
        bounds=bounds
    )

    if not res.success:
        raise RuntimeError("Solver Curve não convergiu")

    theta, phi, length = res.x

    return (
        rad2deg(theta),
        normalize_angle_deg(rad2deg(phi)),
        length
    )


# =========================
# CURVE + HOLD
# =========================


def _curve_hold_residuals(
    x, theta0, phi0, dls_rad,
    cos_t0, s_t0_c_p0, s_t0_s_p0,
    dtvd, dn, de,
):
    theta, phi, hold_length = x

    eps1 = spatial_angle(theta0, phi0, theta, phi)
    l1 = 30.0 * eps1 / dls_rad
    g1 = gamma_factor(l1, eps1)

    cos_t = cos(theta)
    s_t_c_p = sin(theta) * cos(phi)
    s_t_s_p = sin(theta) * sin(phi)

    tvd = g1 * (cos_t0 + cos_t) + hold_length * cos_t
    north = g1 * (s_t0_c_p0 + s_t_c_p) + hold_length * s_t_c_p
    east = g1 * (s_t0_s_p0 + s_t_s_p) + hold_length * s_t_s_p

    return np.array([
        tvd - dtvd,
        north - dn,
        east - de,
    ], dtype=float)


def _solve_curve_hold_with_dls(
    theta0, phi0, current_dls, trig_consts, x0, dtvd, dn, de
):
    if current_dls <= 0:
        return None

    dls_rad = deg2rad(current_dls)

    res = least_squares(
        _curve_hold_residuals,
        x0=x0,
        bounds=CURVE_HOLD_BOUNDS,
        args=(theta0, phi0, dls_rad, *trig_consts, dtvd, dn, de),
        method="trf",
        tr_solver="exact",
        ftol=1e-8,
        xtol=1e-8,
        gtol=1e-8,
        max_nfev=300,
    )

    if not res.success:
        return None

    error = float(np.max(np.abs(res.fun)))
    theta_opt, phi_opt, hold_len_opt = res.x
    eps1 = spatial_angle(theta0, phi0, theta_opt, phi_opt)
    curve_len_opt = 30.0 * eps1 / dls_rad

    return (
        error,
        rad2deg(theta_opt),
        normalize_angle_deg(rad2deg(phi_opt)),
        curve_len_opt,
        hold_len_opt,
        current_dls,
        res.x,
    )


def solve_curve_hold(
    last,
    dls,
    target,
    residual_tol=POSITION_TOL,
):
    theta0 = deg2rad(last["inclination"])
    phi0 = deg2rad(last["azimuth"])

    trig_consts = (
        cos(theta0),
        sin(theta0) * cos(phi0),
        sin(theta0) * sin(phi0),
    )

    dn = target["ns"] - last["ns"]
    de = target["ew"] - last["ew"]
    dtvd = target["tvd"] - last["verticalDepth"]

    theta_guess, phi_guess, dist = _target_direction_guess(dn, de, dtvd)
    base_x0 = np.array([
        theta_guess,
        phi_guess,
        max(dist * 0.3, 10.0),
    ], dtype=float)

    # 1. Testa primeiro o DLS informado pelo usuário
    candidate = _solve_curve_hold_with_dls(
        theta0, phi0, dls, trig_consts, base_x0, dtvd, dn, de
    )
    if candidate is not None and candidate[0] <= residual_tol:
        _, theta, phi, curve_len, hold_len, _, _ = candidate
        return theta, phi, curve_len, hold_len

    # 2. Se não fechou, calcula diretamente o DLS mínimo viável arredondado
    # para cima em 2 casas decimais
    dls_min_2dec = max(_ceil_2dec(_min_feasible_dls_curve_hold(theta0, phi0, dn, de, dtvd)), 0.01)
    warm_x0 = candidate[6] if candidate is not None else base_x0

    for attempt in range(5):
        candidate_dls = round(dls_min_2dec + attempt * 0.01, 2)
        candidate = _solve_curve_hold_with_dls(
            theta0, phi0, candidate_dls, trig_consts, warm_x0, dtvd, dn, de
        )
        if candidate is not None:
            warm_x0 = candidate[6]
            if candidate[0] <= residual_tol:
                _, theta, phi, curve_len, hold_len, _, _ = candidate
                return theta, phi, curve_len, hold_len

    raise RuntimeError("Solver Curve-Hold não encontrou fechamento mesmo com DLS mínimo viável")


# =========================
# TOOLFACE
# =========================

def solve_tool_face(last, values):

    inc0 = deg2rad(last["inclination"])
    azi0 = deg2rad(last["azimuth"])

    tf = deg2rad(values["tool_face"])
    dls = deg2rad(values["dls"]) / 30
    dmd = values["extension"]

    beta = dls * dmd

    inc = np.arccos(
        cos(inc0) * cos(beta)
        - sin(inc0) * sin(beta) * cos(tf)
    )

    azi = azi0 + np.arctan2(
        sin(beta) * sin(tf),
        sin(inc0) * cos(beta)
        + cos(inc0) * sin(beta) * cos(tf)
    )

    return (
        rad2deg(inc),
        normalize_angle_deg(rad2deg(azi))
    )


# =========================
# TRAJETÓRIA
# =========================

def calculate_trajectory(params):

    method = params['method']
    last_data = params['last_data']
    target = params['target']
    values = params['values']

    md0 = last_data['depth']
    inc0 = last_data['inclination']
    azi0 = last_data['azimuth']

    increments = []
    inc_list = [inc0]
    azi_list = [azi0]

    # -------- MÉTODO --------

    if method == 'md':

        theta, phi = solve_tool_face(
            last_data, values
        )

        increments.append(values["extension"])
        inc_list.append(theta)
        azi_list.append(phi)

        section_type = "DT MD"

    elif method == 'curve':

        theta, phi, length = solve_curve(
            last_data, target
        )

        increments.append(length)
        inc_list.append(theta)
        azi_list.append(phi)

        section_type = "DT Curve"

    elif method == 'curve-hold':

        theta, phi, curve_len, hold_len = solve_curve_hold(
            last_data,
            values['dls'],
            target
        )

        increments.extend([curve_len, hold_len])
        inc_list.extend([theta, theta])
        azi_list.extend([phi, phi])

        section_type = "DT Curve-Hold"

    else:
        raise ValueError("Método inválido")

    # -------- MD absoluto --------

    md = np.cumsum([md0] + increments)

    # -------- Trajetória --------

    well = WellTrajectory(md, inc_list, azi_list)

    well.tvd += last_data['verticalDepth']
    well.north += last_data['ns']
    well.east += last_data['ew']
    well.vs += last_data['displacement']

    # -------- Resultados --------

    results = []

    for i in range(len(md) - 1):

        point = {
            "depth": md[i + 1],
            "extension": increments[i],
            "inclination": inc_list[i + 1],
            "azimuth": azi_list[i + 1],
            "verticalDepth": well.tvd[i + 1],
            "ns": well.north[i + 1],
            "ew": well.east[i + 1],
            "dls": well.dls[i + 1],
            "displacement": well.vs[i + 1],
            "toolface": well.toolface[i + 1],
            "build": well.build[i + 1],
            "turn": well.turn[i + 1],
            "sectionType": section_type,
            "target": ""
        }

        if isinstance(md[i + 1], np.int64):
            point["depth"] = int(md[i + 1])

        # -------- VALIDAÇÃO DE ALVO --------
        if target_reached(point, target):
            point["target"] = target.get("name", "")

        results.append(point)

    return results
