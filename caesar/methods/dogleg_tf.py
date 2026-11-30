import json

import numpy as np
from numpy import sin, cos, pi
from scipy.optimize import least_squares
from caesar.core.clsTrajectoryCalculation import (
    WellTrajectory, deg2rad, spatial_angle, gamma_factor, rad2deg,
    target_reached, normalize_angle_deg, estimated
)


# ============================================================
# PRECISÃO NUMÉRICA
# ============================================================

DECIMAL_PLACES = 4
SOLVER_POSITION_TOL = 1e-4  # 0.1 mm
SOLVER_FTOL = 1e-12
SOLVER_XTOL = 1e-12
SOLVER_GTOL = 1e-12
SOLVER_MAX_NFEV = 3000


def round2(value):
    """Mantém os valores de engenharia com duas casas decimais."""

    return float(np.round(value, DECIMAL_PLACES))


def round_dict_values(data, keys):
    """Cria uma cópia arredondando somente os campos numéricos indicados."""
    result = dict(data)
    for key in keys:
        if key in result and result[key] is not None:
            result[key] = round2(result[key])
    return result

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

        tvd = (cos(theta0)+cos(theta))*f
        north = (sin(theta0)*cos(phi0)+sin(theta)*cos(phi))*f
        east = (sin(theta0)*sin(phi0)+sin(theta)*sin(phi))*f

        return [
            tvd-dtvd,
            north-dn,
            east-de
        ]

    bounds = (
        [0, 0, 0],
        [2*pi/3, 2*pi, 1e7]
    )

    res = least_squares(
        residuals,
        x0=estimated(dn, de, dtvd, theta0, phi0),
        bounds=bounds,
        ftol=SOLVER_FTOL,
        xtol=SOLVER_XTOL,
        gtol=SOLVER_GTOL,
        max_nfev=SOLVER_MAX_NFEV,
    )

    if not res.success:
        raise RuntimeError("Solver Curve não convergiu")

    position_error = float(np.max(np.abs(res.fun)))
    if position_error > SOLVER_POSITION_TOL:
        raise RuntimeError(
            "Solver Curve convergiu numericamente, mas não fechou o alvo: "
            f"resíduo máximo de {position_error:.6g} m "
            f"(tolerância {SOLVER_POSITION_TOL:.6g} m)."
        )

    theta, phi, length = res.x

    # A partir daqui, os valores que seguem para a trajetória ficam
    # limitados a duas casas decimais.
    # Preserve full solver precision for the trajectory reconstruction.
    return (
        float(rad2deg(theta)),
        float(normalize_angle_deg(rad2deg(phi))),
        float(length)
    )


# =========================
# CURVE + HOLD
# =========================

def solve_curve_hold(last, dls, target):

    theta0 = deg2rad(last["inclination"])
    phi0 = deg2rad(last["azimuth"])

    # Termos que não mudam entre candidatos de DLS nem entre avaliações do
    # residuo dentro de um mesmo least_squares - calculados uma única vez em
    # vez de a cada chamada de residuals() (que o solver invoca repetidas
    # vezes por candidato, para estimar o jacobiano).
    cos_t0 = cos(theta0)
    s_t0_c_p0 = sin(theta0) * cos(phi0)
    s_t0_s_p0 = sin(theta0) * sin(phi0)

    dn = target["ns"] - last["ns"]
    de = target["ew"] - last["ew"]
    dtvd = target["tvd"] - last["verticalDepth"]

    bounds = (
        [0, 0, 0],
        [2*pi/3, 2*pi, 1e7]
    )

    # "estimated" não depende do DLS candidato, então precisa ser calculado
    # só uma vez, não a cada um dos até ~2000 candidatos testados abaixo.
    base_x0 = estimated(dn, de, dtvd, theta0, phi0)

    def solve_for_dls(current_dls, x0):
        if current_dls <= 0:
            return None, None

        dls_rad = deg2rad(current_dls)

        def residuals(x):
            theta, phi, hold_length = x

            eps1 = spatial_angle(theta0, phi0, theta, phi)
            l1 = 30 * eps1 / dls_rad
            g1 = gamma_factor(l1, eps1)

            cos_t = cos(theta)
            s_t_c_p = sin(theta) * cos(phi)
            s_t_s_p = sin(theta) * sin(phi)

            tvd = g1*(cos_t0 + cos_t) \
                + hold_length*cos_t

            north = g1*(s_t0_c_p0 + s_t_c_p) \
                + hold_length*s_t_c_p

            east = g1*(s_t0_s_p0 + s_t_s_p) + hold_length*s_t_s_p

            return [
                tvd-dtvd,
                north-dn,
                east-de
            ]

        res = least_squares(
            residuals,
            x0=x0,
            bounds=bounds,
            ftol=SOLVER_FTOL,
            xtol=SOLVER_XTOL,
            gtol=SOLVER_GTOL,
            max_nfev=SOLVER_MAX_NFEV,
        )

        if not res.success:
            # Solver não convergiu para esse DLS: não usa esse x como warm
            # start, mantém o guess anterior para o próximo candidato.
            return None, None

        # Convergiu para *algum* mínimo local - mesmo que fora da tolerância,
        # é um bom chute inicial para o próximo candidato de DLS (que é só
        # um pequeno passo adiante/atrás deste).
        warm_x0 = res.x

        position_error = float(np.max(np.abs(res.fun)))
        if position_error > SOLVER_POSITION_TOL:
            return None, warm_x0

        theta, phi, hold_len = res.x
        eps1 = spatial_angle(theta0, phi0, theta, phi)
        curve_len = 30 * eps1 / dls_rad

        return (theta, phi, curve_len, hold_len), warm_x0

    dls_step = 0.1
    max_attempts = 1000
    dls_candidates = [dls]

    for i in range(1, max_attempts + 1):
        dls_candidates.append(round2(dls + i * dls_step))
        lower_dls = round2(dls - i * dls_step)
        if lower_dls > 0:
            dls_candidates.append(lower_dls)

    solution = None
    x0 = base_x0
    for candidate_dls in dls_candidates:
        result, warm_x0 = solve_for_dls(candidate_dls, x0)
        if warm_x0 is not None:
            x0 = warm_x0
        if result is not None:
            theta, phi, curve_len, hold_len = result
            solution = (theta, phi, curve_len, hold_len)
            break

    if solution is None:
        raise RuntimeError("Solver Curve-Hold nÃ£o encontrou soluÃ§Ã£o ao iterar o DLS")

    theta, phi, curve_len, hold_len = solution

    # Preserve full solver precision for the trajectory reconstruction.
    return (
        float(rad2deg(theta)),
        float(normalize_angle_deg(rad2deg(phi))),
        float(curve_len),
        float(hold_len)
    )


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
        cos(inc0)*cos(beta)
        - sin(inc0)*sin(beta)*cos(tf)
    )

    azi = azi0 + np.arctan2(
        sin(beta)*sin(tf),
        sin(inc0)*cos(beta)
        + cos(inc0)*sin(beta)*cos(tf)
    )

    return (
        round2(rad2deg(inc)),
        round2(normalize_angle_deg(rad2deg(azi)))
    )


# =========================
# TRAJETÃ“RIA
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

    # -------- MéTODO --------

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
        raise ValueError("MÃ©todo invÃ¡lido")

    # -------- MD absoluto --------

    # Keep full precision during geometry construction. Rounding is applied
    # only when serializing the resulting survey points.
    md = np.array([md0 + sum(increments[:i]) for i in range(len(increments) + 1)])

    # -------- TrajetÃ³ria --------

    well = WellTrajectory(md, inc_list, azi_list)

    well.tvd += last_data['verticalDepth']
    well.north += last_data['ns']
    well.east += last_data['ew']
    well.vs += last_data['displacement']

    # -------- Resultados --------

    results = []

    for i in range(len(md)-1):

        point = {
            "depth": round2(md[i+1]),
            "extension": round2(increments[i]),
            "inclination": round2(inc_list[i+1]),
            "azimuth": round2(azi_list[i+1]),
            "verticalDepth": round2(well.tvd[i+1]),
            "ns": round2(well.north[i+1]),
            "ew": round2(well.east[i+1]),
            "dls": round2(well.dls[i+1]),
            "displacement": round2(well.vs[i+1]),
            "toolface": round2(well.toolface[i+1]),
            "build": round2(well.build[i+1]),
            "turn": round2(well.turn[i+1]),
            "sectionType": section_type,
            "target": ""
        }

        if(isinstance(md[i+1], np.int64)):
            point["depth"] = int(md[i+1])

        # -------- VALIDAÇÃO DE ALVO --------
        if target_reached(point, target):
            point["target"] = target.get("name", "")

        results.append(point)

    return results
