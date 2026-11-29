import json
import numpy as np
from scipy.optimize import brentq

from caesar.core.clsTrajectoryCalculation import (
    WellTrajectory,
    normalize_angle_deg,
    spatial_angle,
    deg2rad,
    rad2deg,
    gamma_factor,
)


# ==========================================================
# CONFIGURAÇÕES FIXAS
# ==========================================================

AZI_TOLERANCE = 0.1
MAX_DLS = 20.0
DLS_INCREMENT = 0.001
AZI_LOCAL_WINDOW = 10.0
BRENT_XTOL = 1e-4


def signed_angle_diff(a, b):
    return normalize_angle_deg(a - b + 180.0) - 180.0


# ==========================================================
# SOLVER PRINCIPAL
# ==========================================================

def solve_align_to_target(start, target, constraints):

    # Valores fixos para todo o solve (não mudam entre DLS/azimute testados),
    # calculados uma única vez em vez de a cada chamada de evaluate_azimuth,
    # que no pior caso é chamada centenas de milhares de vezes.
    inc1_rad = deg2rad(start["inclination"])
    azi1_rad = deg2rad(start["azimuth"])
    inc2_rad = deg2rad(constraints["final_inc"])
    sin_i1 = np.sin(inc1_rad)
    cos_i1 = np.cos(inc1_rad)
    sin_i2 = np.sin(inc2_rad)
    cos_a1 = np.cos(azi1_rad)
    sin_a1 = np.sin(azi1_rad)

    start_depth = start["depth"]
    start_n = start["ns"]
    start_e = start["ew"]
    target_n = target["ns"]
    target_e = target["ew"]

    best_solution = None
    best_error = 1e9
    previous_best_azi = None

    def build_solution(result, rounded_dls, final_azi, final_error, success=False):
        return {
            "success": success,
            "initial_md": round(start["depth"], 2),
            "initial_inc": round(start["inclination"], 3),
            "initial_azi": round(start["azimuth"], 3),
            "final_md": round(result["end_md"], 2),
            "final_inc": round(constraints["final_inc"], 3),
            "final_azi": round(final_azi, 3),
            "dls": rounded_dls,
            "azi_error": round(final_error, 6),
        }

    def evaluate_azimuth(azi_candidate, dls, evaluation_cache):

        key = (round(azi_candidate, 6), round(dls, 6))

        if key in evaluation_cache:
            return evaluation_cache[key]

        azi_candidate_rad = deg2rad(azi_candidate)
        eps = spatial_angle(inc1_rad, azi1_rad, inc2_rad, azi_candidate_rad)
        dogleg_deg = rad2deg(eps)

        if dogleg_deg < 1e-9:
            return None

        curve_md = dogleg_deg * 30.0 / dls
        end_md = start_depth + curve_md

        # Forma fechada (método da mínima curvatura) para o deslocamento de um
        # único trecho em arco - matematicamente equivalente a montar um
        # WellTrajectory de 2 estações, mas sem o custo de construir o objeto
        # inteiro (com seus arrays de tvd/dls/toolface/build/turn/vs) só para
        # ler north/east no final. Usa a mesma spatial_angle/gamma_factor já
        # usadas pelo restante do código para garantir o mesmo resultado.
        g = gamma_factor(curve_md, eps)
        end_n = start_n + g * (sin_i1 * cos_a1 + sin_i2 * np.cos(azi_candidate_rad))
        end_e = start_e + g * (sin_i1 * sin_a1 + sin_i2 * np.sin(azi_candidate_rad))

        delta_n = target_n - end_n
        delta_e = target_e - end_e

        target_azi = normalize_angle_deg(
            np.degrees(np.arctan2(delta_e, delta_n))
        )

        signed_error = signed_angle_diff(azi_candidate, target_azi)

        result = {
            "signed_error": signed_error,
            "curve_md": curve_md,
            "end_md": end_md,
            "end_n": end_n,
            "end_e": end_e,
            "target_azi": target_azi,
            "dogleg_deg": dogleg_deg,
        }

        evaluation_cache[key] = result

        return result

    dls = constraints["dls"]

    while dls <= MAX_DLS:

        evaluation_cache = {}
        rounded_dls = round(dls, 3)

        previous_azi = None
        previous_error = None

        if previous_best_azi is None:
            search_min = 0.0
            search_max = 360.0
        else:
            search_min = max(0.0, previous_best_azi - AZI_LOCAL_WINDOW)
            search_max = min(360.0, previous_best_azi + AZI_LOCAL_WINDOW)

        for azi in np.arange(search_min, search_max, 1.0):

            result = evaluate_azimuth(azi, dls, evaluation_cache)

            if result is None:
                continue

            current_error = result["signed_error"]
            abs_error = abs(current_error)

            if abs_error < best_error:
                best_error = abs_error
                previous_best_azi = azi

                best_solution = build_solution(
                    result,
                    rounded_dls,
                    azi,
                    abs_error,
                    success=False,
                )

            if previous_error is not None and previous_error * current_error < 0:

                lower_bound = previous_azi
                upper_bound = azi

                def root_function(test_azi):
                    r = evaluate_azimuth(test_azi, dls, evaluation_cache)
                    return r["signed_error"]

                try:
                    solved_azi = brentq(
                        root_function,
                        lower_bound,
                        upper_bound,
                        xtol=BRENT_XTOL,
                    )

                    final_result = evaluate_azimuth(solved_azi, dls, evaluation_cache)
                    final_error = abs(final_result["signed_error"])

                    if final_error < best_error:
                        best_error = final_error
                        previous_best_azi = solved_azi

                        best_solution = build_solution(
                                final_result,
                                rounded_dls,
                                solved_azi,
                                final_error,
                                success=final_error <= AZI_TOLERANCE,
                            )

                    if final_error <= AZI_TOLERANCE:
                        return best_solution

                except ValueError:
                    pass

            previous_azi = azi
            previous_error = current_error

        dls = round(dls + DLS_INCREMENT, 3)

    return best_solution


def solve_from_tvd_ia(start, constraints):
    dtvd = constraints["final_tvd"] - start["verticalDepth"]

    inc1, inc2, azi1, azi2 = (deg2rad(start['inclination']),
                              deg2rad(constraints['final_inc']),
                              deg2rad(start['azimuth']),
                              deg2rad(constraints['final_azi']))

    dogleg = spatial_angle(inc1, azi1, inc2, azi2)

    rf = 1.0 if abs(dogleg) < 1e-10 else 2 / dogleg * np.tan(dogleg / 2)

    dmd = 2 * dtvd / ((np.cos(inc1) + np.cos(inc2)) * rf)

    md = dmd + start['depth']

    return md, constraints['final_inc'], constraints['final_azi']


def solve_from_dls_ia(start, constraints):

    inc1, inc2, azi1, azi2 = (deg2rad(start['inclination']),
                              deg2rad(constraints['final_inc']),
                              deg2rad(start['azimuth']),
                              deg2rad(constraints['final_azi']))

    dogleg = rad2deg(spatial_angle(inc1, azi1, inc2, azi2))
    dmd = 30 * dogleg / constraints['dls']
    md = dmd + start['depth']

    return md, constraints['final_inc'], constraints['final_azi']


# ==========================================================
# LEITURA DO JSON
# ==========================================================
def calculate_trajectory(params):

    start = params["last_data"]
    target = params["target"]
    constraints = params["constraints"]
    key = params['method']

    md = [start['depth']]
    inc_list = [start['inclination']]
    azi_list = [start['azimuth']]
    if key == 'MdIncAzi':

        md_f, inc_f, azi_f = constraints['final_md'], constraints['final_inc'], constraints['final_azi']

    elif key == 'TVDIncAzi':

        md_f, inc_f, azi_f = solve_from_tvd_ia(start, constraints)

    elif key == 'DLSIncAzi':

        md_f, inc_f, azi_f = solve_from_dls_ia(start, constraints)

    else:

        data = solve_align_to_target(start, target, constraints)
        md_f, inc_f, azi_f = data['final_md'], data['final_inc'], data['final_azi']

    md.append(md_f)
    inc_list.append(inc_f)
    azi_list.append(azi_f)

    # -------- Trajetória --------

    well = WellTrajectory(md, inc_list, azi_list)

    well.tvd += start['verticalDepth']
    well.north += start['ns']
    well.east += start['ew']
    well.vs += start['displacement']

    # -------- Resultados --------

    results = []

    for i in range(len(md)-1):

        point = {
            "depth": md[i+1],
            "extension": md[i+1]-md[i],
            "inclination": inc_list[i+1],
            "azimuth": azi_list[i+1],
            "verticalDepth": well.tvd[i+1],
            "ns": well.north[i+1],
            "ew": well.east[i+1],
            "dls": well.dls[i+1],
            "displacement": well.vs[i+1],
            "toolface": well.toolface[i+1],
            "build": well.build[i+1],
            "turn": well.turn[i+1],
            "sectionType": key,
            "target": target['name'] if key == "Inline" else ''
        }

        results.append(point)

    return results

