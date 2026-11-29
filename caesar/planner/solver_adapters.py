"""Adapters between the current standalone method APIs and the multi-target planner."""
from __future__ import annotations

from math import atan2, degrees, hypot
from typing import Any, Callable, Iterable, Mapping

from caesar.core.clsTrajectoryCalculation import normalize_angle_deg
from caesar.methods.dogleg_tf import calculate_trajectory as calculate_dogleg
from caesar.methods.hold import calculate_hold
from caesar.methods.nudge import calculate_trajectory as calculate_nudge
from caesar.methods.optimum_align import calculate_optimum_align
from caesar.methods.slant import calculate_slant
from caesar.planner.models import PlanningConstraints

Solver = Callable[..., Iterable[dict[str, Any]]]


def _start(last_data):
    point = dict(last_data)
    point.setdefault("displacement", 0.0)
    point.setdefault("dls", 0.0)
    point.setdefault("extension", 0.0)
    point.setdefault("sectionType", "Survey")
    point.setdefault("target", "")
    return point


def _direction(target, following):
    if following is None:
        if target.get("inclination") is None or target.get("azimuth") is None:
            raise ValueError("O último alvo precisa informar INC e AZI finais para métodos que exigem orientação.")
        return float(target["inclination"]), float(target["azimuth"])
    dn = float(following["ns"]) - float(target["ns"])
    de = float(following["ew"]) - float(target["ew"])
    dtvd = float(following["tvd"]) - float(target["tvd"])
    horizontal = hypot(dn, de)
    if horizontal < 1e-10 and abs(dtvd) < 1e-10:
        raise ValueError("Alvos consecutivos coincidentes não definem alinhamento.")
    inc = degrees(atan2(horizontal, dtvd))
    azi = normalize_angle_deg(degrees(atan2(de, dn))) if horizontal > 1e-10 else float(target.get("azimuth", 0.0))
    return inc, azi


def hold_solver() -> Solver:
    """Hold to target TVD; planner validates the complete 3D target closure."""
    def solve(last_data, target, alignment_target=None):
        start = _start(last_data)
        endpoint = calculate_hold({
            "method": "tvd", "last_data": start, "values": {},
            "target": target, "align_on_target": True,
        })[-1]
        endpoint["target"] = target.get("name", "")
        return [start, endpoint]
    return solve


def optimum_align_solver(*, dogleg1: float, dogleg2: float, project_back=None, progress=None) -> Solver:
    def solve(last_data, target, alignment_target=None):
        inc, azi = _direction(target, alignment_target)
        points = calculate_optimum_align({
            "last_data": _start(last_data),
            "plan": {"target": dict(target), "inclination": inc, "azimuth": azi,
                     "dogleg1": float(dogleg1), "dogleg2": float(dogleg2),
                     "project_back": project_back},
        })
        return [_start(last_data), *[dict(p) for p in points]]
    return solve


def slant_solver(*, method_flags: Mapping[str, bool], values: Mapping[str, float],
                 hold_lengths: Iterable[float], constraints: PlanningConstraints) -> Solver:
    flags = dict(method_flags)
    known = dict(values)
    holds = tuple(float(x) for x in hold_lengths)
    if not holds:
        raise ValueError("Slant exige pelo menos um HOLD_LEN para avaliar.")
    if sum(bool(v) for v in flags.values()) != 1:
        raise ValueError("Com HOLD_LEN varrido pela interface, Slant deve receber exatamente um parâmetro conhecido adicional.")
    flags["hold_len"] = True

    def solve(last_data, target, alignment_target=None):
        start = _start(last_data)
        candidates, errors = [], []
        for hold in holds:
            try:
                params = dict(known)
                params["hold_len"] = hold
                segment = calculate_slant({
                    "last_data": start, "target": target,
                    "method": flags, "values": params,
                })
                points = [start, *[dict(p) for p in segment]]
                endpoint = points[-1]
                if abs(float(endpoint["verticalDepth"]) - float(target["tvd"])) > (target.get("tolerance") or constraints.position_tolerance):
                    continue
                if hypot(float(endpoint["ns"])-float(target["ns"]), float(endpoint["ew"])-float(target["ew"])) > (target.get("tolerance") or constraints.position_tolerance):
                    continue
                candidates.append(points)
            except (KeyError, TypeError, ValueError, RuntimeError, ArithmeticError) as exc:
                errors.append(f"HOLD_LEN={hold:g}: {exc}")
        if not candidates:
            raise ValueError("Nenhuma solução Slant atingiu o alvo. " + "; ".join(errors[:8]))
        return min(candidates, key=lambda pts: float(pts[-1]["depth"]))
    return solve


def nudge_solver(*, final_md: float | None = None, final_inc: float | None = None,
                 final_azi: float | None = None, dls: float = 2.0) -> Solver:
    def solve(last_data, target, alignment_target=None):
        start = _start(last_data)
        if alignment_target is not None:
            inc, azi = _direction(target, alignment_target)
        else:
            inc = final_inc if final_inc is not None else target.get("inclination")
            azi = final_azi if final_azi is not None else target.get("azimuth")
        if inc is None or azi is None:
            raise ValueError("Nudge precisa de INC/AZI finais ou de um próximo alvo para alinhamento.")
        method = "MdIncAzi" if final_md is not None else "Inline"
        constraints = {"final_inc": float(inc), "final_azi": float(azi), "dls": float(dls)}
        if final_md is not None:
            constraints["final_md"] = float(final_md)
        segment = calculate_nudge({
            "last_data": start, "target": target,
            "constraints": constraints, "method": method,
        })
        return [start, *[dict(p) for p in segment]]
    return solve


def dogleg_toolface_solver(*, tool_face: float, dls: float, extension: float) -> Solver:
    def solve(last_data, target, alignment_target=None):
        start = _start(last_data)
        segment = calculate_dogleg({
            "method": "md", "last_data": start, "target": target,
            "values": {"tool_face": float(tool_face), "dls": float(dls), "extension": float(extension)},
        })
        return [start, *[dict(p) for p in segment]]
    return solve


def dogleg_curve_hold_solver(*, dls: float, **solver_options) -> Solver:
    def solve(last_data, target, alignment_target=None):
        start = _start(last_data)
        segment = calculate_dogleg({
            "method": "curve-hold", "last_data": start,
            "target": target, "values": {"dls": float(dls), **solver_options},
        })
        return [start, *[dict(p) for p in segment]]
    return solve
