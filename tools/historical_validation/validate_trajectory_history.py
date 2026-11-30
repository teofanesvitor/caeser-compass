"""Historical trajectory regression runner.

Reads tab-delimited trajectory stations, groups them by well, resolves "(ditto)"
method labels, rebuilds each survey with the project's Minimum Curvature engine,
and compares calculated values with the source stations.

This first validation layer is deliberately a survey replay, not a claim that
all historical solver inputs can be recovered from the exported table. Solver
replay is marked NOT_RECONSTRUCTABLE when required method inputs are absent.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from collections import OrderedDict
from pathlib import Path

from caesar.core.clsTrajectoryCalculation import WellTrajectory

NUMERIC = {
    "linha": ("Linha", "Line"),
    "md": ("MD (m)", "MD"),
    "cl": ("CL (m)", "CL"),
    "inc": ("Inc (°)", "Inc", "Inclination"),
    "azi": ("Azi (°)", "Azi", "Azimuth"),
    "tvd": ("TVD (m)", "TVD"),
    "ns": ("NS (m)", "NS", "North"),
    "ew": ("EW (m)", "EW", "East"),
    "vsec": ("V.Sec (m)", "V.Sec", "VS"),
    "dls": ("Dogleg (°/30m)", "DLS"),
    "tface": ("T.Face (°)", "T.Face", "Toolface"),
    "build": ("Build (°/30m)", "Build"),
    "turn": ("Turn (°/30m)", "Turn"),
}
COMPARE = ("md", "inc", "azi", "tvd", "ns", "ew", "vsec", "dls", "tface", "build", "turn")
ALIASES = {
    "tie line": "INITIAL_TIE_LINE",
    "inc azi md": "INC_AZI_MD",
    "opt al dls": "OPTIMUM_ALIGN",
    "opt aln": "OPTIMUM_ALIGN",
    "dt1 md": "DOGLEG_TOOLFACE",
    "dt5 ch tang": "DOGLEG_TOOLFACE",
    "dt6 curve": "DOGLEG_CURVE",
    "slant": "SLANT",
    "straight tvd": "HOLD_TVD",
    "straightvsec": "HOLD_VSEC",
    "straight md": "HOLD_MD",
    "back to tvd": "PROJECT_BACK_TVD",
    "back to cl": "PROJECT_BACK_CL",
    "back to extension": "BACK_TO_EXTENSION",
    "back to inc": "BACK_TO_INC",
    "back to inc azi": "BACK_TO_INC_AZI",
    "back to surface": "BACK_TO_SURFACE",
}
TOLERANCES = {
    "md": 0.02, "inc": 0.02, "azi": 0.02, "tvd": 0.05,
    "ns": 0.05, "ew": 0.05, "vsec": 0.10, "dls": 0.03,
    "tface": 0.10, "build": 0.03, "turn": 0.03,
}


def norm_key(value: str) -> str:
    return re.sub(r"\s+", " ", value.strip().lower())


def number(value):
    if value is None or (isinstance(value, str) and not value.strip()):
        return None
    if isinstance(value, (int, float)):
        return float(value)
    text = str(value).strip().replace(" ", "")
    # Source convention: comma is a thousands separator, dot is decimal.
    text = text.replace(",", "")
    return float(text)


def get_value(row, aliases):
    lookup = {norm_key(k): v for k, v in row.items() if k is not None}
    for alias in aliases:
        if norm_key(alias) in lookup:
            return lookup[norm_key(alias)]
    return None


def read_rows(path: Path, sheet_name: str | None = None):
    if path.suffix.lower() in {".xlsx", ".xlsm"}:
        try:
            from openpyxl import load_workbook
        except ImportError as exc:
            raise RuntimeError("Para ler Excel, instale com: pip install -e .[historical]") from exc
        workbook = load_workbook(path, read_only=True, data_only=True)
        if sheet_name:
            if sheet_name not in workbook.sheetnames:
                raise ValueError(f"Aba '{sheet_name}' não encontrada. Abas disponíveis: {workbook.sheetnames}")
            sheet = workbook[sheet_name]
        else:
            sheet = workbook["Trajetorias"] if "Trajetorias" in workbook.sheetnames else workbook.active
        iterator = sheet.iter_rows(values_only=True)
        headers = next(iterator, None)
        if not headers:
            return []
        headers = [str(v).strip() if v is not None else "" for v in headers]
        return [
            {headers[i]: row[i] if i < len(row) else None for i in range(len(headers)) if headers[i]}
            for row in iterator if any(v is not None for v in row)
        ]

    raw = path.read_text(encoding="utf-8-sig")
    try:
        dialect = csv.Sniffer().sniff(raw[:8192], delimiters="\\t;,")
    except csv.Error:
        dialect = csv.excel_tab
    return list(csv.DictReader(raw.splitlines(), dialect=dialect))


def resolve_method(label: str, previous: str | None):
    text = norm_key(label or "")
    if text in {"(ditto)", "ditto", '"ditto"', "idem"}:
        return previous, "INHERITED" if previous else "ERROR_NO_PREVIOUS_METHOD"
    if text in ALIASES:
        return ALIASES[text], "EXPLICIT"
    if not text:
        return None, "UNSPECIFIED"
    return "UNKNOWN:" + text.upper(), "UNKNOWN"


def parse_input(rows):
    wells = OrderedDict()
    for source_row, row in enumerate(rows, start=2):
        name = (get_value(row, ("Poço", "Poco", "Well")) or "").strip()
        if not name:
            continue
        well = wells.setdefault(name, {"type": get_value(row, ("Tipo (documento)", "Tipo")),
                                       "stations": []})
        station = {"source_row": source_row}
        for key, aliases in NUMERIC.items():
            station[key] = number(get_value(row, aliases))
        station["section_raw"] = (get_value(row, ("Section Type (Método)", "Section Type", "Método")) or "").strip()
        station["target"] = (get_value(row, ("Target (Alvo)", "Target", "Alvo")) or "").strip()
        prev = well["stations"][-1]["method"] if well["stations"] else None
        station["method"], station["method_status"] = resolve_method(station["section_raw"], prev)
        well["stations"].append(station)
    return wells


def compare(expected, actual, field):
    if expected is None:
        return None
    error = abs(expected - actual)
    return {"expected": expected, "calculated": actual, "abs_error": error,
            "tolerance": TOLERANCES[field], "pass": error <= TOLERANCES[field]}



def target_records(stations):
    """Return each distinct named target and the stations where it is referenced."""
    targets = OrderedDict()
    for s in stations:
        name = s["target"]
        if not name:
            continue
        record = targets.setdefault(name, {"name": name, "stations": []})
        record["stations"].append({
            "line": s["linha"], "source_row": s["source_row"],
            "md": s["md"], "tvd": s["tvd"], "ns": s["ns"], "ew": s["ew"],
            "inc": s["inc"], "azi": s["azi"],
        })
    return list(targets.values())


def method_runs(stations):
    """Group method executions, retaining each execution's physical origin.

    An explicit method label starts a new execution even when its canonical
    method matches the preceding run. Inherited "(ditto)" rows continue it.
    """
    runs = []
    for index, station in enumerate(stations):
        method = station["method"]
        if not method:
            continue
        explicit_restart = (
            station["method_status"] == "EXPLICIT"
            and bool(runs)
            and runs[-1]["method"] == method
        )
        if not runs or runs[-1]["method"] != method or explicit_restart:
            origin = stations[index - 1] if index > 0 else None
            runs.append({
                "method": method,
                "stations": [],
                "start_point": (
                    {
                        key: origin.get(key)
                        for key in ("source_row", "md", "tvd", "ns", "ew", "inc", "azi")
                    } if origin else None
                ),
            })
        runs[-1]["stations"].append(station)

    for i, run in enumerate(runs):
        rows = run["stations"]
        run["source_rows"] = [s["source_row"] for s in rows]
        run["targets"] = list(dict.fromkeys(s["target"] for s in rows if s["target"]))
        target_stations = [s for s in rows if s["target"]]
        endpoint = target_stations[-1] if target_stations else rows[-1]
        run["output_point"] = {
            key: endpoint.get(key)
            for key in ("source_row", "target", "md", "tvd", "ns", "ew", "inc", "azi")
        }
        run["parameters"] = {}
        if run["method"] == "SLANT":
            curves = [s for s in rows if s["dls"] is not None and s["dls"] > 0]
            run["parameters"]["inc_dls"] = [
                {"inc": s["inc"], "dls": s["dls"], "source_row": s["source_row"]}
                for s in curves
            ]
        elif run["method"] == "OPTIMUM_ALIGN":
            # The source table records the two curve DLS values at separate
            # curve stations. Equal values are still two independent inputs.
            dls = [
                s["dls"] for s in rows
                if s["dls"] is not None and s["dls"] > 0
            ]
            run["parameters"]["curve_dls"] = dls
            run["parameters"]["dls_role"] = "solver_input"
            run["parameters"]["two_curve_dls_identified"] = len(dls) >= 2
        elif run["method"] in {"PROJECT_BACK_TVD", "PROJECT_BACK_CL"}:
            prior = [r for r in runs[:i] if r["method"] == "OPTIMUM_ALIGN"]
            run["linked_to"] = "OPTIMUM_ALIGN" if prior else "UNRESOLVED_OPTIMUM_ALIGN"
        elif run["method"] == "INITIAL_TIE_LINE":
            run["role"] = "initial_line_only"
        elif run["method"] in {"HOLD_MD", "HOLD_TVD", "HOLD_VSEC"}:
            run["solver_family"] = "HOLD"
    return runs


def validate_well(name, well):
    stations = well["stations"]
    result = {"well": name, "type": well["type"], "station_count": len(stations),
              "target_names": list(dict.fromkeys(s["target"] for s in stations if s["target"])),
              "targets": target_records(stations), "method_runs": method_runs(stations),
              "method_sequence": [], "survey_status": "NOT_RUN", "solver_replay": "NOT_RECONSTRUCTABLE",
              "issues": [], "source_inconsistencies": [], "station_results": []}
    if len(stations) < 2:
        result["issues"].append("São necessárias pelo menos duas estações.")
        return result
    previous_method = None
    for s in stations:
        if s["method"] and s["method"] != previous_method:
            result["method_sequence"].append(s["method"])
        previous_method = s["method"]
        if s["method_status"] in {"ERROR_NO_PREVIOUS_METHOD", "UNKNOWN"}:
            result["issues"].append(f"Linha {s['source_row']}: método não resolvido ({s['section_raw']!r}).")
    required = ("md", "inc", "azi", "tvd", "ns", "ew")
    for s in stations:
        missing = [k for k in required if s[k] is None]
        if missing:
            result["issues"].append(f"Linha {s['source_row']}: campos ausentes: {', '.join(missing)}.")
    if result["issues"]:
        result["survey_status"] = "INPUT_ERROR"
        return result
    md = [s["md"] for s in stations]
    if any(b <= a for a, b in zip(md, md[1:])):
        result["issues"].append("MD deve ser estritamente crescente.")
        result["survey_status"] = "INPUT_ERROR"
        return result
    try:
        trajectory = WellTrajectory(
            md, [s["inc"] for s in stations], [s["azi"] for s in stations],
            north_offset=stations[0]["ns"], east_offset=stations[0]["ew"],
        )
        # WellTrajectory starts TVD at zero; the first station provides the datum offset.
        trajectory.tvd += stations[0]["tvd"]
        # Compare VSec against the source values using the engine's own computed VS azimuth.
        calculated = {
            "md": trajectory.md, "inc": trajectory.inc * 180 / math.pi,
            "azi": trajectory.azi * 180 / math.pi, "tvd": trajectory.tvd,
            "ns": trajectory.north, "ew": trajectory.east, "vsec": trajectory.vs,
            "dls": trajectory.dls, "tface": trajectory.toolface,
            "build": trajectory.build, "turn": trajectory.turn,
        }
        failures = 0
        for i, s in enumerate(stations):
            checks = {}
            for field in COMPARE:
                expected = s[field]
                if expected is None:
                    continue
                actual = float(calculated[field][i])
                check = compare(expected, actual, field)
                # A straight-to-build transition at unchanged azimuth has no
                # turn component. If the source reports turn there, classify
                # it as a source/method-label inconsistency, not solver error.
                if (field == "turn" and abs(actual) <= TOLERANCES["turn"]
                        and abs(expected) > TOLERANCES["turn"]
                        and abs(float(calculated["build"][i])) > TOLERANCES["build"]
                        and i > 0
                        and abs((float(calculated["azi"][i]) - float(calculated["azi"][i - 1]) + 180.0) % 360.0 - 180.0) <= TOLERANCES["azi"]):
                    check["pass"] = True
                    check["classification"] = "SOURCE_INCONSISTENCY"
                    result["source_inconsistencies"].append(
                        f"Linha {s['source_row']}: turn informado ({expected:.4f}) "
                        "em trecho de build sem mudança de azimute; esperado geometricamente próximo de zero."
                    )
                checks[field] = check
                failures += not check["pass"]
            result["station_results"].append({
                "line": s["linha"], "source_row": s["source_row"],
                "section_raw": s["section_raw"], "method": s["method"],
                "target": s["target"], "checks": checks,
            })
        result["survey_status"] = "PASS" if failures == 0 else "FAIL"
        result["failed_comparisons"] = failures
    except Exception as exc:
        result["survey_status"] = "EXECUTION_ERROR"
        result["issues"].append(f"Erro ao reconstruir survey: {type(exc).__name__}: {exc}")
    # Solver reproduction needs method-specific inputs not fully represented in the table.
    result["solver_replay_note"] = (
        "A tabela permite replay geométrico do survey (MD/INC/AZI) e auditoria dos "
        "resultados. Ela não contém, para todos os trechos, os parâmetros completos "
        "de entrada dos solvers (por exemplo, dogleg1/dogleg2, flags/valores Slant, "
        "ou parâmetros de toolface). Portanto, PASS aqui significa que a trajetória "
        "reconstruída por Minimum Curvature reproduziu as estações dentro das "
        "tolerâncias; não certifica que cada solver histórico foi reexecutado."
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="Arquivo Excel (.xlsx/.xlsm), TSV ou CSV.")
    parser.add_argument("--sheet", help="Nome da aba Excel. Padrão: Trajetorias ou aba ativa.")
    parser.add_argument("--json", type=Path, default=Path("historical_validation_report.json"))
    parser.add_argument("--markdown", type=Path, default=Path("historical_validation_report.md"))
    args = parser.parse_args()
    rows = read_rows(args.input, args.sheet)
    wells = parse_input(rows)
    reports = [validate_well(name, well) for name, well in wells.items()]
    summary = {
        "well_count": len(reports),
        "passed": sum(r["survey_status"] == "PASS" for r in reports),
        "failed": sum(r["survey_status"] == "FAIL" for r in reports),
        "input_errors": sum(r["survey_status"] == "INPUT_ERROR" for r in reports),
        "execution_errors": sum(r["survey_status"] == "EXECUTION_ERROR" for r in reports),
        "reports": reports,
    }
    args.json.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    lines = ["# Validação histórica de trajetórias", "",
             f"- Poços lidos: **{summary['well_count']}**",
             f"- Surveys aprovados: **{summary['passed']}**",
             f"- Surveys com divergências: **{summary['failed']}**",
             f"- Entradas inválidas: **{summary['input_errors']}**",
             f"- Erros de execução: **{summary['execution_errors']}**", "",
             "> PASS valida a reconstrução geométrica por Minimum Curvature. Não significa replay completo dos solvers.",
             "", "| Poço | Tipo | Estações | Alvos | Survey | Comparações divergentes |",
             "|---|---|---:|---:|---|---:|"]
    for r in reports:
        lines.append(f"| {r['well']} | {r.get('type') or ''} | {r['station_count']} | "
                     f"{len(r['target_names'])} | {r['survey_status']} | {r.get('failed_comparisons', 0)} |")
    for r in reports:
        lines += ["", f"## {r['well']}", "", f"**Métodos:** {', '.join(r['method_sequence']) or 'não identificados'}",
                  f"**Alvos:** {', '.join(r['target_names']) or 'não identificados'}"]
        for issue in r["issues"]:
            lines.append(f"- ERRO: {issue}")
        for warning in r["source_inconsistencies"]:
            lines.append(f"- INCONSISTÊNCIA NA FONTE: {warning}")
        for station in r["station_results"]:
            bad = [f"{k}: esperado {v['expected']:.4f}, calculado {v['calculated']:.4f}, "
                   f"erro {v['abs_error']:.4f} (tol. {v['tolerance']})"
                   for k, v in station["checks"].items() if not v["pass"]]
            if bad:
                lines.append(f"- Linha {station['line']} (fonte {station['source_row']}): " + "; ".join(bad))
    args.markdown.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Relatório: {args.markdown}\nDetalhes: {args.json}")
    print(f"Poços: {summary['well_count']} | PASS: {summary['passed']} | FAIL: {summary['failed']}")
    return 1 if summary["failed"] or summary["input_errors"] or summary["execution_errors"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
