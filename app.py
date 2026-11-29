"""Streamlit workbench for multi-target trajectory planning and geometric anti-collision."""
from __future__ import annotations

import json
from io import StringIO

import pandas as pd
import plotly.graph_objects as go
import streamlit as st

from caesar.core.clsTrajectoryCalculation import WellTrajectory
from caesar.planner.json_runner import run_plan

st.set_page_config(page_title="Caesar Compass | Trajectory Workbench", layout="wide")
st.title("Caesar Compass")
st.caption("Ambiente de planejamento multialvo, análise geométrica de anticolisão e visualização.")

if "targets" not in st.session_state:
    st.session_state.targets = pd.DataFrame([
        {"name": "ALVO_1", "tvd": 1800.0, "ns": 250.0, "ew": 180.0, "tolerance": 1.0, "inclination": None, "azimuth": None}
    ])
if "reference_wells" not in st.session_state:
    st.session_state.reference_wells = []

with st.sidebar:
    st.header("Poço planejado")
    st.subheader("Último station conhecido")
    md0 = st.number_input("MD (m)", min_value=0.0, value=1000.0, step=10.0)
    inc0 = st.number_input("INC (°)", min_value=0.0, max_value=180.0, value=12.0, step=0.5)
    azi0 = st.number_input("AZI (°)", min_value=0.0, max_value=360.0, value=45.0, step=1.0)
    tvd0 = st.number_input("TVD (m)", value=980.0, step=10.0)
    ns0 = st.number_input("Northing local (m)", value=0.0, step=10.0)
    ew0 = st.number_input("Easting local (m)", value=0.0, step=10.0)
    st.divider()
    st.subheader("Restrições")
    max_dls = st.number_input("DLS máximo (°/30 m)", min_value=0.1, value=3.0, step=0.1)
    max_inc = st.number_input("INC máxima (°)", min_value=0.1, max_value=180.0, value=90.0, step=1.0)
    pos_tol = st.number_input("Tolerância posicional (m)", min_value=0.001, value=1.0, step=0.1)
    alignment_tol = st.number_input("Tolerância de alinhamento (°)", min_value=0.001, value=0.1, step=0.05)

tabs = st.tabs(["Alvos e métodos", "Poços de referência", "Anticolisão e resultados"])

with tabs[0]:
    st.subheader("Sequência de alvos")
    st.write("A ordem das linhas define a sequência. Em alvos intermediários, o planejador orienta a chegada para o alvo seguinte.")
    edited_targets = st.data_editor(
        st.session_state.targets, num_rows="dynamic", use_container_width=True,
        column_config={
            "name": st.column_config.TextColumn("Alvo", required=True),
            "tvd": st.column_config.NumberColumn("TVD (m)", min_value=0.0, required=True),
            "ns": st.column_config.NumberColumn("Northing (m)", required=True),
            "ew": st.column_config.NumberColumn("Easting (m)", required=True),
            "tolerance": st.column_config.NumberColumn("Tolerância (m)", min_value=0.001, required=True),
            "inclination": st.column_config.NumberColumn("INC final", min_value=0.0, max_value=180.0),
            "azimuth": st.column_config.NumberColumn("AZI final", min_value=0.0, max_value=360.0),
        },
        key="targets_editor",
    )
    st.session_state.targets = edited_targets

    st.subheader("Métodos candidatos")
    c1, c2, c3 = st.columns(3)
    with c1:
        use_opt = st.checkbox("Optimum Align", value=True)
        opt_dls1 = st.number_input("Dogleg 1 (°/30 m)", min_value=0.1, value=2.0, step=0.1, key="od1")
        opt_dls2 = st.number_input("Dogleg 2 (°/30 m)", min_value=0.1, value=2.0, step=0.1, key="od2")
        opt_kop = st.number_input("KOP absoluto (m)", min_value=0.0, value=1200.0, step=10.0)
    with c2:
        use_curve = st.checkbox("Dogleg Curve-Hold", value=True)
        curve_dls = st.number_input("DLS Curve-Hold (°/30 m)", min_value=0.1, value=2.5, step=0.1)
        use_hold = st.checkbox("Hold", value=False)
        use_slant = st.checkbox("Slant", value=False)
        slant_known = st.selectbox("Parâmetro conhecido do Slant", ["dls", "kop", "inclination"], disabled=not use_slant)
        slant_value = st.number_input("Valor conhecido", min_value=0.001, value=2.0, step=0.1, disabled=not use_slant)
        slant_hold_min = st.number_input("HOLD_LEN mínimo (m)", min_value=0.0, value=50.0, step=10.0, disabled=not use_slant)
        slant_hold_max = st.number_input("HOLD_LEN máximo (m)", min_value=0.0, value=300.0, step=10.0, disabled=not use_slant)
        slant_hold_step = st.number_input("Passo HOLD_LEN (m)", min_value=0.1, value=25.0, step=5.0, disabled=not use_slant)
    with c3:
        st.markdown("**Busca**")
        max_candidates = st.number_input("Máx. candidatos", min_value=1, max_value=1000, value=100, step=10)
        use_nudge = st.checkbox("Nudge", value=False)
        nudge_dls = st.number_input("DLS Nudge", min_value=0.001, value=2.0, step=0.1, disabled=not use_nudge)
        use_toolface = st.checkbox("Dogleg Toolface", value=False)
        toolface = st.number_input("Toolface", value=0.0, step=5.0, disabled=not use_toolface)
        toolface_dls = st.number_input("DLS Toolface", min_value=0.001, value=2.0, step=0.1, disabled=not use_toolface)
        toolface_extension = st.number_input("Extensão Toolface (m)", min_value=0.1, value=100.0, step=10.0, disabled=not use_toolface)
        st.caption("A busca compara combinações completas e seleciona o menor MD final entre as trajetórias viáveis.")

with tabs[1]:
    st.subheader("Poços executados / referências")
    st.write("Adicione cada poço com um CSV contendo MD, INC e AZI. As coordenadas serão reconstruídas por Minimum Curvature a partir da posição inicial informada.")
    coord_system = st.text_input("Sistema de coordenadas", value="LOCAL_NED")
    datum = st.text_input("Datum vertical", value="LOCAL_DATUM")
    well_name = st.text_input("Identificação do poço", value="EXECUTADO_01")
    upload = st.file_uploader("Survey CSV", type=["csv"], help="Colunas aceitas: MD, INC, AZI (ou depth, inclination, azimuth).")
    start_cols = st.columns(3)
    with start_cols[0]:
        ref_tvd = st.number_input("TVD inicial (m)", value=0.0, key="ref_tvd")
    with start_cols[1]:
        ref_ns = st.number_input("Northing inicial (m)", value=0.0, key="ref_ns")
    with start_cols[2]:
        ref_ew = st.number_input("Easting inicial (m)", value=0.0, key="ref_ew")
    if st.button("Adicionar poço de referência", disabled=upload is None):
        try:
            frame = pd.read_csv(upload)
            normalized = {str(c).strip().lower(): c for c in frame.columns}
            def col(*names):
                for name in names:
                    if name in normalized:
                        return normalized[name]
                raise ValueError("CSV deve conter MD, INC e AZI.")
            md = pd.to_numeric(frame[col("md", "depth")], errors="raise").to_numpy()
            inc = pd.to_numeric(frame[col("inc", "inclination")], errors="raise").to_numpy()
            azi = pd.to_numeric(frame[col("azi", "azimuth")], errors="raise").to_numpy()
            trajectory = WellTrajectory(md, inc, azi, north_offset=ref_ns, east_offset=ref_ew)
            trajectory.tvd += ref_tvd
            survey = []
            for i in range(len(md)):
                survey.append({
                    "depth": float(md[i]), "inclination": float(inc[i]), "azimuth": float(azi[i]),
                    "verticalDepth": float(trajectory.tvd[i]), "ns": float(trajectory.north[i]),
                    "ew": float(trajectory.east[i]),
                })
            st.session_state.reference_wells.append({
                "name": well_name.strip(), "coordinate_system": coord_system,
                "vertical_datum": datum, "survey": survey,
            })
            st.success(f"{well_name}: {len(survey)} stations adicionados.")
        except Exception as exc:
            st.error(f"Não foi possível importar o survey: {exc}")
    if st.session_state.reference_wells:
        st.dataframe(pd.DataFrame([
            {"Poço": w["name"], "Stations": len(w["survey"]),
             "MD inicial": w["survey"][0]["depth"], "MD final": w["survey"][-1]["depth"]}
            for w in st.session_state.reference_wells
        ]), use_container_width=True)
        remove_name = st.selectbox("Remover poço", ["—"] + [w["name"] for w in st.session_state.reference_wells])
        if st.button("Remover selecionado", disabled=remove_name == "—"):
            st.session_state.reference_wells = [w for w in st.session_state.reference_wells if w["name"] != remove_name]
            st.rerun()
    else:
        st.info("Nenhum poço de referência cadastrado.")

with tabs[2]:
    st.subheader("Configuração geométrica")
    enable_anti = st.checkbox("Ativar anticolisão como restrição obrigatória", value=True)
    clearance = st.number_input("Afastamento mínimo (m)", min_value=0.0, value=10.0, step=0.5)
    max_step = st.number_input("Passo máximo de amostragem (m)", min_value=0.1, value=2.0, step=0.5)
    chord_error = st.number_input("Erro máximo de corda (m)", min_value=0.001, value=0.02, step=0.005)
    st.caption("A anticolisão atual é geométrica. Não calcula incerteza relativa nem Separation Factor ISCWSA.")
    run = st.button("Gerar e avaliar trajetórias", type="primary", use_container_width=True)

if run:
    try:
        targets = edited_targets.dropna(subset=["name", "tvd", "ns", "ew"]).to_dict("records")
        targets = [{k: v for k, v in item.items() if pd.notna(v)} for item in targets]
        if not targets:
            raise ValueError("Cadastre pelo menos um alvo.")
        methods = {}
        kop_map = {}
        if use_opt:
            methods["Optimum Align"] = {"type": "optimum_align", "params": {"dogleg1": opt_dls1, "dogleg2": opt_dls2}}
            if opt_kop > md0:
                kop_map["Optimum Align"] = opt_kop
        if use_curve:
            methods["Dogleg Curve-Hold"] = {"type": "dogleg_curve_hold", "params": {"dls": curve_dls}}
        if use_hold:
            methods["Hold"] = {"type": "hold", "params": {}, "role": "terminal"}
        if use_slant:
            if slant_hold_max < slant_hold_min:
                raise ValueError("HOLD_LEN máximo deve ser maior ou igual ao mínimo.")
            flags = {"kop": slant_known == "kop", "dls": slant_known == "dls",
                     "inclination": slant_known == "inclination", "hold_len": False}
            methods["Slant"] = {"type": "slant", "role": "terminal", "params": {
                "method_flags": flags, "values": {slant_known: slant_value},
                "hold_lengths": {"min": slant_hold_min, "max": slant_hold_max, "step": slant_hold_step}}}
        if use_nudge:
            methods["Nudge"] = {"type": "nudge", "params": {"dls": nudge_dls}}
        if use_toolface:
            methods["Dogleg Toolface"] = {"type": "dogleg_toolface", "role": "terminal",
                "params": {"tool_face": toolface, "dls": toolface_dls, "extension": toolface_extension}}
        if not methods:
            raise ValueError("Selecione pelo menos um método.")
        config = {
            "last_data": {"depth": md0, "inclination": inc0, "azimuth": azi0,
                          "verticalDepth": tvd0, "ns": ns0, "ew": ew0, "displacement": 0.0},
            "targets": targets,
            "constraints": {"max_dls": max_dls, "max_inclination": max_inc,
                            "position_tolerance": pos_tol, "minimum_extension": 0.0},
            "alignment_tolerance_deg": alignment_tol,
            "max_method_candidates": int(max_candidates),
            "methods": methods,
            "kop_by_method": kop_map,
        }
        if enable_anti:
            if not st.session_state.reference_wells:
                raise ValueError("A anticolisão está ativa, mas nenhum poço de referência foi cadastrado.")
            config["anti_collision"] = {
                "minimum_clearance_m": clearance, "coordinate_system": coord_system,
                "vertical_datum": datum, "max_step_m": max_step,
                "max_chord_error_m": chord_error, "reference_wells": st.session_state.reference_wells,
            }
        with st.spinner("Calculando candidatos e verificando restrições..."):
            result = run_plan(config)
        st.session_state.plan_result = result
        st.session_state.plan_config = config
        st.success("Planejamento concluído.")
    except Exception as exc:
        st.error(f"Falha no planejamento: {exc}")

result = st.session_state.get("plan_result")
if result:
    st.divider()
    st.header("Resultado do planejamento")
    summary = result["summary"]
    k1, k2, k3, k4 = st.columns(4)
    k1.metric("MD final", f'{summary["final_md"]:.2f} m')
    k2.metric("Estações", summary["station_count"])
    k3.metric("Candidatos viáveis", len(result["candidates"]))
    k4.metric("Rejeições", len(result["rejected"]))
    st.write("Métodos selecionados: " + " → ".join(summary["methods"]))

    points = result["best"]["points"]
    trajectory = pd.DataFrame({
        "MD": [p["depth"] for p in points], "TVD": [p["verticalDepth"] for p in points],
        "Northing": [p["ns"] for p in points], "Easting": [p["ew"] for p in points],
        "INC": [p["inclination"] for p in points], "AZI": [p["azimuth"] for p in points],
    })
    g1, g2 = st.columns(2)
    with g1:
        fig = go.Figure()
        fig.add_trace(go.Scatter3d(x=trajectory["Easting"], y=trajectory["Northing"], z=trajectory["TVD"],
                                   mode="lines", name="Projetado", line={"width": 6}))
        for well in st.session_state.reference_wells:
            s = pd.DataFrame(well["survey"])
            fig.add_trace(go.Scatter3d(x=s["ew"], y=s["ns"], z=s["verticalDepth"],
                                       mode="lines", name=well["name"], line={"width": 4}))
        fig.update_layout(title="Trajetórias 3D", scene={"zaxis": {"autorange": "reversed"},
                          "xaxis_title": "Easting (m)", "yaxis_title": "Northing (m)", "zaxis_title": "TVD (m)"},
                          height=560, margin={"l": 0, "r": 0, "t": 45, "b": 0})
        st.plotly_chart(fig, use_container_width=True)
    with g2:
        fig = go.Figure()
        fig.add_trace(go.Scatter(x=trajectory["MD"], y=trajectory["TVD"], mode="lines", name="TVD"))
        fig.update_layout(title="Perfil vertical", xaxis_title="MD (m)", yaxis_title="TVD (m)", height=560)
        st.plotly_chart(fig, use_container_width=True)

    g3, g4 = st.columns(2)
    with g3:
        fig = go.Figure()
        fig.add_trace(go.Scatter(x=trajectory["MD"], y=trajectory["INC"], mode="lines", name="INC"))
        fig.update_layout(title="Inclinação", xaxis_title="MD (m)", yaxis_title="INC (°)", height=350)
        st.plotly_chart(fig, use_container_width=True)
    with g4:
        fig = go.Figure()
        fig.add_trace(go.Scatter(x=trajectory["MD"], y=trajectory["AZI"], mode="lines", name="AZI"))
        fig.update_layout(title="Azimute", xaxis_title="MD (m)", yaxis_title="AZI (°)", height=350)
        st.plotly_chart(fig, use_container_width=True)

    anti = result.get("anti_collision")
    if anti:
        st.subheader("Relatório de anticolisão")
        st.metric("Menor afastamento conservador", f'{anti["clearance_lower_bound_m"]:.2f} m',
                  delta="Aprovado" if anti["valid"] else "Reprovado", delta_color="normal" if anti["valid"] else "inverse")
        st.dataframe(pd.DataFrame(anti["reference_results"]), use_container_width=True)
        st.warning("Aprovação geométrica não equivale a aprovação ISCWSA. Incertezas não foram avaliadas.")
    if result["rejected"]:
        with st.expander("Motivos de rejeição"):
            st.dataframe(pd.DataFrame(result["rejected"]), use_container_width=True)
    with st.expander("Survey da trajetória vencedora"):
        st.dataframe(trajectory, use_container_width=True)
    st.download_button("Baixar resultado JSON", json.dumps(result, ensure_ascii=False, indent=2),
                       file_name="caesar_resultado.json", mime="application/json")
else:
    st.info("Configure os dados nas abas e execute o planejamento para visualizar os resultados.")
