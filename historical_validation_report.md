# Validação histórica de trajetórias

- Poços lidos: **13**
- Surveys aprovados: **4**
- Surveys com divergências: **9**
- Entradas inválidas: **0**
- Erros de execução: **0**

> PASS valida a reconstrução geométrica por Minimum Curvature. Não significa replay completo dos solvers.

| Poço | Tipo | Estações | Alvos | Survey | Comparações divergentes |
|---|---|---:|---:|---|---:|
| 7-MRL-246H-RJS | Horizontal simples | 11 | 2 | FAIL | 2 |
| 7-MRL-245H-RJS | Horizontal Simples | 9 | 2 | FAIL | 5 |
| 7-MRL-241D-RJS | Piloto + Horizontal | 9 | 1 | PASS | 0 |
| 7-MRL-242HP-RJS | Piloto + Horizontal | 7 | 2 | FAIL | 7 |
| 7-RO-182D-RJS | Slant | 7 | 2 | PASS | 0 |
| 8-MLS-246D-RJS | “Vertical” + Slant | 5 | 2 | FAIL | 1 |
| 9-MLS-247DP-RJS | “Vertical” + Slant | 4 | 1 | FAIL | 1 |
| 7-TVD-13D-RJS | Poço em “S” | 7 | 2 | PASS | 0 |
| 7-GLF-31-ESS | Vertical | 4 | 2 | PASS | 0 |
| 7-RO-194H-RJS | Horizontal “complexo” | 16 | 4 | FAIL | 4 |
| 7-RO-190H-RJS | Horizontal “complexo” | 15 | 4 | FAIL | 5 |
| 7-GLF-38H-RJS | Horizontal “complexo” | 12 | 4 | FAIL | 1 |
| 9-RO-196D-RJS | Interceptação | 11 | 2 | FAIL | 1 |

## 7-MRL-246H-RJS

**Métodos:** INITIAL_TIE_LINE, INC_AZI_MD, OPTIMUM_ALIGN, PROJECT_BACK_TVD, DOGLEG_TOOLFACE
**Alvos:** Início_S-MRL-112_v17, Fim_S-MRL-112_v17
- Linha 10.0 (fonte 11): ns: esperado -597.5500, calculado -597.6008, erro 0.0508 (tol. 0.05)
- Linha 11.0 (fonte 12): ns: esperado -808.0000, calculado -808.0644, erro 0.0644 (tol. 0.05)

## 7-MRL-245H-RJS

**Métodos:** INITIAL_TIE_LINE, INC_AZI_MD, OPTIMUM_ALIGN, PROJECT_BACK_TVD, DOGLEG_TOOLFACE
**Alvos:** Início_P1_v24, Fim_P1_v24
- Linha 6.0 (fonte 18): ns: esperado -184.5700, calculado -184.6224, erro 0.0524 (tol. 0.05)
- Linha 7.0 (fonte 19): ns: esperado -215.0000, calculado -215.0518, erro 0.0518 (tol. 0.05)
- Linha 8.0 (fonte 20): ns: esperado -241.7400, calculado -241.7941, erro 0.0541 (tol. 0.05)
- Linha 9.0 (fonte 21): ns: esperado -427.9200, calculado -427.9859, erro 0.0659 (tol. 0.05); ew: esperado 920.5400, calculado 920.4822, erro 0.0578 (tol. 0.05)

## 7-MRL-241D-RJS

**Métodos:** INITIAL_TIE_LINE, INC_AZI_MD, DOGLEG_TOOLFACE, INC_AZI_MD
**Alvos:** Entrada_SMRL99_Piloto_v3

## 7-MRL-242HP-RJS

**Métodos:** INITIAL_TIE_LINE, DOGLEG_TOOLFACE, OPTIMUM_ALIGN, DOGLEG_TOOLFACE
**Alvos:** Entrada_SMRL99_v10, Saída_SMRL99_v10
- Linha 1.0 (fonte 31): vsec: esperado 240.8600, calculado 223.6018, erro 17.2582 (tol. 0.1)
- Linha 2.0 (fonte 32): vsec: esperado 263.8600, calculado 246.3962, erro 17.4638 (tol. 0.1)
- Linha 3.0 (fonte 33): vsec: esperado 320.1400, calculado 302.5488, erro 17.5912 (tol. 0.1)
- Linha 4.0 (fonte 34): vsec: esperado 364.3500, calculado 347.1430, erro 17.2070 (tol. 0.1)
- Linha 5.0 (fonte 35): vsec: esperado 639.1200, calculado 624.7254, erro 14.3946 (tol. 0.1)
- Linha 6.0 (fonte 36): vsec: esperado 689.4700, calculado 675.6518, erro 13.8182 (tol. 0.1)
- Linha 7.0 (fonte 37): vsec: esperado 1045.8000, calculado 1036.0925, erro 9.7075 (tol. 0.1)

## 7-RO-182D-RJS

**Métodos:** INITIAL_TIE_LINE, HOLD_TVD, SLANT, DOGLEG_TOOLFACE
**Alvos:** P1-33_AlvoIN_v17, P1-33_AlvoOUT_v17

## 8-MLS-246D-RJS

**Métodos:** INITIAL_TIE_LINE, INC_AZI_MD, DOGLEG_TOOLFACE, DOGLEG_CURVE
**Alvos:** Objetivo_IM2_v5, Final Slant_IM2_v5
- Linha 3.0 (fonte 47): turn: esperado 7.8000, calculado 0.0000, erro 7.8000 (tol. 0.03)

## 9-MLS-247DP-RJS

**Métodos:** INITIAL_TIE_LINE, INC_AZI_MD, DOGLEG_TOOLFACE
**Alvos:** Objetivo_Perna Exp_IM2_v4
- Linha 4.0 (fonte 53): tvd: esperado 4497.0000, calculado 4496.9454, erro 0.0546 (tol. 0.05)

## 7-TVD-13D-RJS

**Métodos:** INITIAL_TIE_LINE, INC_AZI_MD, OPTIMUM_ALIGN, PROJECT_BACK_TVD, HOLD_TVD
**Alvos:** Entrada_TVD-13D_v8, Saída_TVD-13D_v8

## 7-GLF-31-ESS

**Métodos:** INITIAL_TIE_LINE, HOLD_TVD
**Alvos:** Objetivo1, Objetivo2

## 7-RO-194H-RJS

**Métodos:** INITIAL_TIE_LINE, HOLD_TVD, HOLD_MD, INC_AZI_MD, OPTIMUM_ALIGN, PROJECT_BACK_TVD, OPTIMUM_ALIGN, DOGLEG_TOOLFACE
**Alvos:** P3-5_Alvo1_v13_ajust, P3-5_Alvo2_v13, P3-5_Alvo3_v13, P3-5_Alvo4_v13_ajust
- INCONSISTÊNCIA NA FONTE: Linha 73: turn informado (-0.3040) em trecho de build sem mudança de azimute; esperado geometricamente próximo de zero.
- INCONSISTÊNCIA NA FONTE: Linha 76: turn informado (-0.0320) em trecho de build sem mudança de azimute; esperado geometricamente próximo de zero.
- Linha 9.0 (fonte 73): dls: esperado 2.5000, calculado 2.0690, erro 0.4310 (tol. 0.03); tface: esperado -6.6100, calculado 0.0000, erro 6.6100 (tol. 0.1); build: esperado 2.4570, calculado 2.0690, erro 0.3880 (tol. 0.03)
- Linha 12.0 (fonte 76): tface: esperado -0.7300, calculado 0.0000, erro 0.7300 (tol. 0.1)

## 7-RO-190H-RJS

**Métodos:** INITIAL_TIE_LINE, INC_AZI_MD, HOLD_MD, INC_AZI_MD, OPTIMUM_ALIGN, PROJECT_BACK_TVD, OPTIMUM_ALIGN, DOGLEG_CURVE
**Alvos:** P4-16_v8_Alvo2, P4-16_v8_Alvo3, P4-16_v8_Alvo4, P4-16_v8_Alvo5
- Linha 12.0 (fonte 92): dls: esperado 3.0000, calculado 0.0000, erro 3.0000 (tol. 0.03); tface: esperado -134.3900, calculado 0.0000, erro 134.3900 (tol. 0.1); build: esperado -2.0990, calculado 0.0000, erro 2.0990 (tol. 0.03); turn: esperado -2.1440, calculado 0.0000, erro 2.1440 (tol. 0.03)
- Linha 14.0 (fonte 94): tface: esperado 45.6100, calculado 45.4830, erro 0.1270 (tol. 0.1)

## 7-GLF-38H-RJS

**Métodos:** INITIAL_TIE_LINE, INC_AZI_MD, DOGLEG_TOOLFACE, HOLD_VSEC
**Alvos:** PC1_AC_v11, IN_HORIZONTAL_V4, PC2_AC_v11, OUT_HORIZONTAL_V4
- Linha 2.0 (fonte 97): tface: esperado -180.0000, calculado 0.0000, erro 180.0000 (tol. 0.1)

## 9-RO-196D-RJS

**Métodos:** INITIAL_TIE_LINE, HOLD_MD, INC_AZI_MD, OPTIMUM_ALIGN, PROJECT_BACK_CL, OPTIMUM_ALIGN, PROJECT_BACK_CL
**Alvos:** WWC 2750 (XP 3m CTC), WWC 2915 (soft touch)
- Linha 8.0 (fonte 115): tface: esperado 180.0000, calculado 0.0000, erro 180.0000 (tol. 0.1)
