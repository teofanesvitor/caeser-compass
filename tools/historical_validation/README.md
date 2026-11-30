# Validação histórica de trajetórias

## Planilha de entrada

O runner aceita diretamente arquivos **Excel (.xlsx/.xlsm)**, além de CSV e TSV.

- Nome recomendado da aba: `Trajetorias`.
- Se essa aba não existir, será usada a aba ativa.
- A primeira linha deve conter os cabeçalhos originais da tabela.
- Cada linha seguinte representa uma estação do survey.
- Não mescle células no cabeçalho nem nas linhas de dados.
- Mantenha os nomes dos poços, métodos e alvos; células vazias continuam vazias.
- Colunas numéricas devem conter números do Excel, não texto com unidades.

## Execução com Excel

Na raiz do repositório:

```bash
python -m pip install -e ".[historical]"
python tools/historical_validation/validate_trajectory_history.py historico_trajetorias.xlsx
```

Para escolher uma aba com outro nome:

```bash
python tools/historical_validation/validate_trajectory_history.py historico_trajetorias.xlsx --sheet "Dados"
```

Também continua possível usar TSV/CSV:

```bash
python tools/historical_validation/validate_trajectory_history.py historical_trajectories.tsv
```

O comando gera `historical_validation_report.md` e `historical_validation_report.json`.

## O que o teste faz

- Separa e identifica os poços e preserva o tipo informado no documento.
- Resolve `(ditto)` herdando o método explícito anterior.
- Interpreta Tie Line apenas como linha inicial; Straight MD/TVD/VSec como variantes de Hold; e Back to TVD/CL como Project Back vinculado ao Optimum Align.
- Agrupa operações em trechos e identifica alvos distintos, ordem e estações/coordenadas.
- Extrai INC/DLS observados nas curvas Slant e os dois DLS distintos do trecho Optimum Align, quando presentes.
- Reconstrói cada survey com `WellTrajectory` (Minimum Curvature).
- Compara MD, INC, AZI, TVD, NS, EW, V.Sec, DLS, T.Face, Build e Turn.
- Reporta divergências por poço, estação, campo, valor esperado, valor calculado e tolerância.

## Limite importante: replay dos solvers

A tabela contém estações calculadas e rótulos de métodos, mas pode não conter todos os parâmetros originais de entrada de cada solver. Portanto, o primeiro teste faz **replay geométrico do survey**. Um PASS significa que a reconstrução por Minimum Curvature reproduziu as estações dentro das tolerâncias; não certifica, por si só, a reexecução integral de cada solver.

## Tolerâncias

As tolerâncias estão no início do script, agrupadas em `TOLERANCES`. Ajuste-as somente após conferir a precisão da fonte.
