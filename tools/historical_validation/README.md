# Validação histórica de trajetórias

## Execução

1. Salve os dados tabulados (a tabela enviada na conversa) em `historical_trajectories.tsv`.
2. Mantenha os cabeçalhos originais, separados por TAB.
3. Na raiz do repositório, execute:

```bash
python -m pip install -e .
python tools/historical_validation/validate_trajectory_history.py historical_trajectories.tsv
```

O comando gera `historical_validation_report.md` e `historical_validation_report.json`.

## O que o teste faz

- Separa e identifica os poços.
- Preserva o tipo informado no documento.
- Resolve `(ditto)` herdando o método explícito anterior.
- Identifica a sequência de métodos e os alvos nomeados.
- Reconstrói cada survey com o `WellTrajectory` oficial do projeto (Minimum Curvature).
- Compara MD, INC, AZI, TVD, NS, EW, V.Sec, DLS, T.Face, Build e Turn.
- Reporta cada divergência por poço, estação, campo, valor esperado, valor calculado e tolerância.
- Retorna código de saída diferente de zero quando há divergências ou dados inválidos.

## Limite importante: replay dos solvers

A tabela contém estações calculadas e rótulos de métodos, mas não contém todos os parâmetros originais de entrada de cada solver. Por exemplo, OPT AL DLS exige dois DLS de curva e orientação final; Slant exige flags e parâmetros conhecidos; Dogleg Toolface exige toolface, DLS e extensão. Esses dados não podem ser deduzidos univocamente apenas das colunas exportadas.

Por isso, este primeiro teste faz **replay geométrico do survey**, que permite verificar se MD/INC/AZI reproduzem as coordenadas e os atributos derivados. O relatório deixa explícito que isso não certifica a reexecução dos solvers. Para habilitar o replay integral, será necessário acrescentar uma aba/arquivo de parâmetros de método por trecho, sem inventar valores ausentes.

## Tolerâncias

As tolerâncias estão no início do script, agrupadas em `TOLERANCES`. Foram escolhidas para absorver arredondamentos típicos de tabelas de engenharia, não para ocultar divergências. Ajuste-as somente após conferir a precisão da fonte.
