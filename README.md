# Caesar Compass — Directional Trajectory Planner

Projeto Python independente para geração, avaliação e comparação de trajetórias direcionais.

## Objetivo

Selecionar a trajetória completa de menor MD final entre as combinações que atingem todos os alvos na ordem definida e respeitam as restrições do projeto.

## Estrutura

- `caesar/core/trajectory.py`: Minimum Curvature e funções geométricas.
- `caesar/planner/kop.py`: preparação do estado físico no KOP.
- `caesar/planner/anti_collision.py`: validação geométrica de afastamento 3D contra múltiplos poços.
- `caesar/planner/multi_target.py`: planejamento sequencial multialvo e alinhamento geométrico.
- `caesar/planner/`: geração, validação e seleção de candidatos.
- `caesar/methods/`: métodos de construção de trajetória.
- `tests/`: testes automatizados.
- `app.py`: interface web Streamlit para planejamento e análise.

## Interface web

A interface permite cadastrar alvos em sequência, importar surveys de poços executados em CSV (MD/INC/AZI), reconstruir suas coordenadas por Minimum Curvature, configurar métodos e restrições, executar o planejador e visualizar as trajetórias em 3D e os perfis de TVD, INC e AZI. O relatório de anticolisão mostra o afastamento mínimo conservador para cada poço de referência.

### Executar localmente

```bash
python -m pip install -e ".[ui]"
streamlit run app.py
```

A interface é local por padrão. Para publicar na web, o repositório pode ser conectado a um serviço de hospedagem compatível com Streamlit.

**Limitação importante:** a anticolisão implementada nesta etapa é geométrica. Não calcula incerteza relativa, Separation Factor ou avaliação ISCWSA. Os resultados não substituem uma análise operacional de risco.

## Regras do planejamento multialvo

1. Os alvos são interceptados na ordem recebida.
2. O trecho seguinte começa no estado físico completo do trecho anterior.
3. Ao atingir um alvo intermediário, a tangente (INC/AZI) deve apontar geometricamente para o próximo alvo.
4. O Optimum Align recebe a posição do alvo atual e a orientação calculada em direção ao próximo alvo.
5. O KOP não é parâmetro do Optimum Align. Configure `kop_by_method={"Optimum Align": kop_md}` em `MultiTargetPlanner.plan`; o planejador projeta o estado até o KOP, registra o Hold na trajetória e chama o solver com o estado preparado.
6. A otimização compara combinações completas de métodos e seleciona o menor MD final.
7. O último alvo pode usar uma estratégia terminal independente.
8. A continuidade entre segmentos é verificada em MD, TVD, NS, EW, INC e AZI.

## Anticolisão

A anticolisão é uma restrição obrigatória para cada candidato quando a configuração `anti_collision` é fornecida. A geometria é amostrada ao longo de cada intervalo de survey. Quando INC/AZI estão disponíveis em todos os stations, a posição intermediária é integrada pela curva Minimum Curvature. A menor distância é calculada entre segmentos 3D finitos e a aprovação usa um limite conservador que considera o erro de discretização.

O limite conservador reduz o risco de falso aceite por discretização, mas continua sendo uma aproximação numérica; não equivale a uma solução contínua certificada nem a uma análise ISCWSA.

Todos os poços devem usar o mesmo sistema de coordenadas, datum vertical e unidades (metros). A interface reconstrói os surveys de referência a partir de MD/INC/AZI e da posição inicial informada. A referência espacial e os offsets devem ser consistentes com o poço planejado.

Dados opcionais de incerteza podem ser preservados, mas ainda não são propagados nem usados para calcular Separation Factor. Não se deve interpretar a verificação geométrica como avaliação completa de risco de colisão.

## Executar por JSON

O planejador também pode ser executado sem interface:

```bash
python -m pip install -e ".[dev]"
python -m caesar examples/multitarget_example.json -o resultado.json
pytest
```

Consulte `examples/multitarget_example.json` para um exemplo de configuração multialvo e busca automática de parâmetros.

## Convenções

Azimute em graus: 0° = Norte, sentido horário. Coordenadas: NS positivo para Norte; EW positivo para Leste. MD/TVD/coordenadas em metros; DLS em °/30 m.


## Casos de referência e estratégia de testes

`examples/reference_cases.json` cataloga os 13 poços identificados no documento de exemplos. O catálogo preserva as classificações e descrições legíveis, sem inventar coordenadas, contagem de alvos ou métodos quando a tabela rasterizada não permite transcrição confiável.

Os testes rápidos (`pytest -q`) validam a integridade desse catálogo e executam testes unitários/sintéticos dos métodos e do planejador. Eles **não** executam varreduras extensas de parâmetros para cada poço.

Quando os dados numéricos de cada tabela forem transcritos e revisados, os cenários completos serão adicionados como testes de regressão de referência, com marcador próprio e execução separada. As simulações de busca/otimização não entrarão na suíte padrão. Assim, a suíte comum permanece rápida e determinística.
