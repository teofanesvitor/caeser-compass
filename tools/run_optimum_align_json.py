"""Executa diretamente o cálculo Optimum Align a partir de um JSON e imprime o resultado."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

from caesar.methods.optimum_align import calculate_optimum_align


def run_json(input_path: str | Path) -> list[dict[str, Any]]:
    """Carrega o JSON, chama calculate_optimum_align e retorna as estações calculadas."""
    path = Path(input_path)
    with path.open("r", encoding="utf-8") as file:
        params = json.load(file)

    result = calculate_optimum_align(params)
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description="Executa Optimum Align usando parâmetros de um JSON.")
    parser.add_argument("input", help="Caminho do JSON de entrada")
    args = parser.parse_args()
    run_json(args.input)


if __name__ == "__main__":
    main()
