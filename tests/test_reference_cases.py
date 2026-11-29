"""Fast integrity checks for the trajectory examples catalog.

These tests intentionally validate metadata only. They do not run trajectory
solvers: the source document's tables are embedded as low-resolution images,
so numeric inputs must be transcribed and reviewed before regression use.
"""
import json
from pathlib import Path


CATALOG = Path(__file__).parents[1] / "examples" / "reference_cases.json"


def test_reference_catalog_has_all_documented_cases():
    data = json.loads(CATALOG.read_text(encoding="utf-8"))
    cases = data["cases"]

    assert len(cases) == 13
    assert len({case["well"] for case in cases}) == len(cases)
    assert all(case["well"] and case["trajectory_type"] for case in cases)


def test_reference_catalog_preserves_document_classification():
    data = json.loads(CATALOG.read_text(encoding="utf-8"))
    by_well = {case["well"]: case for case in data["cases"]}

    assert by_well["7-MRL-246H-RJS"]["classification_code"] == "H"
    assert by_well["7-MRL-241D-RJS"]["classification_code"] == "D"
    assert by_well["7-MRL-242HP-RJS"]["classification_code"] == "HP"
    assert by_well["9-MLS-247DP-RJS"]["classification_code"] == "DP"
    assert by_well["7-GLF-31-ESS"]["classification_code"] is None
    assert by_well["9-RO-196D-RJS"]["trajectory_type"] == "interceptação"


def test_untranscribed_engineering_data_is_not_fabricated():
    data = json.loads(CATALOG.read_text(encoding="utf-8"))

    for case in data["cases"]:
        assert "targets" not in case
        assert "target_count" not in case
        assert "method_sequence" not in case
