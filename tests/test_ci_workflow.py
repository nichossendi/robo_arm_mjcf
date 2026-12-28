"""The CI workflow only refers to files that exist and uses the pinned Python version."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORKFLOW = ROOT / ".github" / "workflows" / "tests.yml"

def test_workflow_exists_and_uses_python_3_10():
    text = WORKFLOW.read_text()
    assert 'python-version: "3.10"' in text and "runs-on: ubuntu-24.04" in text
    assert "name: tests" in text and "pull_request" in text

def test_every_script_and_file_it_names_exists():
    text = WORKFLOW.read_text()
    paths = set(re.findall(r"(?:python |^\s+|-r |-- ?)((?:scripts|tests|docs)/[\w./-]+\.(?:py|md))", text, flags = re.M))
    paths |= set(re.findall(r"-r (requirements[\w-]*\.txt)", text))
    paths |= set(re.findall(r"\s(docs/[A-Z_0-9]+\.md)", text))
    assert {"scripts/verify_mujoco.py", "scripts/audit_documents.py", "requirements-dev.txt"} <= paths
    missing = [p for p in sorted(paths) if not (ROOT / p).exists()]
    assert not missing, missing

def test_the_regeneration_step_compares_the_documents_the_scripts_write():
    text = WORKFLOW.read_text()
    for doc in ("BENCHMARK", "ERROR_ANALYSIS", "SIM2REAL_GAP", "CALIBRATION_EXPERIMENT", "INTERACTION_EXPERIMENT"):
        assert f"docs/{doc}.md" in text and (ROOT / "docs" / f"{doc}.md").exists()
    assert "--report-only" in text and "git diff --exit-code" in text