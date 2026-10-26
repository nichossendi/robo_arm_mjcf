import importlib.util
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]

def _load():
    spec = importlib.util.spec_from_file_location("audit_design_doc", REPO_ROOT / "scripts" / "audit_design_doc.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

def test_every_computed_claim_appears_in_design_md():
    m = _load()
    found, missing = m.audit((REPO_ROOT / "docs" / "DESIGN.md").read_text(encoding = "utf-8"))
    assert not missing, f"numbers missing from DESIGN.md: {missing}"
    assert len(found) >= 40

def test_audit_detects_a_changed_number():
    m = _load()
    text = (REPO_ROOT / "docs" / "DESIGN.md").read_text(encoding = "utf-8").replace("0.634", "0.999")
    _, missing = m.audit(text)
    assert ("util dual_shoulder nominal", "0.634") in missing

def test_audit_main_returns_nonzero_for_a_document_without_the_numbers(tmp_path):
    m = _load()
    f = tmp_path / "empty.md"
    f.write_text("nothing here", encoding = "utf-8")
    assert m.main(["--doc", str(f)]) == 1