"""Enforce the dependency rule so the codebase cannot drift into spaghetti.

    contracts            -> contracts (+ stdlib only)
    backbone             -> contracts, backbone
    extensions.<name>    -> contracts, extensions.<name>   (never another extension)
    ground               -> contracts, backbone, ground     (a mesh node; loads extensions by name)
    design               -> contracts, design               (drone models, aerodynamics; reads
                                                             extension manifests by name)
    sim                  -> contracts, backbone, ground, design, sim
                                                            (extensions load by name at runtime)
"""

from __future__ import annotations

import ast
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src"
PKG = SRC / "swarmnet"


def _module_name(path: Path) -> str:
    rel = path.relative_to(SRC).with_suffix("")
    parts = list(rel.parts)
    if parts[-1] == "__init__":
        parts.pop()
    return ".".join(parts)


def _imports(path: Path) -> list[str]:
    mod = _module_name(path)
    is_pkg = path.name == "__init__.py"
    base = mod.split(".") if is_pkg else mod.split(".")[:-1]
    out = []
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"), str(path))):
        if isinstance(node, ast.Import):
            out += [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                anchor = base[: len(base) - (node.level - 1)]
                target = ".".join(anchor + ([node.module] if node.module else []))
                out.append(target)
            elif node.module:
                out.append(node.module)
    return out


def _layer(mod: str) -> str:
    parts = mod.split(".")
    if len(parts) < 2:
        return "root"
    if parts[1] == "extensions" and len(parts) > 2:
        return f"extensions.{parts[2]}"
    return parts[1]


def _allowed(src_layer: str) -> set[str]:
    if src_layer == "contracts":
        return {"contracts"}
    if src_layer == "backbone":
        return {"contracts", "backbone"}
    if src_layer.startswith("extensions."):
        return {"contracts", src_layer}
    if src_layer == "ground":
        return {"contracts", "backbone", "ground"}
    if src_layer == "design":
        return {"contracts", "design"}
    if src_layer == "sim":
        return {"contracts", "backbone", "ground", "design", "sim"}
    if src_layer == "root":
        return {"root"}
    raise AssertionError(f"unknown layer {src_layer!r}: add it to the dependency rule first")


def test_dependency_rule() -> None:
    violations = []
    for path in PKG.rglob("*.py"):
        src_layer = _layer(_module_name(path))
        for imp in _imports(path):
            if imp.split(".")[0] != "swarmnet":
                continue
            dst = _layer(imp)
            if dst == "root":
                continue
            if dst not in _allowed(src_layer):
                violations.append(f"{path.relative_to(SRC)}: {src_layer} -> {imp}")
    assert not violations, "dependency rule violated:\n" + "\n".join(violations)


# The only third-party imports allowed in core layers: each one confined to a single file,
# approved by the project owner and justified by an ADR. Do not add entries without both.
THIRD_PARTY_EXCEPTIONS = {
    "swarmnet/backbone/comms/security.py": {"cryptography"},  # docs/adr/0004-crypto-dependency.md
}


def test_core_layers_are_stdlib_only() -> None:
    """contracts, backbone, ground and design must run on a bare computer (no pip installs)."""
    bad = []
    for layer in ("contracts", "backbone", "ground", "design"):
        for path in (PKG / layer).rglob("*.py"):
            allowed = THIRD_PARTY_EXCEPTIONS.get(path.relative_to(SRC).as_posix(), set())
            for imp in _imports(path):
                top = imp.split(".")[0]
                if top not in sys.stdlib_module_names and top != "swarmnet" and top not in allowed:
                    bad.append(f"{path.relative_to(SRC)}: {imp}")
    assert not bad, "third-party imports in core layers:\n" + "\n".join(bad)


def test_third_party_exceptions_stay_narrow() -> None:
    """Every exception must point at a file that exists and an ADR that exists."""
    root = SRC.parent
    for rel in THIRD_PARTY_EXCEPTIONS:
        assert (SRC / rel).is_file(), f"exception for missing file {rel}"
    assert (root / "docs" / "adr" / "0004-crypto-dependency.md").is_file()


def test_rule_catches_violation(tmp_path: Path) -> None:
    """Guard against the checker silently passing everything."""
    assert "extensions.hello" not in _allowed("extensions.other")
    assert "extensions.hello" not in _allowed("backbone")
    assert "backbone" not in _allowed("extensions.hello")
    assert "extensions.hello" not in _allowed("ground")
    assert "ground" not in _allowed("backbone")
    assert "design" not in _allowed("backbone")  # drones never load the design tools
    assert "backbone" not in _allowed("design")
