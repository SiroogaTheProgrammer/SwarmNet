"""Balance sheet: CG by first moments, exact fixes, and the CLI."""

from __future__ import annotations

import dataclasses
import json
import subprocess
import sys
from pathlib import Path

import pytest

from swarmnet.design import balance as bal
from swarmnet.design.model import Fleet

ROOT = Path(__file__).resolve().parents[1]
FLEET = Fleet.load(ROOT / "fleet")


@pytest.fixture(scope="module", params=["TWX", "QPX"])
def model(request):
    return FLEET.latest(request.param)


def test_cg_is_the_first_moment_of_the_items(model):
    b = bal.balance(model)
    m = sum(i.kg for i in model.mass_items)
    x = sum(i.kg * i.x for i in model.mass_items) / m
    assert b["mass_kg"] == pytest.approx(m)
    assert b["cg_x"] == pytest.approx(x)
    assert sum(r["share"] for r in b["items"]) == pytest.approx(0, abs=1e-9)  # moments about the CG
    assert b["static_margin"] == pytest.approx((b["x_np"] - x) / b["mac"])


def test_moving_the_battery_as_told_lands_on_the_target_margin(model):
    b = bal.balance(model, 0.10)
    fix = next(f for f in b["fixes"] if f["kind"] == "move")
    moved = bal.with_positions(model, {fix["item"]: fix["to_x"]})
    after = bal.balance(moved, 0.10)
    # the fix assumes the neutral point stays put; analyse() takes moments about the CG, and its
    # fuselage term moves the neutral point by micrometres when the CG moves, hence 1e-3
    assert after["static_margin"] == pytest.approx(0.10, abs=1e-3)
    assert after["x_np"] == pytest.approx(b["x_np"], abs=1e-4)


def test_ballast_as_told_lands_on_the_target_margin(model):
    b = bal.balance(model, 0.10)
    fix = next(f for f in b["fixes"] if f["kind"] == "ballast")
    m, cg = b["mass_kg"], b["cg_x"]
    cg2 = (m * cg + fix["kg"] * fix["x"]) / (m + fix["kg"])
    assert (b["x_np"] - cg2) / b["mac"] == pytest.approx(0.10, abs=1e-9)


def test_only_removable_items_are_dropped(model):
    b = bal.balance(model)
    removable = {c.name or c.id for c in model.components} | {bal.battery_name(model)}
    assert b["drops"] and all(d["without"] in removable for d in b["drops"])
    # the battery is the biggest single shift on these designs, and taking it out moves the CG aft
    first = b["drops"][0]
    assert first["without"] == bal.battery_name(model) and first["shift_mm"] > 0


def test_nose_heavy_and_tail_heavy_are_named():
    m = FLEET.latest("TWX")
    b = bal.balance(m)
    lo, hi = b["cg_range"]
    nose = dataclasses.replace(m.battery, x=m.battery.x - 0.2)
    assert bal.balance(dataclasses.replace(m, battery=nose))["status"] == "nose-heavy"
    tail = dataclasses.replace(m.battery, x=m.battery.x + 0.25)
    assert bal.balance(dataclasses.replace(m, battery=tail))["status"] in ("tail-heavy", "unstable")
    assert lo < hi


def test_cli_balance_json_and_move():
    m = FLEET.latest("TWX")
    name = bal.battery_name(m)
    run = lambda *a: subprocess.run(  # noqa: E731
        [sys.executable, "-m", "swarmnet.design", "balance", "TWX", "--json", *a],
        capture_output=True,
        text=True,
        check=True,
        cwd=ROOT,
    )
    base = json.loads(run().stdout)
    moved = json.loads(run("--move", f"{name}={m.battery.x + 0.01}").stdout)
    expect = m.battery.kg * 0.01 / base["mass_kg"]
    assert moved["cg_x"] - base["cg_x"] == pytest.approx(expect, abs=1e-9)


def test_cli_balances_an_uploaded_mesh(tmp_path):
    # a 100 x 40 x 20 mm closed box, ASCII STL in mm, plus a 0.2 kg battery 10 mm from the nose

    lo, hi = (0.0, -20.0, -10.0), (100.0, 20.0, 10.0)
    c = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    lines = ["solid box"]
    for a, b, cc, d in quads:
        for t in ((a, b, cc), (a, cc, d)):
            lines += ["facet normal 0 0 0", "outer loop"]
            lines += [f"vertex {c[i][0]} {c[i][1]} {c[i][2]}" for i in t]
            lines += ["endloop", "endfacet"]
    stl = tmp_path / "box.stl"
    stl.write_text("\n".join(lines + ["endsolid box"]), encoding="utf-8")
    out = subprocess.run(
        [
            sys.executable,
            "-m",
            "swarmnet.design",
            "balance",
            "--mesh",
            str(stl),
            "--solid",
            "--point",
            "battery=0.2@0.01",
            "--json",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    d = json.loads(out.stdout)
    frame = d["mass_kg"] - 0.2
    assert frame > 0
    # first moment: box centroid at 50 mm, battery at 10 mm
    assert d["cg_m"][0] == pytest.approx((frame * 0.05 + 0.2 * 0.01) / d["mass_kg"], rel=1e-6)
    assert d["cg_m"][1] == pytest.approx(0.0, abs=1e-9)
    assert d["parts"][0]["vertices"], "the app draws the silhouette from these"
