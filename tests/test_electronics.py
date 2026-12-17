"""Tests for the pure-stdlib aircraft electronics & wiring harness generator."""

from __future__ import annotations

import csv
import dataclasses
import io
import json
import xml.etree.ElementTree as ET
from pathlib import Path

from swarmnet.design import actuate
from swarmnet.design.composer import compose
from swarmnet.design.electronics import (
    DYNAMIC_ACTIONS,
    _select_awg,
    assign_pin,
    evaluate_action,
    generate_electronics,
    harness_3d,
    harness_paths,
    main,
)
from swarmnet.design.model import Fleet, MassItem

FLEET_DIR = Path(__file__).resolve().parent.parent / "fleet"


def test_all_fleet_models_generate_clean_electronics():
    fleet = Fleet.load(FLEET_DIR)
    assert fleet.models, "expected fleet models"
    for code in sorted(fleet.models):
        model = fleet.latest(code)
        design = generate_electronics(model)
        assert design.codename == code
        assert design.pack.cells >= 2
        assert design.pack.nominal_v > design.pack.min_v > 0
        assert design.pack.capacity_ah > 0
        assert design.harness_mass_g > 0
        assert design.electronics_mass_g > design.harness_mass_g
        assert any(r.name == "VBAT" for r in design.rails)
        assert any(r.name == "5V_FC" for r in design.rails)
        vbat = next(r for r in design.rails if r.name == "VBAT")
        assert abs(vbat.cruise_a - design.pack.cruise_current_a) <= 1.0
        # No PWM or UART overflows on any fleet model
        overflow = [f for f in design.findings if f.code in ("ERC_PWM_OVERFLOW", "ERC_UART_OVERFLOW")]
        assert not overflow, overflow
        # Phase RMS current must always meet or exceed DC ESC input current
        by_net = {w.net: w for w in design.wires}
        for w in design.wires:
            if w.net.startswith("PHASE_M"):
                idx = w.net.removeprefix("PHASE_M")
                dc = by_net.get(f"VBAT_ESC{idx}")
                if dc is not None:
                    assert w.current_a >= dc.current_a


def test_twx_twin_wing_motors_and_nacelle_routing():
    fleet = Fleet.load(FLEET_DIR)
    twx = fleet.latest("TWX")
    design = generate_electronics(twx)
    motors = [d for d in design.devices if d.category == "motor"]
    escs = [d for d in design.devices if d.category == "esc"]
    assert len(motors) == 2
    assert len(escs) == 2
    # Motors sit out on symmetric wing nacelles (y = +/- ~0.35 m), not centreline
    assert abs(motors[0].y) > 0.25 and abs(motors[1].y) > 0.25
    assert motors[0].y * motors[1].y < 0
    vbat_escs = [w for w in design.wires if w.net.startswith("VBAT_ESC")]
    assert len(vbat_escs) == 2
    assert all(w.length_m >= 0.40 for w in vbat_escs)
    # Public harness_paths() API matches geometry frame
    paths = harness_paths(twx)
    assert len(paths) == len(design.wires)
    assert all(len(p["points"]) >= 2 for p in paths)


def test_quadplane_pinout_rails_loaded_empty_c_rate_error():
    fleet = Fleet.load(FLEET_DIR)
    qpx = fleet.latest("QPX")
    design = generate_electronics(qpx)
    assert design.redundancy == "dual"
    assert design.pack.cells == 6
    assert design.pack.chemistry == "li-ion"
    assert design.pack.min_v == 18.0
    # Worst-case loaded-empty discharge > 16 C on 10 Ah Li-ion must be an ERROR
    assert design.pack.peak_c_rate >= 15.0
    c_errs = [f for f in design.findings if f.code == "ERC_C_RATE" and f.level == "error"]
    assert c_errs, design.findings
    av_warns = [f for f in design.findings if f.code == "ERC_AVIONICS_W" and f.level == "warning"]
    assert av_warns, design.findings

    rail_names = {r.name for r in design.rails}
    assert {"VBAT", "5V_FC", "5V_SERVO", "12V_COMPUTE"} <= rail_names
    pwm_pins = [p for p in design.pinout if p.port.startswith("PWM")]
    assert len(pwm_pins) == 11
    assert any(p.port == "CAN1" and p.target_ref == "GNSS2" for p in design.pinout)

    params = design.to_ardupilot_params()
    assert "Q_ENABLE,1" in params
    assert "SERVO1_FUNCTION,33" in params
    assert "SERVO5_FUNCTION,70" in params
    assert "BATT_CAPACITY,10000" in params


def test_undersized_onboard_esc_triggers_erc_error():
    fleet = Fleet.load(FLEET_DIR)
    stx = fleet.latest("STX")
    # Replace ESC mass entry with a deliberately undersized 10 A ESC
    bad_masses = tuple(
        MassItem("10 A ESC", m.kg, m.x, m.z) if "esc" in m.name.lower() else m for m in stx.masses
    )
    bad_model = dataclasses.replace(stx, masses=bad_masses)
    design = generate_electronics(bad_model)
    assert any(f.code == "ERC_ESC_RATING" and f.level == "error" for f in design.findings)


def test_flying_wing_elevon_mapping():
    fleet = Fleet.load(FLEET_DIR)
    flx = fleet.latest("FLX")
    design = generate_electronics(flx)
    params = design.to_ardupilot_params()
    assert "SERVO2_FUNCTION,77" in params
    assert "SERVO3_FUNCTION,78" in params
    assert "Q_ENABLE" not in params


def test_composed_architectures_and_public_harness_3d():
    for arch in ("conventional", "v_tail", "canard", "quadplane", "flying_wing", "delta"):
        model = compose(arch, codename="TST", span_m=1.6, payload_kg=0.3)
        design = generate_electronics(model)
        h3 = harness_3d(design)
        assert len(h3["bundles"]) == len(design.wires)
        assert len(h3["boards"]) == len(design.devices)
        for bundle in h3["bundles"]:
            assert len(bundle["waypoints"]) >= 2


def test_awg_sizing_scales_with_current_and_length():
    awg_small, _, pct_small, _, _ = _select_awg(2.0, 0.25, 12.0, 2.0)
    awg_big, _, pct_big, _, _ = _select_awg(45.0, 0.40, 22.2, 2.0)
    awg_long, _, pct_long, _, _ = _select_awg(20.0, 1.50, 11.1, 2.0)
    assert awg_big < awg_small
    assert awg_long <= awg_big or pct_long <= 2.0
    assert pct_small <= 2.0
    assert pct_big <= 2.0


def test_svg_netlist_and_bom_exports_are_well_formed():
    fleet = Fleet.load(FLEET_DIR)
    design = generate_electronics(fleet.latest("FWX"))

    svg = design.to_svg()
    root = ET.fromstring(svg)
    assert root.tag.endswith("svg")
    assert "FWX" in svg

    netlist = design.to_kicad_netlist()
    assert netlist.startswith('(export (version "E")')
    assert "(components" in netlist
    assert "(nets" in netlist
    assert netlist.count("(") == netlist.count(")")

    bom_csv = design.to_bom_csv()
    rows = list(csv.DictReader(io.StringIO(bom_csv)))
    refs = {r["ref"] for r in rows}
    assert {"BAT1", "PM1", "PDB1", "FC1"} <= refs
    assert any(r.startswith("HARN") for r in refs)


def test_cli_json_and_export_dir(tmp_path, capsys):
    rc = main(["FWX", "--fleet", str(FLEET_DIR), "--json", "--export-dir", str(tmp_path)])
    assert rc == 0
    captured = capsys.readouterr()
    data = json.loads(captured.out)
    assert data["codename"] == "FWX"
    assert data["summary"]["wire_count"] == len(data["wires"])

    rev = int(data["revision"])
    stem = f"fwx-rev{rev:03d}"
    expected = [
        f"{stem}-electronics.json",
        f"{stem}-schematic.svg",
        f"{stem}-netlist.net",
        f"{stem}-bom.csv",
        f"{stem}-ardupilot.param",
    ]
    for fname in expected:
        p = tmp_path / fname
        assert p.is_file() and p.stat().st_size > 100


def test_assign_pin_updates_params_and_detects_conflicts():
    fleet = Fleet.load(FLEET_DIR)
    fwx = fleet.latest("FWX")
    base = generate_electronics(fwx)
    # Reassign SRV1 from PWM2 to PWM9 -> param updates from SERVO2_FUNCTION to SERVO9_FUNCTION
    moved = assign_pin(base, "SRV1", "PWM9")
    srv1_pin = next(p for p in moved.pinout if p.target_ref == "SRV1")
    assert srv1_pin.port == "PWM9"
    assert srv1_pin.ardupilot_param.startswith("SERVO9_FUNCTION=")
    assert "SERVO9_FUNCTION,4" in moved.to_ardupilot_params()
    assert not any(f.code == "ERC_PIN_CONFLICT" for f in moved.findings)

    # Assigning two devices to the same PWM port must trigger ERC_PIN_CONFLICT error
    conflict = assign_pin(moved, "SRV2", "PWM9")
    assert any(f.code == "ERC_PIN_CONFLICT" and f.level == "error" for f in conflict.findings)

    # pin_overrides kwarg applies cleanly
    overridden = generate_electronics(fwx, pin_overrides={"SRV1": "PWM10"})
    assert any(p.target_ref == "SRV1" and p.port == "PWM10" for p in overridden.pinout)


def test_evaluate_action_matches_actuate_and_traces_pins():
    fleet = Fleet.load(FLEET_DIR)
    for code in sorted(fleet.models):
        model = fleet.latest(code)
        design = generate_electronics(model)
        cad_acts = actuate.actions(model)
        payload = design.to_dict()
        assert set(payload["actions"]) == set(cad_acts)
        assert set(payload["actions"]) <= set(DYNAMIC_ACTIONS)
        for act_name, cad_act in cad_acts.items():
            ev = evaluate_action(design, act_name)
            assert ev["surfaces"] == cad_act["surfaces"]
            assert ev["motors"] == cad_act["motors"]

    qpx = generate_electronics(fleet.latest("QPX"))
    # Friendly alias turn_left -> roll_left
    roll = evaluate_action(qpx, "turn_left")
    assert roll["action"] == "roll_left"
    assert roll["surfaces"]["aileron (left)"] > 0 or roll["surfaces"]["aileron (right)"] > 0
    assert roll["surfaces"]["aileron (left)"] == -roll["surfaces"]["aileron (right)"]
    assert roll["active_pins"]
    assert roll["active_nets"]

    hover = evaluate_action(qpx, "hover")
    assert any(v > 0.5 for v in hover["motors"].values())
    assert all(v == 0.0 for v in hover["surfaces"].values())

    # Twin-motor differential thrust on TWX yaw_left (right prop pulls harder)
    twx = generate_electronics(fleet.latest("TWX"))
    yaw = evaluate_action(twx, "yaw_left")
    assert yaw["motors"]["propeller 1"] > yaw["motors"]["propeller 2"]


def test_pins_header_and_python_bindings_sync_with_overrides(tmp_path):
    fleet = Fleet.load(FLEET_DIR)
    fwx = fleet.latest("FWX")
    design = generate_electronics(fwx, pin_overrides={"SRV1": "PWM9"})

    hdr = design.to_pins_header()
    assert "#define SWARMNET_FWX_BOARD_PINS_H" in hdr
    assert "SWARMNET_PIN_SRV1_" in hdr
    assert "/* PWM9 ·" in hdr
    assert "case 9:" in hdr
    assert "swarmnet_action_pwm_us" in hdr

    py_src = design.to_python_bindings()
    ns: dict = {}
    exec(compile(py_src, "board_bindings.py", "exec"), ns)  # noqa: S102
    assert ns["CODENAME"] == "FWX"
    assert ns["PINS"]["SRV1"] == "PWM9"
    assert "roll_left" in ns["ACTIONS"]

    rc = main(["FWX", "--fleet", str(FLEET_DIR), "--pin", "SRV1=PWM9", "--sync-code", str(tmp_path)])
    assert rc == 0
    assert (tmp_path / "board_pins.h").is_file()
    assert (tmp_path / "board_bindings.py").is_file()
    assert (tmp_path / "ardupilot.param").is_file()
    assert "/* PWM9 ·" in (tmp_path / "board_pins.h").read_text(encoding="utf-8")


