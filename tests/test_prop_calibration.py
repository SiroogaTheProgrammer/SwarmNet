"""The propeller's calibration against wind-tunnel data (``design/prop_calibration.py``)."""

from __future__ import annotations

import json

import pytest

from swarmnet.design import prop_calibration as pc
from swarmnet.design import propeller


def _write_prop(folder, name, runs):
    rows = [(0.15 + 0.05 * k, 0.16 - 0.006 * k, 35 - 1.4 * k) for k in range(18)]
    (folder / f"{name}_geom.txt").write_text(
        "r/R    c/R     beta\n" + "".join(f"{r:.2f} {c:.3f} {b:.2f}\n" for r, c, b in rows)
    )
    (folder / f"{name}_static_xx0001.txt").write_text("RPM CT CP\n4000 0.11 0.05\n")
    for k, (rpm, pts) in enumerate(runs):
        (folder / f"{name}_xx{k:04d}_{rpm}.txt").write_text(
            "J       CT       CP       eta\n" + "".join(f"{j:.3f} {t:.4f} {p:.4f} 0.5\n" for j, t, p in pts)
        )


def test_reader_takes_geometry_and_runs_and_skips_static(tmp_path):
    _write_prop(
        tmp_path, "apce_9x6", [(4003, [(0.2, 0.09, 0.05), (0.4, 0.07, 0.045)]), (5013, [(0.3, 0.08, 0.05)])]
    )
    (props,) = pc.read_dir(tmp_path)
    assert props.name == "apce_9x6"
    assert [rpm for rpm, _ in props.runs] == [4003, 5013]
    assert props.chord(0.175) == pytest.approx((0.16 + 0.154) / 2)
    assert props.twist(0.15) == pytest.approx(0.6108652, rel=1e-6)


def test_fit_recovers_the_constants_that_made_the_data():
    """Data the model made with known constants: the fit finds them again from a wrong start."""
    rows = [(0.15 + 0.05 * k, 0.16 - 0.006 * k, 35 - 1.4 * k) for k in range(18)]
    prop = pc.Prop("synthetic", [r[0] for r in rows], [r[1] for r in rows], [r[2] for r in rows])
    truth = {"lift_slope": 5.0, "cd0": 0.03, "cd2": 0.5, "alpha0_deg": -3.0}
    pts = [(prop, j, *pc.predict(prop, j, truth)) for j in (0.1, 0.25, 0.4, 0.55, 0.7)]
    got = pc.calibrate(pts, {"lift_slope": 5.7, "cd0": 0.02, "cd2": 0.0, "alpha0_deg": -2.0}, iters=30)
    for k, v in truth.items():
        assert got[k] == pytest.approx(v, rel=0.03, abs=0.02)


def test_the_committed_calibration_is_the_models_section():
    rep = json.loads(pc.RESULT.read_text(encoding="utf-8"))
    assert pytest.approx(rep["section"]) == propeller.SECTION
    assert rep["rms_ct_cp_after"][1] < rep["rms_ct_cp_before"][1]  # power: the fit's main gain
    assert rep["rms_ct_cp_after"][0] <= rep["rms_ct_cp_before"][0]
    assert "UIUC" in rep["source"]


DATA = pc.find_data()
needs_data = pytest.mark.skipif(DATA is None, reason="UIUC propeller data not downloaded (data/uiuc-props)")


@needs_data
def test_calibrated_model_against_the_wind_tunnel():
    """Every APC Thin Electric prop with a measured blade: thrust and power within 0.02 and
    0.01 (RMS; static thrust is about 0.1), peak efficiency within 8 %."""
    props = pc.read_dir(DATA)
    assert len(props) >= 10
    for p in props:
        pts = pc.points([p], per_run=8)
        e_t, e_p = pc.rms(pts, propeller.SECTION)
        assert e_t < 0.02 and e_p < 0.01, p.name
    for p in props:
        if p.name not in ("apce_10x5", "apce_9x4.5", "apce_10x7", "apce_9x6"):
            continue
        measured = max(q[1] * q[0] / q[2] for _, run in p.runs for q in run if q[2] > 0)
        model = 0.0
        for k in range(1, 40):
            ct, cp = pc.predict(p, 0.02 * k, propeller.SECTION)
            if ct > 0 and cp > 0:
                model = max(model, ct * 0.02 * k / cp)
        assert model == pytest.approx(measured, rel=0.08), p.name
