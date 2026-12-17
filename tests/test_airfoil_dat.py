"""Airfoil .dat import: split into top and bottom curves for SolidWorks, scaled."""

from __future__ import annotations

from itertools import pairwise

import pytest

from swarmnet.design import airfoil_dat
from swarmnet.design.__main__ import main

# S1223 as airfoiltools.com serves it (Selig format)
S1223 = """S1223
  1.00000     0.00000
  0.99838     0.00126
  0.99417     0.00494
  0.98825     0.01037
  0.98075     0.01646
  0.97111     0.02250
  0.95884     0.02853
  0.94389     0.03476
  0.92639     0.04116
  0.90641     0.04768
  0.88406     0.05427
  0.85947     0.06089
  0.83277     0.06749
  0.80412     0.07402
  0.77369     0.08044
  0.74166     0.08671
  0.70823     0.09277
  0.67360     0.09859
  0.63798     0.10412
  0.60158     0.10935
  0.56465     0.11425
  0.52744     0.11881
  0.49025     0.12303
  0.45340     0.12683
  0.41721     0.13011
  0.38193     0.13271
  0.34777     0.13447
  0.31488     0.13526
  0.28347     0.13505
  0.25370     0.13346
  0.22541     0.13037
  0.19846     0.12594
  0.17286     0.12026
  0.14863     0.11355
  0.12591     0.10598
  0.10482     0.09770
  0.08545     0.08879
  0.06789     0.07940
  0.05223     0.06965
  0.03855     0.05968
  0.02694     0.04966
  0.01755     0.03961
  0.01028     0.02954
  0.00495     0.01969
  0.00155     0.01033
  0.00005     0.00178
  0.00044    -0.00561
  0.00264    -0.01120
  0.00789    -0.01427
  0.01718    -0.01550
  0.03006    -0.01584
  0.04627    -0.01532
  0.06561    -0.01404
  0.08787    -0.01202
  0.11282    -0.00925
  0.14020    -0.00563
  0.17006    -0.00075
  0.20278     0.00535
  0.23840     0.01213
  0.27673     0.01928
  0.31750     0.02652
  0.36044     0.03358
  0.40519     0.04021
  0.45139     0.04618
  0.49860     0.05129
  0.54639     0.05534
  0.59428     0.05820
  0.64176     0.05976
  0.68832     0.05994
  0.73344     0.05872
  0.77660     0.05612
  0.81729     0.05219
  0.85500     0.04706
  0.88928     0.04088
  0.91966     0.03387
  0.94573     0.02624
  0.96693     0.01822
  0.98255     0.01060
  0.99268     0.00468
  0.99825     0.00115
  1.00000     0.00000
"""

# NACA 0012-like section in Lednicer format: counts line, upper LE->TE, blank, lower LE->TE
LEDNICER = """NACA 0012 (Lednicer)
       5.       5.

  0.00000   0.00000
  0.25000   0.05900
  0.50000   0.05300
  0.75000   0.03300
  1.00000   0.00126

  0.00000   0.00000
  0.25000  -0.05900
  0.50000  -0.05300
  0.75000  -0.03300
  1.00000  -0.00126
"""


def test_s1223_splits_at_leading_edge():
    p = airfoil_dat.parse_dat(S1223)
    assert p.name == "S1223"
    # 46 upper points TE..LE, 36 lower LE..TE; the LE point is in both
    assert len(p.top) == 46 and len(p.bottom) == 36
    assert p.top[0] == p.bottom[0] == (0.00005, 0.00178)
    assert p.top[-1] == p.bottom[-1] == (1.0, 0.0)
    # both run leading edge -> trailing edge
    assert all(b[0] > a[0] for a, b in pairwise(p.top))
    assert all(b[0] > a[0] for a, b in pairwise(p.bottom))
    assert max(y for _, y in p.top) == pytest.approx(0.13526)
    assert min(y for _, y in p.bottom) == pytest.approx(-0.01584)
    assert p.chord == pytest.approx(1.0, abs=1e-4)
    assert 0.11 < p.thickness < 0.13  # published t/c of the S1223 is 12.1 %


def test_scale_and_files(tmp_path):
    p = airfoil_dat.parse_dat(S1223)
    top, bottom = airfoil_dat.export_curves(p, tmp_path, scale=200)
    assert top.name == "S1223_top.txt" and bottom.name == "S1223_bottom.txt"
    rows = [ln.split("\t") for ln in top.read_text(encoding="utf-8").splitlines()]
    assert len(rows) == 46 and all(len(r) == 3 for r in rows)
    assert [float(v) for v in rows[0]] == pytest.approx([0.01, 0.356, 0.0])
    assert [float(v) for v in rows[-1]] == pytest.approx([200.0, 0.0, 0.0])
    peak = max(float(r[1]) for r in rows)
    assert peak == pytest.approx(0.13526 * 200)
    lo = [ln.split("\t") for ln in bottom.read_text(encoding="utf-8").splitlines()]
    assert min(float(r[1]) for r in lo) == pytest.approx(-0.01584 * 200)
    with pytest.raises(ValueError):
        p.scaled(0)


def test_lednicer_format():
    p = airfoil_dat.parse_dat(LEDNICER)
    assert p.name == "NACA 0012 (Lednicer)"
    assert len(p.top) == len(p.bottom) == 5
    assert p.top[1] == (0.25, 0.059) and p.bottom[1] == (0.25, -0.059)
    assert airfoil_dat.safe_filename(p.name) == "NACA_0012_Lednicer"


def test_lower_surface_first_is_still_bottom():
    # a loop written the other way round (lower surface first) still gives the right halves
    lines = S1223.splitlines()
    flipped = "\n".join([lines[0]] + list(reversed(lines[1:])))
    p = airfoil_dat.parse_dat(flipped)
    assert max(y for _, y in p.top) == pytest.approx(0.13526)
    assert min(y for _, y in p.bottom) == pytest.approx(-0.01584)


def test_no_name_line_uses_file_name(tmp_path):
    f = tmp_path / "my_foil.dat"
    f.write_text("\n".join(S1223.splitlines()[1:]), encoding="utf-8")
    assert airfoil_dat.read_dat(f).name == "my_foil"


@pytest.mark.parametrize("text", ["", "S1223\n", "S1223\n1.0 0.0\nfoo bar\n"])
def test_bad_files_are_refused(text):
    with pytest.raises(ValueError):
        airfoil_dat.parse_dat(text)


def test_cli(tmp_path, capsys):
    src = tmp_path / "s1223.dat"
    src.write_text(S1223, encoding="utf-8")
    out = tmp_path / "curves"
    assert main(["dat", str(src), "--scale", "200", "--out", str(out)]) == 0
    assert (out / "S1223_top.txt").exists() and (out / "S1223_bottom.txt").exists()
    assert "chord 199.99, thickness 12.1% (scale 200)" in capsys.readouterr().out


def test_cli_json_dry_run_writes_nothing(tmp_path, capsys):
    # what the desktop app's AIRFOILS tab calls to preview a file
    import json

    src = tmp_path / "s1223.dat"
    src.write_text(S1223, encoding="utf-8")
    assert main(["dat", str(src), "--scale", "200", "--dry-run", "--json"]) == 0
    d = json.loads(capsys.readouterr().out)
    assert d["name"] == "S1223" and d["written"] is False
    assert len(d["top"]["points"]) == 46 and len(d["bottom"]["points"]) == 36
    assert d["top"]["points"][-1] == [200.0, 0.0]
    assert d["top"]["file"].endswith("S1223_top.txt")
    assert not list(tmp_path.glob("*.txt"))
