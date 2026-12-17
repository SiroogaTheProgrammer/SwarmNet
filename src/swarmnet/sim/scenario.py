"""Scenario files (TOML): every simulated test is a reproducible, versioned file.

See scenarios/*.toml for examples. Unknown keys are rejected so a typo in a
scenario fails loudly instead of silently running the default.
"""

from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any

from swarmnet.contracts import Vec3

FAULT_KINDS = ("gnss_spoof", "gnss_jam")


@dataclass(frozen=True)
class Fault:
    kind: str
    start: float
    end: float = math.inf
    drag_mps: Vec3 = Vec3()  # spoof: false position moves away at this velocity
    step: Vec3 = Vec3()  # spoof: instantaneous false offset at start


@dataclass(frozen=True)
class Checks:
    max_error_m: float | None = None
    max_final_error_m: float | None = None
    detect_within_s: float | None = None  # first integrity event after the first fault start
    max_false_alarms: int | None = None  # integrity events before any fault starts


@dataclass(frozen=True)
class Scenario:
    name: str
    description: str = ""
    seed: int = 1
    dt: float = 0.1
    duration: float = 120.0
    speed_mps: float = 10.0
    waypoints: tuple[Vec3, ...] = (Vec3(0, 0, 50), Vec3(500, 0, 50), Vec3(500, 500, 50), Vec3(0, 500, 50))
    gnss_rate_hz: float = 5.0
    gnss_sigma_h: float = 1.5
    gnss_sigma_v: float = 3.0
    gnss_cn0_dbhz: float = 42.0
    vio_sigma: float = 0.02  # per-step noise, per axis [m]
    vio_scale_error: float = 0.003  # fractional; 0.3 % of distance flown becomes drift
    nav: dict[str, Any] = field(default_factory=dict)  # overrides for IntegrityConfig
    faults: tuple[Fault, ...] = ()
    extensions: tuple[tuple[str, dict[str, Any]], ...] = ()
    checks: Checks = field(default_factory=Checks)


def _vec(v: Any) -> Vec3:
    if len(v) != 3:
        raise ValueError(f"expected [x, y, z], got {v!r}")
    return Vec3(*map(float, v))


def _strict(cls: type, data: dict[str, Any], where: str) -> None:
    allowed = {f.name for f in fields(cls)}
    unknown = set(data) - allowed
    if unknown:
        raise ValueError(f"{where}: unknown keys {sorted(unknown)}")


def load(path: str | Path) -> Scenario:
    path = Path(path)
    raw = tomllib.loads(path.read_text(encoding="utf-8"))
    _strict(Scenario, raw, path.name)
    kw: dict[str, Any] = dict(raw)
    kw.setdefault("name", path.stem)
    if "waypoints" in kw:
        kw["waypoints"] = tuple(_vec(w) for w in kw["waypoints"])
    faults = []
    for i, f in enumerate(kw.pop("faults", [])):
        _strict(Fault, f, f"{path.name} faults[{i}]")
        if f.get("kind") not in FAULT_KINDS:
            raise ValueError(f"{path.name} faults[{i}]: kind must be one of {FAULT_KINDS}")
        f = dict(f)
        for k in ("drag_mps", "step"):
            if k in f:
                f[k] = _vec(f[k])
        faults.append(Fault(**f))
    kw["faults"] = tuple(faults)
    exts = []
    for i, e in enumerate(kw.pop("extensions", [])):
        if "spec" not in e:
            raise ValueError(f"{path.name} extensions[{i}]: missing 'spec'")
        exts.append((e["spec"], dict(e.get("config", {}))))
    kw["extensions"] = tuple(exts)
    if "checks" in kw:
        _strict(Checks, kw["checks"], f"{path.name} checks")
        kw["checks"] = Checks(**kw["checks"])
    return Scenario(**kw)
