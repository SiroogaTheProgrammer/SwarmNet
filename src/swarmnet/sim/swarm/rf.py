"""Radio emitters with hardware fingerprints, rendered as baseband IQ bursts (numpy).

Every transmitter's analog front end is slightly imperfect, and the
imperfections are stable for a given unit:

  * **carrier frequency offset** (CFO): its oscillator runs a few ppm off;
  * **IQ imbalance**: I and Q branches differ in gain and are not exactly 90
    degrees apart, so the transmitted signal is ``mu * s + nu * conj(s)``;
  * **DC offset** (carrier leakage).

A model (e.g. one brand of drone controller) sets the typical values; each unit
draws its own around them, so two units of the same model differ by about as
much as one noisy burst can resolve - averaging a few bursts separates them.

A burst is a known preamble (8 repeats of a 16-symbol QPSK pattern) followed by
random QPSK payload, at 2 Msample/s on 2.44 GHz. On the way to a drone it gets
free-space path loss, a random phase, the Doppler of the relative motion, and
the *receiver's* own oscillator error: GNSS-disciplined (0.02 ppm) while the
drone has GNSS, drifting (0.05 ppm per minute) while it is jammed. Thermal noise
at -95 dBm, then quantised to 8 bits with automatic gain.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

from swarmnet.contracts import IqBurst, Vec3

CARRIER_HZ = 2.44e9
SAMPLE_RATE = 2.0e6
NOISE_DBM = -95.0
PREAMBLE_REPEATS, PATTERN_LEN, PAYLOAD_LEN = 8, 16, 192

_rng = random.Random(1234)
PATTERN = [complex(_rng.choice((-1, 1)), _rng.choice((-1, 1))) / math.sqrt(2) for _ in range(PATTERN_LEN)]
PREAMBLE = PATTERN * PREAMBLE_REPEATS

MODELS = {  # typical impairments per transmitter model: (cfo ppm, |nu/mu|, dc)
    "ctrl-A": (8.0, 0.05, 0.03),
    "ctrl-B": (-6.0, 0.03, 0.05),
    "telemetry-C": (2.0, 0.07, 0.02),
}


@dataclass
class Emitter:
    eid: int
    model: str
    position: Vec3
    power_dbm: float
    interval_s: float
    start: float
    end: float
    cfo_ppm: float = 0.0
    nu: complex = 0j
    dc: complex = 0j
    _next: float = field(default=0.0, repr=False)

    @classmethod
    def build(cls, eid: int, spec, seed: int) -> Emitter:
        cfo0, nu0, dc0 = MODELS[spec.model]
        r = random.Random(seed * 7907 + eid)
        e = cls(eid, spec.model, spec.position, spec.power_dbm, spec.interval_s, spec.start, spec.end)
        e.cfo_ppm = cfo0 + r.gauss(0, 2.0)  # unit-to-unit spread
        e.nu = complex(r.gauss(nu0, 0.02), r.gauss(0, 0.02))
        e.dc = complex(r.gauss(dc0, 0.015), r.gauss(0, 0.015))
        e._next = spec.start + r.uniform(0, spec.interval_s)
        return e


class Receiver:
    """One drone's SDR: its oscillator error depends on whether GNSS disciplines it."""

    def __init__(self, seed: int, node_id: int) -> None:
        self.rng = random.Random(seed * 131 + node_id)
        self.lo_ppm = self.rng.gauss(0, 0.02)
        self._np_rng = None

    def step(self, dt: float, gnss_ok: bool) -> None:
        if gnss_ok:
            # pulled back to GNSS time
            self.lo_ppm += (self.rng.gauss(0, 0.02) - self.lo_ppm) * min(1.0, dt / 5.0)
        else:
            self.lo_ppm += self.rng.gauss(0, 0.05 / 60 * math.sqrt(60) * math.sqrt(dt))  # free-running drift

    def receive(self, e: Emitter, t: float, rx_pos: Vec3, rx_vel: Vec3) -> IqBurst | None:
        import numpy as np
        if self._np_rng is None:
            self._np_rng = np.random.default_rng(self.rng.randrange(1 << 30))
        g = self._np_rng
        d = max((e.position - rx_pos).norm(), 1.0)
        rssi = e.power_dbm - 20 * math.log10(d) - 40.0  # free space at 2.4 GHz (40 dB at 1 m)
        snr_db = rssi - NOISE_DBM
        if snr_db < 6.0:
            return None
        n_pay = PAYLOAD_LEN
        sym = np.concatenate([np.array(PREAMBLE), (g.choice([-1, 1], n_pay) + 1j * g.choice([-1, 1], n_pay))
                              / math.sqrt(2)])
        mu = math.sqrt(1 - abs(e.nu) ** 2)
        tx = mu * sym + e.nu * np.conj(sym) + e.dc
        los = rx_pos - e.position
        radial = (los.x * rx_vel.x + los.y * rx_vel.y) / d
        doppler = -radial / 3e8 * CARRIER_HZ
        df = (e.cfo_ppm - self.lo_ppm) * 1e-6 * CARRIER_HZ + doppler
        n = np.arange(len(tx))
        amp = 10 ** (snr_db / 20)  # noise has unit power
        rx = amp * tx * np.exp(1j * (2 * math.pi * df * n / SAMPLE_RATE + g.uniform(0, 2 * math.pi)))
        rx += (g.standard_normal(len(tx)) + 1j * g.standard_normal(len(tx))) / math.sqrt(2)
        lead = int(g.integers(4, 20))  # the burst starts a little after the capture window
        noise_lead = (g.standard_normal(lead) + 1j * g.standard_normal(lead)) / math.sqrt(2)
        rx = np.concatenate([noise_lead, rx])
        scale = max(np.abs(rx.real).max(), np.abs(rx.imag).max()) / 120.0  # AGC: peak at 120 counts
        iq = np.empty(2 * len(rx), dtype=np.int8)
        iq[0::2] = np.clip(np.round(rx.real / scale), -127, 127)
        iq[1::2] = np.clip(np.round(rx.imag / scale), -127, 127)
        return IqBurst(t, CARRIER_HZ, SAMPLE_RATE, iq.tobytes(), float(scale), float(rssi))
