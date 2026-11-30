"""Cyclic phase identification from a phase sweep (no GUI code here).

Each sweep pulse applies  amp*cos(theta - phi)  to the main throttle and
measures the roll/pitch rate change (dp, dq). The moment direction turns with
phi, offset by the rotor's phase lag:

    sense +1:  (dp + j dq) ~ K e^{ j(phi + d)}   -> roll phase = -d,  pitch = roll + 90
    sense -1:  (dp + j dq) ~ K e^{-j(phi - d)}   -> roll phase =  d,  pitch = roll - 90

Projecting the responses on e^{-j phi} and e^{+j phi} tells which sense the
data follows (the other projection is ~0) and gives the phase. Per-axis gains
come from the first harmonic of dp and dq separately.
"""

import cmath
import math
from dataclasses import dataclass, field


@dataclass
class SweepFit:
    roll_phase: float = 0.0          # deg, firmware cycPhase
    pitch_sign: int = 1              # firmware cycPitchSign (0 = not observed)
    pitch_phase: float = 0.0         # deg, rotor angle of max +pitch (pitch-only stand)
    axis: str = "both"               # which axes responded: both / roll / pitch
    roll_phase_valid: bool = True
    k_roll: float = 0.0              # deg/s rate change per pulse, roll axis
    k_pitch: float = 0.0
    b_roll: float = 0.0              # deg/s^2 per DShot amplitude
    b_pitch: float = 0.0
    r2: float = 0.0                  # fit quality 0..1
    sense_ratio: float = 0.0         # weaker / stronger projection (small = clear)
    rpm: float = 0.0
    notes: list = field(default_factory=list)
    suggested: dict = field(default_factory=dict)


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def fit_sweep(rows, amp, pulse_s, rpm=0.0, crossover_hz=2.0):
    """rows: [(phase_deg, dp, dq)]. Returns SweepFit or None."""
    if len(rows) < 4 or amp <= 0:
        return None
    n = len(rows)
    phis = [math.radians(r[0]) for r in rows]
    zs = [complex(r[1], r[2]) for r in rows]
    za = sum(z * cmath.exp(-1j * p) for z, p in zip(zs, phis)) / n
    zb = sum(z * cmath.exp(1j * p) for z, p in zip(zs, phis)) / n

    fit = SweepFit(rpm=rpm)
    big, small = (za, zb) if abs(za) >= abs(zb) else (zb, za)
    fit.sense_ratio = abs(small) / abs(big) if abs(big) > 0 else 1.0

    # per-axis first harmonic: dp ~ Kr cos(phi - phr), dq ~ Kq cos(phi - phq)
    cr = 2 * sum(r[1] * cmath.exp(-1j * p) for r, p in zip(rows, phis)) / n
    cq = 2 * sum(r[2] * cmath.exp(-1j * p) for r, p in zip(rows, phis)) / n
    fit.k_roll, fit.k_pitch = abs(cr), abs(cq)
    pitch_seen = fit.k_pitch > 0.25 * max(fit.k_roll, 1e-9)
    roll_seen = fit.k_roll > 0.25 * max(fit.k_pitch, 1e-9)
    fit.roll_phase_valid = True

    if pitch_seen and not roll_seen:
        # pitch-only stand: the pitch phase is known, roll = pitch -/+ 90 (sign unknown)
        fit.axis = "pitch"
        fit.pitch_phase = wrap180(-math.degrees(cmath.phase(cq)))
        fit.roll_phase_valid = False
        fit.pitch_sign = 0
        fit.notes.append("Pitch-only stand: pitch phase found. Turn the helicopter 90 deg (roll on the hinge) "
                         "and sweep again to get the roll phase and pitch sign.")
        pred = [complex(z.real, (cq * cmath.exp(1j * p)).real) for z, p in zip(zs, phis)]
    elif pitch_seen:
        fit.axis = "both"
        if abs(za) >= abs(zb):
            fit.roll_phase = wrap180(-math.degrees(cmath.phase(za)))
            fit.pitch_sign = 1
        else:
            fit.roll_phase = wrap180(math.degrees(cmath.phase(zb)))
            fit.pitch_sign = -1
        if fit.sense_ratio > 0.5:
            fit.notes.append("Rotation sense unclear (both projections similar) - repeat with more amplitude.")
        # predicted response for R^2
        if fit.pitch_sign == 1:
            pred = [za * cmath.exp(1j * p) for p in phis]
        else:
            pred = [zb * cmath.exp(-1j * p) for p in phis]
    else:
        # roll-only rig: pitch not measured, sign unknown
        fit.axis = "roll"
        fit.roll_phase = wrap180(-math.degrees(cmath.phase(cr)))
        fit.pitch_sign = 0
        fit.notes.append("Pitch barely responds (roll-only stand?). Roll phase is valid; repeat with the "
                         "helicopter turned 90 deg (or on a 2-axis gimbal) to get the pitch sign.")
        pred = [complex((cr * cmath.exp(1j * p)).real, z.imag) for z, p in zip(zs, phis)]

    ss_res = sum(abs(z - q) ** 2 for z, q in zip(zs, pred))
    mean = sum(zs) / n
    ss_tot = sum(abs(z - mean) ** 2 for z in zs)
    fit.r2 = max(0.0, 1 - ss_res / ss_tot) if ss_tot > 0 else 0.0
    if fit.r2 < 0.7:
        fit.notes.append(f"Poor fit (R^2 {fit.r2:.2f}): more amplitude, longer pulses, or a stiffer stand.")

    # rate change accumulates over the pulse; the measurement window is 60..100 %
    t_eff = 0.8 * pulse_s
    fit.b_roll = fit.k_roll / (amp * t_eff)
    fit.b_pitch = fit.k_pitch / (amp * t_eff)

    # The gain estimate below treats the helicopter as a free body (rate keeps rising
    # during the pulse) with no delay. On a stand the hinge spring / friction stops the
    # motion within the pulse, so b comes out too small and the gains too high.
    if fit.axis != "both":
        fit.notes.append("Gain estimate is NOT reliable on a single-axis stand (spring / friction of the stand): "
                         "use the Identification run + MATLAB cyclic_identify for gains.")

    wc = 2 * math.pi * crossover_hz
    for axis, b in (("roll", fit.b_roll), ("pitch", fit.b_pitch)):
        # only for an axis that could move on this stand (a blocked axis gives b ~ 0 -> absurd gains)
        if b <= 1e-6 or fit.axis not in (axis, "both"):
            continue
        kp = wc / b
        fit.suggested[f"{axis}RateKp"] = round(kp, 3)
        fit.suggested[f"{axis}RateKi"] = round(kp * wc / 5, 3)
        fit.suggested[f"{axis}RateKd"] = 0.0
        fit.suggested[f"{axis}AngKp"] = round(wc / 4, 2)
    return fit


def combine_single_axis(roll_fit, pitch_fit):
    """Roll-only sweep + pitch-only sweep (same RPM) -> (roll_phase, pitch_sign, error_deg).
    The two phases should be 90 deg apart; error_deg is how far from 90 they are."""
    diff = wrap180(pitch_fit.pitch_phase - roll_fit.roll_phase)
    sign = 1 if diff > 0 else -1
    return roll_fit.roll_phase, sign, abs(abs(diff) - 90.0)


def phase_slope(points):
    """points: [(rpm, phase_deg)] from sweeps at different speeds -> (deg per 1000 rpm, ref rpm, ref phase)."""
    pts = sorted(points)
    if len(pts) < 2 or pts[-1][0] - pts[0][0] < 200:
        return None
    # unwrap relative to the first point
    base = pts[0][1]
    xs = [p[0] for p in pts]
    ys = [base + wrap180(p[1] - base) for p in pts]
    mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return slope * 1000.0, mx, wrap180(my)
