"""Theoretical yaw model of the fixed-pitch, motor-driven tail (no GUI code here).

Physics (body yaw, NED z down, r = yaw rate):

    Iz * r_dot = Q_main(t) - L * T_tail - c_r * r

  main rotor reaction torque   Q_main = k_Q * W^2  +  J_rotor * dW/dt      (W = main rotor speed)
                               aerodynamic drag      spin-up / spin-down (motor torque = drag + inertia)
  tail thrust                  T_tail = k_Tt * w_t^2                        (w_t = tail rotor speed)
  tail speed from DShot        w_t ~= s * (d - 48),   s = Kv * V * eta / 1999   [rpm per DShot]
  tail motor lag               w_t follows its command with time constant tau (~25-50 ms)

Consequences used by the controller:
  1. steady state: w_t / W = sqrt(k_Q / (L k_Tt)) = constant
        -> tail DShot = FF0 + FFk * W     (straight line in main RPM; FFk ~ 1/V)
  2. spin-up: equivalent speed W_eq^2 = W^2 + A * dW/dt,  A = J * (pi/30) / k_Q   [rpm*s]
        -> tail DShot = FF0 + FFk * sqrt(W^2 + A * dW/dt)
  3. tail authority: dT/dd = 2 k_Tt w_t s  grows in proportion to W
        -> loop gain grows with main RPM: gains tuned at W_ref must be scaled by W_ref / W
  4. tail lag tau limits the rate-loop bandwidth: crossover ~ 0.8 / tau

Units: rpm, N, m, s unless noted. Angles in the control part are in degrees.
"""

import csv
import math
from dataclasses import dataclass, field

from .hover_model import HoverInputs, air_density, hover

RPM2RAD = math.pi / 30.0


@dataclass
class YawInputs:
    hover: HoverInputs = field(default_factory=HoverInputs)
    tail_eff: float = 0.88            # loaded / no-load speed of the tail motor (prop droop)
    blade_len_mm: float = 190.0       # one blade, hinge to tip
    hinge_r_mm: float = 25.0          # hinge distance from the shaft
    hub_inertia: float = 3.0e-5       # motor bell + hub, kg m^2
    tail_group_g: float = 45.0        # tail motor + ESC + prop + boom end, at the tail arm
    body_rg_mm: float = 60.0          # radius of gyration of the rest of the airframe about the shaft
    tau_ms: float = 35.0              # tail motor + prop speed time constant
    lpf_hz: float = 30.0              # firmware yawLpfHz
    ref_rpm: float = 3000.0           # RPM the gains are tuned at
    gov_ramp: float = 600.0           # rpm/s (param govRamp)


@dataclass
class YawResult:
    rows: list = field(default_factory=list)       # (section, label, value, unit)
    table: list = field(default_factory=list)      # per-RPM rows
    params: dict = field(default_factory=dict)     # predicted firmware parameters
    values: dict = field(default_factory=dict)
    notes: list = field(default_factory=list)


def rotor_inertia(inp: YawInputs, blade_mass_g):
    """Two uniform blades from the hinge outwards + hub."""
    m = blade_mass_g / 1000.0
    r0 = inp.hinge_r_mm / 1000.0
    r1 = r0 + inp.blade_len_mm / 1000.0
    j_blade = m * (r1 ** 3 - r0 ** 3) / (3.0 * (r1 - r0))
    return 2.0 * j_blade + inp.hub_inertia


def body_inertia(inp: YawInputs):
    arm = inp.hover.tail_arm_mm / 1000.0
    m_tail = inp.tail_group_g / 1000.0
    m_rest = max(0.0, inp.hover.mass_g / 1000.0 - m_tail)
    return m_tail * arm ** 2 + m_rest * (inp.body_rg_mm / 1000.0) ** 2


def predict(inp: YawInputs) -> YawResult:
    h = inp.hover
    res = YawResult()
    hv = hover(h).values
    rho = air_density(h.alt_m, h.temp_c)

    w_h = hv["rpm"]
    k_q = hv["torque"] / w_h ** 2                       # N m per rpm^2
    arm = h.tail_arm_mm / 1000.0
    d_t = h.tail_d_in * 0.0254
    k_tt = h.tail_ct * rho * d_t ** 4 / 3600.0          # N per (tail rpm)^2
    ratio = math.sqrt(k_q / (arm * k_tt))               # tail rpm per main rpm
    s = h.tail_kv * h.battery_v * inp.tail_eff / 1999.0  # tail rpm per DShot step
    ffk = ratio / s
    ff0 = 48.0

    j_r = rotor_inertia(inp, h.blade_mass_g)
    acc = j_r * RPM2RAD / k_q                           # rpm*s
    iz = body_inertia(inp)
    tau = inp.tau_ms / 1000.0

    def tail_cmd(w, wdot=0.0):
        return ff0 + ffk * math.sqrt(max(0.0, w * w + acc * wdot))

    def authority(w):
        """yaw acceleration per DShot step (deg/s^2) at main speed w."""
        wt = ratio * w
        dT_dd = 2.0 * k_tt * wt * s
        return math.degrees(arm * dT_dd / iz)

    # rate loop design at the reference RPM: crossover 0.8/tau, PI zero a decade below
    b_ref = authority(inp.ref_rpm)
    wc = 0.8 / tau
    kp = wc * math.sqrt(1.0 + (wc * tau) ** 2) / b_ref
    ki = kp * wc / 6.0
    kd = 0.0
    hdg = wc / 5.0
    pm = 90.0 - math.degrees(math.atan(wc * tau)) - math.degrees(math.atan(wc / (2 * math.pi * inp.lpf_hz)))

    kick = tail_cmd(w_h, inp.gov_ramp) - tail_cmd(w_h)
    kick_dn = tail_cmd(w_h) - tail_cmd(w_h, -inp.gov_ramp)
    dv = 0.1 * h.battery_v
    ff_volt = ffk * w_h * (h.battery_v / (h.battery_v - dv) - 1.0)

    res.params = dict(yawFFk=ffk, yawFF0=ff0, yawFFacc=acc, yawSchedRpm=inp.ref_rpm,
                      yawKp=kp, yawKi=ki, yawKd=kd, hdgKp=hdg)
    res.values = dict(k_q=k_q, k_tt=k_tt, ratio=ratio, s=s, j_r=j_r, iz=iz, b_ref=b_ref, wc=wc, pm=pm,
                      kick=kick, kick_dn=kick_dn, hover_rpm=w_h)

    add = res.rows.append
    add(("Torque", "Main rotor torque coefficient k_Q", f"{k_q:.3e}", "N m / rpm^2"))
    add(("Torque", "Torque at hover", f"{hv['torque']:.3f} @ {w_h:.0f} rpm", "N m"))
    add(("Tail", "Tail / main RPM ratio (constant)", f"{ratio:.2f}", "-"))
    add(("Tail", "Tail rpm per DShot step", f"{s:.1f}", f"rpm (at {h.battery_v:g} V)"))
    add(("Feed-forward", "yawFFk (static)", f"{ffk:.4f}", "DShot per main rpm"))
    add(("Feed-forward", "yawFF0", f"{ff0:.0f}", "DShot"))
    add(("Feed-forward", "Rotor inertia J", f"{j_r:.2e}", "kg m^2"))
    add(("Feed-forward", "yawFFacc (spin-up term A)", f"{acc:.0f}", "rpm s"))
    add(("Feed-forward", f"Tail kick at +{inp.gov_ramp:.0f} rpm/s", f"+{kick:.0f}", "DShot (missing without FFacc)"))
    add(("Feed-forward", f"Tail kick at -{inp.gov_ramp:.0f} rpm/s", f"-{kick_dn:.0f}", "DShot"))
    add(("Feed-forward", "Battery -10 % -> tail must rise by", f"+{ff_volt:.0f}", "DShot at hover"))
    add(("Plant", "Body yaw inertia Iz", f"{iz:.4f}", "kg m^2"))
    add(("Plant", f"Tail authority at {inp.ref_rpm:.0f} rpm", f"{b_ref:.1f}", "deg/s^2 per DShot"))
    add(("Plant", "Tail motor lag tau", f"{inp.tau_ms:.0f}", "ms"))
    add(("Rate loop", "Crossover (0.8 / tau)", f"{wc:.0f} rad/s  ({wc / 2 / math.pi:.1f} Hz)", ""))
    add(("Rate loop", "Phase margin", f"{pm:.0f}", "deg"))
    add(("Rate loop", "yawKp", f"{kp:.2f}", "DShot per deg/s"))
    add(("Rate loop", "yawKi", f"{ki:.1f}", "DShot per deg"))
    add(("Rate loop", "hdgKp", f"{hdg:.1f}", "deg/s per deg"))

    for w in (1500, 2000, 2500, 3000, 3500, 4000, 4500):
        res.table.append(dict(rpm=w, torque=k_q * w * w, tail_n=k_q * w * w / arm, tail_rpm=ratio * w,
                              tail_cmd=tail_cmd(w), tail_up=tail_cmd(w, inp.gov_ramp) - tail_cmd(w),
                              b=authority(w), kp_scale=inp.ref_rpm / w,
                              pm=90 - math.degrees(math.atan(wc * w / inp.ref_rpm * tau))
                              - math.degrees(math.atan(wc * w / inp.ref_rpm / (2 * math.pi * inp.lpf_hz)))))

    hi = res.table[-2]
    res.notes.append(f"With FIXED gains the loop gain at 4000 rpm is {4000 / inp.ref_rpm:.2f}x the tuned value: "
                     f"phase margin falls to {hi['pm']:.0f} deg -> over-correction / tail wag. Use yawSchedRpm.")
    if tail_cmd(4000) > 1100:
        res.notes.append(f"Tail needs ~{tail_cmd(4000):.0f} DShot at 4000 rpm before any yaw control: tailMax >= "
                         f"{tail_cmd(4000) + 250:.0f}.")
    return res


# =====================================================================
# Flight / bench log -> identified model
# =====================================================================

ARMED_STATES = (5, 6, 7)


def load_log(path):
    with open(path, newline="") as f:
        rd = csv.reader(f)
        header = next(rd)
        cols = {n: i for i, n in enumerate(header)}
        rows = []
        for r in rd:
            if len(r) != len(header):
                continue
            try:
                rows.append([float(x) for x in r])
            except ValueError:
                continue
    return cols, rows


def _smooth(x, n):
    """centred moving average, n samples each side"""
    out, s, q = [], 0.0, []
    m = len(x)
    pre = [0.0]
    for v in x:
        pre.append(pre[-1] + v)
    for i in range(m):
        a, b = max(0, i - n), min(m, i + n + 1)
        out.append((pre[b] - pre[a]) / (b - a))
    return out


def _lstsq(X, y):
    import numpy as np
    X = np.asarray(X)
    y = np.asarray(y)
    coef, *_ = np.linalg.lstsq(X, y, rcond=None)
    pred = X @ coef
    ss_res = float(((y - pred) ** 2).sum())
    ss_tot = float(((y - y.mean()) ** 2).sum()) or 1.0
    return coef, pred, 1.0 - ss_res / ss_tot


def fit_log(path, tail_max=2047, min_rpm=1000, ref_rpm=3000.0):
    """Identify FF0, FFk, A (spin-up), yaw authority b and the tail lag from a log.

    Regression on armed samples with the yaw loop active and the tail not saturated:
        tailc(t + lag) = FF0 + FFk*W + FFk*A/2 * Wdot/W + (W_ref/W) * r_dot / b_ref + c * r + drift * t
    (first-order expansion of sqrt(W^2 + A Wdot); authority b = b_ref * W / W_ref).
    The lag that fits best is a rough estimate of the tail motor lag.
    """
    import numpy as np
    cols, rows = load_log(path)
    need = ("ms", "state", "rpm", "tailc", "r")
    for n in need:
        if n not in cols:
            raise ValueError(f"log has no '{n}' column")
    ms = np.array([r[cols["ms"]] for r in rows])
    t = (ms - ms[0]) / 1000.0
    dt = float(np.median(np.diff(t))) if len(t) > 2 else 0.01
    if dt <= 0:
        dt = 0.01
    rpm = np.abs(np.array([r[cols["rpm"]] for r in rows]))
    tail = np.array([r[cols["tailc"]] for r in rows])
    rate = np.array([r[cols["r"]] for r in rows])
    state = np.array([r[cols["state"]] for r in rows])
    yact = np.array([r[cols["yact"]] for r in rows]) if "yact" in cols else np.ones(len(rows))
    yff = np.array([r[cols["yff"]] for r in rows]) if "yff" in cols else None

    n_s = max(1, int(round(0.025 / dt)))                 # +-25 ms smoothing
    rpm_s = np.array(_smooth(list(rpm), n_s))
    rate_s = np.array(_smooth(list(rate), n_s))
    wdot = np.gradient(rpm_s, dt)
    rdot = np.gradient(rate_s, dt)

    base = (np.isin(state, ARMED_STATES) & (yact > 0.5) & (rpm_s > min_rpm)
            & (tail > 60) & (tail < tail_max - 5) & (np.abs(rate_s) < 200))
    if base.sum() < 200:
        raise ValueError(f"only {int(base.sum())} usable samples: need the yaw loop active above {min_rpm} rpm")

    best = None
    for lag in range(0, int(0.12 / dt) + 1):           # tail command leads the measured motion by ~tau
        idx = np.nonzero(base[:len(base) - lag] if lag else base)[0]
        idx = idx[idx + lag < len(tail)]
        y = tail[idx]
        w = rpm_s[idx + lag]
        X = np.column_stack([np.ones(len(idx)), w, wdot[idx + lag] / w, rdot[idx + lag] * ref_rpm / w,
                             rate_s[idx + lag], t[idx]])
        coef, pred, r2 = _lstsq(X, y)
        if best is None or r2 > best[2]:
            best = (lag, coef, r2, idx, pred)
    lag, coef, r2, idx, pred = best
    ff0, ffk, c_acc, c_rdot, c_rate, drift = (float(v) for v in coef)
    acc = 2.0 * c_acc / ffk if abs(ffk) > 1e-9 else float("nan")
    b = abs(1.0 / c_rdot) if abs(c_rdot) > 1e-6 else float("nan")

    # static-only fit for comparison (what the firmware does today with yawFFMode 1)
    Xs = np.column_stack([np.ones(len(idx)), rpm_s[idx + lag]])
    cs, ps, r2s = _lstsq(Xs, tail[idx])

    return dict(
        samples=int(len(idx)), duration=float(t[-1]), lag_ms=lag * dt * 1000.0, r2=r2, r2_static=r2s,
        yawFF0=ff0, yawFFk=ffk, yawFFacc=acc, authority=b, damping=c_rate, drift_per_min=drift * 60.0,
        static_FF0=float(cs[0]), static_FFk=float(cs[1]),
        series=dict(t=t, rpm=rpm_s, wdot=wdot, tail=tail, yff=yff, idx=idx, lag=lag, pred=pred, pred_static=ps,
                    rate=rate_s),
    )
