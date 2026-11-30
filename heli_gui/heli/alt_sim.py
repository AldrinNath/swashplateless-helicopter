"""Altitude-hold simulation: Python copy of heli_bringup/althold.h flying a vertical model of the helicopter.

    python -m heli.alt_sim                  standard flight, plots
    python -m heli.alt_sim --thrust 0.5     thrust per RPM^2 half of what the controller assumes (robustness)
    python -m heli.alt_sim --kv 3 --ki 1    other gains

Vertical model (from LOG133/134): rotor RPM follows the governor setpoint with 70 ms delay and a
280 ms lag; the setpoint ramps at govRamp 600 rpm/s; thrust ~ rpm^2 (hover 3100 rpm); climb
damping 0.5 /s; accelerometer: 1/rev (53 Hz) vibration 3 m/s^2 + 1 m/s^2 noise + 0.3 m/s^2 offset;
rangefinder 18 Hz, 5 mm + 1 %. Keep the controller part in step with althold.h.
"""

import argparse
import math
from dataclasses import dataclass

import numpy as np

from .flow_ekf import BZ, H, VZ, Cfg, FlowEkf

G = 9.80665


@dataclass
class AltParams:                      # = the altXxx parameters
    vz_max: float = 1.5
    deadzone: float = 0.2
    kv: float = 2.0
    ki: float = 0.5
    kh: float = 0.8
    max_hgt: float = 1.5
    min_hgt: float = 0.3
    gov_min_rpm: float = 800
    rpm_max_stick: float = 5000
    rpm_limit: float = 5000


class AltHold:
    """althold.h altService() / altRpmTarget(), one call per 10 ms."""

    def __init__(self, p):
        self.p = p
        self.engaged = False
        self.pending = False
        self.prev_sw = True
        self.holding = self.braking = False
        self.h_sp = self.vz_sp = self.a_cmd = 0.0
        self.rpm_i = self.rpm_cmd = 0.0
        self.hover_ref = 0.0
        self.catching = False
        self.catch_rpm = self.catch_thr = self.catch_sign = 0.0
        self.blend, self.blend_rpm = 1.0, 0.0
        self.brake_t = self.landed_t = None
        self.usable_t = self.unusable_t = None
        self.events = []
        self.wait_reason = None

    def stick_vz(self, thr):
        s = (thr - 0.5) * 2
        m = abs(s)
        if m <= self.p.deadzone:
            return 0.0
        return math.copysign(self.p.vz_max * min((m - self.p.deadzone) / max(1 - self.p.deadzone, 0.05), 1.0), s)

    def disengage(self, t, why, thr, stick_rpm):
        if self.engaged:
            self.catching = True
            self.catch_rpm = self.rpm_i
            self.catch_thr = thr
            self.catch_sign = 1.0 if stick_rpm > self.catch_rpm else -1.0
            self.blend = 1.0
            self.events.append((t, f"{why} - holding {self.catch_rpm:.0f} rpm"))
        self.engaged = False
        self.pending = False
        self.holding = self.braking = False

    def service(self, t, dt, switch, thr, h, vz, c, gov_sp, gov_target, height_ok, rng_rej_s=0.0, jump_age=1e9,
                rpm_now=None, stick_rpm=None, rpm_hover=3100.0):
        p = self.p
        rpm_now = gov_sp if rpm_now is None else rpm_now
        stick_rpm = gov_target if stick_rpm is None else stick_rpm
        if self.catching:
            moved = abs(thr - self.catch_thr) > 0.15
            crossed = (stick_rpm - self.catch_rpm) * self.catch_sign <= 0
            if stick_rpm <= 0 or moved or crossed:
                self.catching = False
                self.blend_rpm = self.catch_rpm
                self.blend = 1.0 if stick_rpm <= 0 else 0.0
                self.events.append((t, "throttle caught - stick back in control"))
        if self.blend < 1:
            self.blend = min(self.blend + dt / 0.5, 1.0)
        if switch and not self.prev_sw and not self.engaged:
            self.pending = True
        if not switch:
            self.pending = False
        self.prev_sw = switch
        jump_now, jump_recent = jump_age < 0.1, jump_age < 1.0
        usable = height_ok and rng_rej_s == 0 and not jump_recent
        if usable:
            self.usable_t = self.usable_t if self.usable_t is not None else t
            self.unusable_t = None
        else:
            self.usable_t = None
            self.unusable_t = self.unusable_t if self.unusable_t is not None else t
        if not switch:
            self.disengage(t, "switch off", thr, stick_rpm)
            return
        if self.engaged and (jump_now or rng_rej_s > 0.25):
            self.disengage(t, "rangefinder jumped", thr, stick_rpm)
            return
        if self.engaged and self.unusable_t is not None and t - self.unusable_t > 0.3:
            self.disengage(t, "rangefinder lost", thr, stick_rpm)
            return
        if not self.engaged:
            if not self.pending:
                return
            ref = self.hover_ref if self.hover_ref > 0 else rpm_hover
            why = None
            if not (self.usable_t is not None and t - self.usable_t > 0.3):
                why = "rangefinder not steady"
            elif h < p.min_hgt:
                why = "below the min height"
            elif h > p.max_hgt:
                why = "above the ceiling"
            elif abs(vz) > 0.3:
                why = "climbing / descending"
            elif abs(rpm_now - ref) > 0.10 * ref or abs(gov_sp - ref) > 0.10 * ref:
                why = "rotor RPM far from hover"
            elif self.catching or self.blend < 1:
                why = "throttle hand-back still running"
            if why:
                self.wait_reason = why
                return
            c_ = max(c, 0.7)
            self.engaged = True
            self.pending = False
            self.rpm_i = self.hover_ref if self.hover_ref > 0 else gov_sp * math.sqrt(c_)
            self.rpm_cmd = self.rpm_i / math.sqrt(c_)
            self.holding = False
            self.braking = True
            self.brake_t = t
            self.landed_t = None
            self.events.append((t, f"engaged at {h:.2f} m, {gov_sp:.0f} rpm"))
            return
        sv = self.stick_vz(thr)
        if sv != 0:
            self.vz_sp = sv
            self.holding = self.braking = False
        else:
            if not self.holding and not self.braking:
                self.braking, self.brake_t = True, t
            if self.braking:
                self.vz_sp = 0.0
                if abs(vz) < 0.15 or t - self.brake_t > 1.5:
                    self.braking, self.holding, self.h_sp = False, True, h
            if self.holding:
                lim = 0.5 * p.vz_max
                self.vz_sp = min(max(p.kh * (self.h_sp - h), -lim), lim)
        self.vz_sp = min(self.vz_sp, 0.8 * (p.max_hgt - 0.05 - h))
        down = max(0.25, min(p.vz_max, 0.8 * (h - 0.1)))
        self.vz_sp = max(self.vz_sp, -down)
        if h < 0.10 and sv < 0:
            self.landed_t = self.landed_t if self.landed_t is not None else t
            if t - self.landed_t > 1.0:
                self.disengage(t, "landed", thr, stick_rpm)
                return
        else:
            self.landed_t = None
        e = self.vz_sp - vz
        self.a_cmd = min(max(p.kv * e, -2.5), 3.0)
        c_ = max(c, 0.7)
        lo, hi = p.gov_min_rpm, min(p.rpm_max_stick, p.rpm_limit - 300)
        cmd = self.rpm_i * math.sqrt(max(1 + self.a_cmd / G, 0.3) / c_)
        sat_hi, sat_lo = cmd >= hi, cmd <= lo
        ramping = abs(gov_target - gov_sp) > 100
        if not ramping and not (sat_hi and e > 0) and not (sat_lo and e < 0):
            self.rpm_i += p.ki * e * dt * self.rpm_i / (2 * G)
        if sv < 0 and h < 0.25 and vz > -0.1:            # landing in ground effect
            self.rpm_i -= 0.03 * self.rpm_i * dt
        self.rpm_i = min(max(self.rpm_i, lo), hi)
        self.rpm_cmd = min(max(cmd, lo), hi)
        if h > 0.3:
            self.hover_ref = self.rpm_i

    def rpm_target(self, stick_rpm):
        if self.engaged:
            return self.rpm_cmd
        if self.catching:
            return 0.0 if stick_rpm <= 0 else self.catch_rpm
        if self.blend < 1:
            if stick_rpm <= 0:
                return 0.0
            return self.blend_rpm + (stick_rpm - self.blend_rpm) * self.blend
        return stick_rpm


def stick_to_rpm(thr, hover=3100.0, hover_pct=50.0, lo=800.0, hi=5000.0, flat=0.5):
    """governor throttle curve (heli_bringup.ino stickToRpm, thrCurve 1)"""
    if thr < 0.05:
        return 0.0
    s = min(max((thr - 0.05) / 0.95, 0), 1)
    h = (hover_pct - 5) / 95
    u = (s - h) / h if s < h else (s - h) / (1 - h)
    v = (1 - flat) * u + flat * u ** 3
    return hover + v * (hover - lo) if v < 0 else hover + v * (hi - hover)


def pilot(t):
    """(switch, throttle 0..1, manual): hovering by hand at 0.6 m, then alt hold: climb, hold, descend, land."""
    if t < 1.0:
        return False, 0.50, True                     # manual hover (pilot holds the hover RPM)
    if t < 5:
        return True, 0.53, False                     # switch on, stick near centre: hold
    if t < 5.8:
        return True, 1.00, False                     # full up: +1.5 m/s
    if t < 10:
        return True, 0.50, False                     # centre: stop and hold
    if t < 12:
        return True, 0.25, False                     # 25 %: -0.47 m/s
    if t < 16:
        return True, 0.45, False                     # centre band: hold
    return True, 0.0, False                          # full down: land (slows near the floor)


def simulate(thrust=1.0, ap=None, T=27.0, seed=0, hover=3100.0, verbose=True, gov_ramp=600.0, obstruct=None,
             hover_pct=50.0):
    """obstruct = (t0, t1, d): something d m tall under the helicopter from t0 to t1 (the range reads d less)"""
    rng = np.random.default_rng(seed)
    ap = ap or AltParams()
    cfg = Cfg()
    ctl = AltHold(ap)
    ekf = FlowEkf()
    dt = 0.001
    hover_true = hover / math.sqrt(thrust)            # the RPM that really hovers this helicopter
    h, vz = 0.6, 0.0
    rpm = sp = hover_true                             # hovering at 0.6 m, flown by hand
    sp_hist = [sp] * 70
    tau, ramp = 0.28, gov_ramp
    bias = 0.3
    acc_sum, acc_n = 0.0, 0
    t_pred = 0.0
    log = {k: [] for k in ("t", "h", "ekf_h", "vz", "ekf_vz", "vz_sp", "h_sp", "rpm", "rpm_cmd", "rpm_i", "thr", "eng")}
    target = sp
    on_ground = False
    last_rng, jump_t = None, -1e9
    for k in range(int(T / dt)):
        t = k * dt
        switch, thr, manual = pilot(t)
        # governor: setpoint ramps to the target, rpm follows with delay + lag
        if target <= 0:
            sp = 0.0
        else:
            if sp == 0:
                sp = max(rpm, 1000)
            sp = min(sp + ramp * dt, target) if sp < target else max(sp - ramp * dt, target)
        sp_hist.append(sp)
        rpm += (sp_hist[-70] - rpm) * dt / tau
        # vertical dynamics
        c = 1.0
        a = G * (thrust * (rpm / hover) ** 2 * c - 1) - 0.5 * vz + rng.normal(0, 0.3)
        a += G * 0.1 * max(0.0, 1 - h / 0.4) * (rpm / hover) ** 2       # ground effect below 0.4 m
        if on_ground and a <= 0:
            a, vz = 0.0, 0.0
        else:
            on_ground = False
        vz += a * dt
        h += vz * dt
        if h <= 0:
            h, vz, on_ground = 0.0, 0.0, True
            a = 0.0
        # accelerometer (earth vertical), averaged per EKF step like flowGyroSample
        a_meas = a + 3.0 * math.sin(2 * math.pi * 53 * t) + rng.normal(0, 1.0) + bias
        acc_sum += a_meas
        acc_n += 1
        if k % 5 == 0 and k:
            ekf.predict(t - t_pred, 0, 0, 0, 0, False, cfg, False, acc_sum / acc_n)
            acc_sum, acc_n, t_pred = 0.0, 0, t
        if k % 55 == 0:
            rng_m = h + 0.06 + rng.normal(0, 0.005 + 0.01 * h)          # sensor 6 cm above the skids
            if obstruct and obstruct[0] <= t < obstruct[1]:
                rng_m -= obstruct[2]
            rng_m = max(rng_m, 0.02)
            if last_rng is not None and abs(rng_m - last_rng) > 0.2:      # flow.h jump detector
                jump_t = t
            last_rng = rng_m
            ekf.update_range(rng_m, 1.0, 0.055, cfg)
        ekf_h = ekf.x[H] - 0.06
        if k % 10 == 0:                                                   # altService at 100 Hz
            height_ok = ekf.h_init
            stick_rpm = stick_to_rpm(thr, hover=hover_true, hover_pct=hover_pct)
            ctl.service(t, 0.01, switch, thr, ekf.x[H], ekf.x[VZ], 1.0, sp, target, height_ok, ekf.rng_rej_s,
                        t - jump_t, rpm_now=rpm, stick_rpm=stick_rpm, rpm_hover=hover_true)
            if manual is True:
                target = hover_true                   # pilot flies the hover by hand
            elif manual:
                target = hover_true * manual          # pilot holds this fraction of hover RPM by hand
            else:
                target = ctl.rpm_target(stick_rpm)
            log["t"].append(t)
            log["h"].append(h)
            log["ekf_h"].append(ekf_h)
            log["vz"].append(vz)
            log["ekf_vz"].append(ekf.x[VZ])
            log["vz_sp"].append(ctl.vz_sp if ctl.engaged else np.nan)
            log["h_sp"].append(ctl.h_sp - 0.06 if ctl.engaged and ctl.holding else np.nan)
            log["rpm"].append(rpm)
            log["rpm_cmd"].append(target)
            log["rpm_i"].append(ctl.rpm_i if ctl.engaged else np.nan)
            log["thr"].append(thr)
            log["eng"].append(ctl.engaged)
    for k_ in log:
        log[k_] = np.array(log[k_], dtype=float)
    if verbose:
        report(log, ctl, ekf, thrust)
    return log, ctl


def report(log, ctl, ekf, thrust):
    t = log["t"]
    print(f"thrust per rpm^2 x{thrust}")
    for tt, what in ctl.events:
        print(f"  {tt:5.2f} s  {what}")
    def seg(a, b):
        return (t >= a) & (t < b)
    print(f"  hold after engaging: height {np.min(log['h'][seg(1, 5)]):.2f}..{np.max(log['h'][seg(1, 5)]):.2f} m (was 0.60)")
    print(f"  climb at full stick: vz max {np.max(log['vz'][seg(5, 6)]):.2f} m/s (asked 1.50)")
    s = seg(8.0, 10)
    print(f"  after releasing: peak {np.max(log['h'][seg(5.8, 10)]):.2f} m, held {np.nanmean(log['h_sp'][s]):.2f} m, "
          f"wander in hold {np.ptp(log['h'][s]) * 100:.1f} cm")
    print(f"  descent at 25 % stick: vz {np.min(log['vz'][seg(10.5, 12)]):.2f} m/s (asked -0.47); "
          f"hold after it {np.min(log['h'][seg(14, 16)]):.2f}..{np.max(log['h'][seg(14, 16)]):.2f} m")
    land = seg(16, t[-1] + 1)
    hit = np.flatnonzero(log["h"][land] < 0.01)
    vz_land = log["vz"][land][hit[0] - 1] if len(hit) else np.nan
    eng = log["eng"] > 0
    print(f"  touchdown speed {vz_land:.2f} m/s; rpm while engaged {np.min(log['rpm'][eng]):.0f}..{np.max(log['rpm'][eng]):.0f}")
    print(f"  learned hover rpm {np.nanmean(log['rpm_i'][seg(14, 16)]):.0f}; EKF height error rms "
          f"{np.sqrt(np.nanmean((log['ekf_h'] - log['h']) ** 2)) * 100:.1f} cm, accel offset learned "
          f"{ekf.x[BZ]:+.2f} (true +0.30)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--thrust", type=float, default=1.0)
    ap.add_argument("--kv", type=float, default=AltParams.kv)
    ap.add_argument("--ki", type=float, default=AltParams.ki)
    ap.add_argument("--kh", type=float, default=AltParams.kh)
    ap.add_argument("--gov-ramp", type=float, default=600.0)
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()
    log, _ = simulate(thrust=a.thrust, ap=AltParams(kv=a.kv, ki=a.ki, kh=a.kh), gov_ramp=a.gov_ramp)
    if not a.no_plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
        t = log["t"]
        ax[0].plot(t, log["h"], label="true height")
        ax[0].plot(t, log["ekf_h"], label="EKF", alpha=0.7)
        ax[0].plot(t, log["h_sp"], "--", label="held height")
        ax[0].set_ylabel("m")
        ax[1].plot(t, log["vz"], label="true climb")
        ax[1].plot(t, log["vz_sp"], "--", label="climb setpoint")
        ax[1].set_ylabel("m/s")
        ax[2].plot(t, log["rpm"], label="rpm")
        ax[2].plot(t, log["rpm_cmd"], label="target", alpha=0.7)
        ax[2].plot(t, log["rpm_i"], ":", label="learned hover")
        ax[3].plot(t, log["thr"] * 100, label="throttle stick %")
        ax[3].plot(t, log["eng"] * 100, label="engaged")
        for x in ax:
            x.legend(loc="upper right", fontsize=8)
        ax[-1].set_xlabel("s")
        fig.tight_layout()
        plt.show()


if __name__ == "__main__":
    main()
