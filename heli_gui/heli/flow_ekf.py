"""Python copy of heli_bringup/flow_ekf.h (same equations, same order) for testing and log replay.

    python -m heli.flow_ekf --sim                 simulated hover with a known truth: EKF vs the low-pass estimator
    python -m heli.flow_ekf LOG140.CSV            replay a flight log (fw 2.9+) through the EKF, plot it
    python -m heli.flow_ekf LOG140.CSV --flow-noise 0.2 --acc-noise 1.5    try other settings

Keep this file in step with flow_ekf.h: same states, same prediction, same updates.
"""

import argparse
import math
from dataclasses import dataclass

import numpy as np

G = 9.80665
PX, PY, VX, VY, BX, BY, H, VZ, BZ = range(9)
N = 9


@dataclass
class Cfg:
    acc_noise: float = 0.6
    bias_noise: float = 0.05
    acc_z_noise: float = 0.3
    bz_noise: float = 0.05
    bz_max: float = 3.0
    flow_noise: float = 0.3
    rng_noise: float = 0.03
    drag: float = 0.3
    gate: float = 5.0
    bias_max: float = 2.0


class FlowEkf:
    def __init__(self):
        self.reset()

    def reset(self):
        self.x = np.zeros(N)
        self.P = np.zeros((N, N))
        self.P[VX, VX] = self.P[VY, VY] = 0.25
        self.P[BX, BX] = self.P[BY, BY] = 0.25
        self.P[H, H] = 1.0
        self.P[VZ, VZ] = 0.25
        self.P[BZ, BZ] = 0.25
        self.h_init = False
        self.ratio = 0.0
        self.rng_rej_s = 0.0
        self.flow_acc = self.flow_rej = self.rng_rej = 0

    def lose_height(self):
        """Rangefinder gone: height unknown until the next reading sets it directly."""
        self.h_init = False
        self.x[VZ] = 0.0
        self.decorrelate(H, 1.0)
        self.decorrelate(VZ, 0.25)
        self.rng_rej_s = 0.0

    def decorrelate(self, k, var):
        self.P[k, :] = 0
        self.P[:, k] = 0
        self.P[k, k] = var

    def reset_vel(self):
        self.x[VX] = self.x[VY] = 0
        self.decorrelate(VX, 0.25)
        self.decorrelate(VY, 0.25)

    def zero_pos(self):
        self.x[PX] = self.x[PY] = 0
        self.decorrelate(PX, 0)
        self.decorrelate(PY, 0)

    def predict(self, dt, roll, pitch, r, psi, horiz, cfg, flying=True, a_up=0.0):
        ax = ay = kd = kb = 0.0
        qa = 3 * cfg.acc_noise
        if flying:
            rl = min(max(roll, -0.5), 0.5)
            pt = min(max(pitch, -0.5), 0.5)
            ax = -G * math.tan(pt)
            ay = G * math.tan(rl) / math.cos(pt)
            kd, kb, qa = cfg.drag, 1.0, cfg.acc_noise
        c, s = math.cos(psi), math.sin(psi)
        x = self.x
        vx, vy = x[VX], x[VY]
        x[PX] += (vx * c - vy * s) * dt
        x[PY] += (vx * s + vy * c) * dt
        x[VX] += (ax + kb * x[BX] - kd * vx + r * vy) * dt
        x[VY] += (ay + kb * x[BY] - kd * vy - r * vx) * dt
        vz = x[VZ]
        if self.h_init:                     # no height yet / lost: do not integrate the accelerometer
            x[VZ] += (a_up - x[BZ]) * dt
            x[H] += vz * dt
        else:
            x[VZ] = 0.0
        F = np.eye(N)
        F[PX, VX] = c * dt
        F[PX, VY] = -s * dt
        F[PY, VX] = s * dt
        F[PY, VY] = c * dt
        F[VX, VX] = 1 - kd * dt
        F[VX, VY] = r * dt
        F[VX, BX] = kb * dt
        F[VY, VX] = -r * dt
        F[VY, VY] = 1 - kd * dt
        F[VY, BY] = kb * dt
        F[H, VZ] = dt
        F[VZ, BZ] = -dt
        self.P = F @ self.P @ F.T
        self.P[VX, VX] += qa ** 2 * dt
        self.P[VY, VY] += qa ** 2 * dt
        if horiz and flying:
            self.P[BX, BX] += cfg.bias_noise ** 2 * dt
            self.P[BY, BY] += cfg.bias_noise ** 2 * dt
        self.P[VZ, VZ] += cfg.acc_z_noise ** 2 * dt
        if self.h_init:
            self.P[BZ, BZ] += cfg.bz_noise ** 2 * dt
        if not flying:
            self.decorrelate(BX, self.P[BX, BX])
            self.decorrelate(BY, self.P[BY, BY])
        if not horiz:
            self.reset_vel()
        self.symmetrize()

    def scalar_update(self, Hrow, nu, R):
        PHt = self.P @ Hrow
        S = R + Hrow @ PHt
        if not S > 1e-12:
            return
        self.x += PHt / S * nu
        self.P -= np.outer(PHt, PHt) / S

    def innov_var(self, Hrow, R):
        return R + Hrow @ self.P @ Hrow

    def update_flow(self, yx, yy, c, cfg):
        if not self.h_init:
            return False
        h = max(self.x[H], 0.05)
        R = cfg.flow_noise ** 2
        H1 = np.zeros(N)
        H2 = np.zeros(N)
        H1[VX] = c / h
        H1[H] = -c * self.x[VX] / h ** 2
        H2[VY] = c / h
        H2[H] = -c * self.x[VY] / h ** 2
        nu1 = yx - c * self.x[VX] / h
        nu2 = yy - c * self.x[VY] / h
        t1 = nu1 ** 2 / self.innov_var(H1, R)
        t2 = nu2 ** 2 / self.innov_var(H2, R)
        self.ratio = math.sqrt(max(t1, t2)) / cfg.gate
        if self.ratio > 1:
            self.flow_rej += 1
            return False
        self.scalar_update(H1, nu1, R)
        h = max(self.x[H], 0.05)
        H2[VY] = c / h
        H2[H] = -c * self.x[VY] / h ** 2
        nu2 = yy - c * self.x[VY] / h
        self.scalar_update(H2, nu2, R)
        self.clamp_bias(cfg)
        self.symmetrize()
        self.flow_acc += 1
        return True

    def clamp_bias(self, cfg):
        self.x[BX] = min(max(self.x[BX], -cfg.bias_max), cfg.bias_max)
        self.x[BY] = min(max(self.x[BY], -cfg.bias_max), cfg.bias_max)
        self.x[BZ] = min(max(self.x[BZ], -cfg.bz_max), cfg.bz_max)

    def update_range(self, rng, c, dt, cfg):
        sig = cfg.rng_noise + 0.02 * rng
        R = sig * sig
        if not self.h_init:
            self.x[H] = rng * c
            self.x[VZ] = 0
            self.decorrelate(H, R)
            self.decorrelate(VZ, 0.25)
            self.h_init = True
            return
        Hr = np.zeros(N)
        Hr[H] = 1 / c
        nu = rng - self.x[H] / c
        if nu ** 2 / self.innov_var(Hr, R) > cfg.gate ** 2:
            self.rng_rej += 1
            self.rng_rej_s += dt
            if self.rng_rej_s > 0.5:
                self.x[H] = rng * c
                self.decorrelate(H, R)
                self.rng_rej_s = 0
            return
        self.rng_rej_s = 0
        self.scalar_update(Hr, nu, R)
        self.x[H] = max(self.x[H], 0.0)
        self.clamp_bias(cfg)
        self.symmetrize()

    def symmetrize(self):
        self.P = 0.5 * (self.P + self.P.T)
        d = np.diag_indices(N)
        self.P[d] = np.maximum(self.P[d], 1e-9)


# ---------------------------------------------------------------- simulation with a known truth
def simulate(seed=1, T=60.0, cfg=None, lpf_hz=5.0, verbose=True, gust=0.3, gust_hz=None, drag=0.4,
             flow_res=0.08):
    """Hover with pilot-like tilt inputs, a 3 deg roll / -2 deg pitch trim offset, drag, yaw turns,
    height changes; flow quantised to 0.158 rad/s per count at 100 Hz with gyro-residual noise;
    18 Hz rangefinder. Returns RMS velocity / final position error for the EKF and the low-pass method.
    gust: m/s^2 of unmodelled force (white, or low-passed at gust_hz); drag: the true drag (EKF uses cfg.drag);
    flow_res: rad/s of white noise left after the gyro subtraction."""
    rng = np.random.default_rng(seed)
    cfg = cfg or Cfg()
    dt = 0.001
    n = int(T / dt)
    trim_r, trim_p = math.radians(3.0), math.radians(-2.0)     # tilt the IMU reads when hovering still
    gust_state = np.zeros(2)
    count = 0.158                                               # rad/s per count at 100 Hz
    ekf = FlowEkf()
    v = np.zeros(2)          # true level-body velocity
    p = np.zeros(2)          # true position
    h, vz = 0.8, 0.0
    psi = 0.0
    roll = trim_r
    pitch = trim_p
    carry = np.zeros(2)
    lpf_v = np.zeros(2)
    lpf_p = np.zeros(2)
    out = {k: [] for k in ("t", "v", "ekf_v", "lpf_v", "p", "ekf_p", "lpf_p", "h", "ekf_h", "trim", "ekf_trim")}
    t_last_pred = 0.0
    vz_last_pred = 0.0
    for k in range(n):
        t = k * dt
        # pilot: slow random tilt commands around the trim, a few seconds each
        if k % 2000 == 0:
            cmd_r = trim_r + math.radians(rng.uniform(-4, 4))
            cmd_p = trim_p + math.radians(rng.uniform(-4, 4))
            yaw_rate = rng.choice([0.0, 0.0, 0.5, -0.5])
            climb = rng.choice([0.0, 0.0, 0.2, -0.2]) if 0.4 < h < 1.6 else (0.2 if h <= 0.4 else -0.2)
        roll += (cmd_r - roll) * dt / 0.4
        pitch += (cmd_p - pitch) * dt / 0.4
        r = yaw_rate
        psi += r * dt
        vz += (climb - vz) * dt / 0.5
        h += vz * dt
        # true dynamics: tilt relative to the trim accelerates it
        a = np.array([-G * math.tan(pitch - trim_p), G * math.tan(roll - trim_r) / math.cos(pitch)])
        if gust_hz:                                             # coloured gusts / rotor forces
            al_g = dt * 2 * math.pi * gust_hz
            gust_state += al_g * (rng.normal(0, gust * math.sqrt(2 / al_g), 2) - gust_state)
            a += gust_state
        else:
            a += rng.normal(0, gust, 2)
        v += (a - drag * v + np.array([r * v[1], -r * v[0]])) * dt
        c, s = math.cos(psi), math.sin(psi)
        p += np.array([v[0] * c - v[1] * s, v[0] * s + v[1] * c]) * dt
        ct = math.cos(roll) * math.cos(pitch)

        if k % 5 == 0:                                          # 200 Hz prediction as in the firmware
            dtp = t - t_last_pred
            a_up = (vz - vz_last_pred) / dtp + rng.normal(0, 0.5) if dtp > 0 else 0.0
            ekf.predict(dtp, roll + rng.normal(0, 0.005), pitch + rng.normal(0, 0.005), r, psi,
                        True, cfg, True, a_up)
            t_last_pred = t
            vz_last_pred = vz
        if k % 55 == 0:                                         # 18 Hz rangefinder
            ekf.update_range(h / ct + rng.normal(0, 0.005 + 0.01 * h), ct, 0.055, cfg)
        if k % 10 == 0:                                         # 100 Hz flow frame
            trans = ct * v / h                                  # translational flow (rad/s), rotation removed
            meas = trans + rng.normal(0, flow_res, 2)           # residual of the gyro subtraction (vibration)
            carry += meas / count
            cnt = np.round(carry)
            carry -= cnt
            y = cnt * count
            ekf.predict(t - t_last_pred, roll, pitch, r, psi, True, cfg, True, 0.0)   # dt = 0 here
            t_last_pred = t
            ekf.update_flow(y[0], y[1], ct, cfg)
            # low-pass method (flowEst 0), with the measured height
            hm = h + rng.normal(0, 0.01)
            vraw = hm * y / ct * ct                             # firmware: v = hgt * flow (hgt tilt-corrected)
            al = 0.01 / (0.01 + 1 / (2 * math.pi * lpf_hz))
            lpf_v += al * (vraw - lpf_v)
            lpf_p += np.array([lpf_v[0] * c - lpf_v[1] * s, lpf_v[0] * s + lpf_v[1] * c]) * 0.01
            out["t"].append(t)
            out["v"].append(v.copy())
            out["ekf_v"].append(ekf.x[[VX, VY]].copy())
            out["lpf_v"].append(lpf_v.copy())
            out["p"].append(p.copy())
            out["ekf_p"].append(ekf.x[[PX, PY]].copy())
            out["lpf_p"].append(lpf_p.copy())
            out["h"].append(h)
            out["ekf_h"].append(ekf.x[H])
            out["trim"].append((math.degrees(trim_r), math.degrees(trim_p)))
            out["ekf_trim"].append((-math.degrees(math.atan(ekf.x[BY] / G)), math.degrees(math.atan(ekf.x[BX] / G))))
    for k_ in out:
        out[k_] = np.array(out[k_])
    ev = np.sqrt(np.mean(np.sum((out["ekf_v"] - out["v"]) ** 2, 1)))
    lv = np.sqrt(np.mean(np.sum((out["lpf_v"] - out["v"]) ** 2, 1)))
    ep = np.linalg.norm(out["ekf_p"][-1] - out["p"][-1])
    lp = np.linalg.norm(out["lpf_p"][-1] - out["p"][-1])
    eh = np.sqrt(np.mean((out["ekf_h"] - out["h"]) ** 2))
    # velocity lag: cross-correlation peak of estimate vs truth
    def lag(est):
        a = out["v"][:, 0] - out["v"][:, 0].mean()
        b = est[:, 0] - est[:, 0].mean()
        lags = range(0, 30)
        cc = [np.dot(a[: len(a) - L], b[L:]) for L in lags]
        return 10 * int(np.argmax(cc))
    res = dict(ekf_v_rms=ev, lpf_v_rms=lv, ekf_pos_err=ep, lpf_pos_err=lp, ekf_h_rms=eh,
               ekf_lag_ms=lag(out["ekf_v"]), lpf_lag_ms=lag(out["lpf_v"]),
               trim_true=out["trim"][-1], trim_ekf=out["ekf_trim"][-1],
               gated=ekf.flow_rej, used=ekf.flow_acc)
    if verbose:
        print(f"velocity error rms: EKF {ev:.3f} m/s   low-pass {lv:.3f} m/s")
        print(f"velocity lag:       EKF {res['ekf_lag_ms']} ms      low-pass {res['lpf_lag_ms']} ms")
        print(f"position error after {T:.0f} s: EKF {ep:.2f} m   low-pass {lp:.2f} m")
        print(f"height error rms: EKF {eh:.3f} m")
        print(f"trim roll/pitch: true {res['trim_true'][0]:+.1f}/{res['trim_true'][1]:+.1f} deg, "
              f"EKF {res['trim_ekf'][0]:+.1f}/{res['trim_ekf'][1]:+.1f} deg")
        print(f"flow frames used {ekf.flow_acc}, gated {ekf.flow_rej}")
    return res, out


# ---------------------------------------------------------------- log replay
def load_log(path):
    with open(path, encoding="utf-8", errors="replace") as fh:
        lines = fh.read().splitlines()
    hi = next(i for i, l in enumerate(lines) if l.startswith("ms,"))
    cols = lines[hi].split(",")
    rows = []
    for l in lines[hi + 1:]:
        v = l.split(",")
        if len(v) != len(cols):
            continue
        try:
            rows.append([float(x) for x in v])
        except ValueError:
            pass
    A = np.array(rows)
    return {c: A[:, i] for i, c in enumerate(cols)}


def replay(path, cfg, min_qual=40, min_hgt=0.08, max_hgt=3.0, plot=True):
    d = load_log(path)
    need = ["ffx", "ffy", "fgq", "fgp", "fq", "frng", "fhgt"]
    if any(c not in d for c in need):
        raise SystemExit("this log has no flow columns (needs firmware 2.9 or later)")
    t = d["ms"] / 1000
    ekf = FlowEkf()
    yaw0 = d["yaw"][0]
    last_rng = None
    last_rng_t = t[0]
    ev, mv, hs, trims, ratio = [], [], [], [], []
    for i in range(len(t)):
        dt = t[i] - t[i - 1] if i else 0.01
        roll, pitch = math.radians(d["roll"][i]), math.radians(d["pitch"][i])
        psi = math.radians(((d["yaw"][i] - yaw0) + 180) % 360 - 180)
        ct = math.cos(roll) * math.cos(pitch)
        valid = d["fq"][i] >= min_qual and min_hgt <= d["fhgt"][i] <= max_hgt
        horiz = ekf.flow_acc > 0 and (t[i] - getattr(ekf, "t_acc", -1e9)) < 0.3
        # firmware: flying = armed by RC (state 5) or failsafe, rotor above 1500 rpm
        flying = ("state" not in d or d["state"][i] in (5, 7)) and ("rpm" not in d or abs(d["rpm"][i]) > 1500)
        a_up = 0.0
        if "az" in d:                                           # firmware uses the quaternion; Euler here
            fD = (-math.sin(pitch) * d["ax"][i] + math.sin(roll) * math.cos(pitch) * d["ay"][i]
                  + math.cos(roll) * math.cos(pitch) * d["az"][i])
            a_up = -(fD + 1) * G
        if 0 < dt < 0.1:
            ekf.predict(dt, roll, pitch, math.radians(d["r"][i]), psi, horiz, cfg, flying, a_up)
        if d["frng"][i] > 0 and d["frng"][i] != last_rng:
            ekf.update_range(d["frng"][i] / 1000, ct, t[i] - last_rng_t, cfg)
            last_rng, last_rng_t = d["frng"][i], t[i]
        if valid and ekf.update_flow(d["ffx"][i] - d["fgq"][i], d["fgp"][i] - d["ffy"][i], ct, cfg):
            ekf.t_acc = t[i]
        ev.append(ekf.x[[VX, VY]].copy())
        mv.append([d["fhgt"][i] * (d["ffx"][i] - d["fgq"][i]), d["fhgt"][i] * (d["fgp"][i] - d["ffy"][i])]
                  if valid else [np.nan, np.nan])
        hs.append(ekf.x[H])
        trims.append((-math.degrees(math.atan(ekf.x[BY] / G)), math.degrees(math.atan(ekf.x[BX] / G))))
        ratio.append(ekf.ratio)
    ev, mv, hs, trims = np.array(ev), np.array(mv), np.array(hs), np.array(trims)
    print(f"{path}: {len(t)} rows, flow frames used {ekf.flow_acc}, gated {ekf.flow_rej}, range gated {ekf.rng_rej}")
    print(f"final trim roll {trims[-1, 0]:+.1f} deg, pitch {trims[-1, 1]:+.1f} deg")
    if plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(5, 1, sharex=True, figsize=(11, 10))
        for k, name in enumerate(("forward", "right")):
            ax[k].plot(t, mv[:, k], ".", ms=2, color="0.6", label="measured (one frame)")
            ax[k].plot(t, ev[:, k], label="EKF")
            if "fvx" in d:
                ax[k].plot(t, d["fvx" if k == 0 else "fvy"], label="firmware estimate", alpha=0.7)
            ax[k].set_ylabel(f"v {name} (m/s)")
            ax[k].legend(loc="upper right", fontsize=8)
            ax[k].set_ylim(-1.5, 1.5)
        ax[2].plot(t, d["fhgt"], ".", ms=2, color="0.6", label="rangefinder x tilt")
        ax[2].plot(t, hs, label="EKF height")
        ax[2].set_ylabel("h (m)")
        ax[2].legend(loc="upper right", fontsize=8)
        ax[3].plot(t, trims[:, 0], label="trim roll")
        ax[3].plot(t, trims[:, 1], label="trim pitch")
        ax[3].set_ylabel("deg")
        ax[3].legend(loc="upper right", fontsize=8)
        ax[4].plot(t, ratio)
        ax[4].axhline(1, color="r", lw=0.8)
        ax[4].set_ylabel("innovation / gate")
        ax[4].set_xlabel("time (s)")
        fig.suptitle(path)
        fig.tight_layout()
        plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--acc-noise", type=float, default=Cfg.acc_noise)
    ap.add_argument("--bias-noise", type=float, default=Cfg.bias_noise)
    ap.add_argument("--flow-noise", type=float, default=Cfg.flow_noise)
    ap.add_argument("--rng-noise", type=float, default=Cfg.rng_noise)
    ap.add_argument("--drag", type=float, default=Cfg.drag)
    ap.add_argument("--gate", type=float, default=Cfg.gate)
    ap.add_argument("--min-qual", type=float, default=40)
    a = ap.parse_args()
    cfg = Cfg(acc_noise=a.acc_noise, bias_noise=a.bias_noise, flow_noise=a.flow_noise, rng_noise=a.rng_noise,
              drag=a.drag, gate=a.gate)
    if a.sim or not a.log:
        simulate(cfg=cfg)
    else:
        replay(a.log, cfg, min_qual=a.min_qual)


if __name__ == "__main__":
    main()
