#!/usr/bin/env python3
"""
Step-response system identification for the swashplateless roll rig.

  capture : runs an open-loop amplitude step on the Teensy (roll_closed_loop
            firmware, 'step' command), saves the CSV, then analyzes it.
  analyze : fits a roll model to a saved step, checks the current PID gains,
            suggests new gains, and says whether a (higher-order) lead
            compensator would buy more bandwidth.

Model fitted (amp -> roll):

            b * exp(-tau*s)
  P(s) = ------------------------------
          (ta*s + 1) (s^2 + c*s + k)

  k > 0 : pendulum-like rig, natural frequency sqrt(k)
  k < 0 : rig falls over on its own (inverted pendulum)
  tau   : pure delay (rotor/blade response, sensor, computation)
  ta    : first-order actuator lag

The controller model reproduces the firmware exactly: 1 kHz loop, RBJ
biquad low-pass on the angle, notches at 1x/2x rotor + low-pass on the
rate, P and I on the filtered angle, D on the filtered gyro rate,
integral updated before the output is formed.

Usage:
  Close the Arduino Serial Monitor first (the script needs the port).

    python step_identify.py capture --port COM5 --base 600 --phase0 103 --amp 150
    python step_identify.py analyze step_20261102_153000.csv

Needs:  pip install numpy scipy matplotlib pyserial
"""

import argparse
import datetime
import math
import sys
import time

import numpy as np

try:
    from scipy import linalg, optimize, signal
except ImportError:
    sys.exit("This script needs SciPy:  pip install numpy scipy matplotlib pyserial")

DT = 0.001                  # firmware IMU / control period (1 kHz)
NOTCH_Q = 2.0
BUTTERWORTH_Q = 0.7071
DEFAULT_MAX_THROTTLE = 1800.0

PM_TARGET_DEG = 45.0        # phase margin the suggested gains must keep
GM_FACTOR = 2.0             # must stay stable at 0.5x and 2x loop gain (6 dB)


# =====================================================================
# LOADING
# =====================================================================

def load_step_file(path):
    """Reads a saved capture or a pasted Serial Monitor log."""

    meta = {}
    rows = []

    with open(path, encoding="utf-8", errors="replace") as f:

        for line in f:

            line = line.strip()

            # Arduino IDE timestamps look like "12:00:00.123 -> text"
            if "->" in line:
                line = line.split("->", 1)[1].strip()

            line = line.lstrip("#").strip()

            if not line:
                continue

            if line.startswith("STEP_BEGIN"):

                for item in line.split(",")[1:]:

                    if "=" in item:

                        key, value = item.split("=", 1)

                        try:
                            meta[key.strip()] = float(value)
                        except ValueError:
                            pass

                rows = []          # keep only the last step in a log
                continue

            parts = line.split(",")

            if len(parts) != 5:
                continue

            try:
                rows.append([float(p) for p in parts])
            except ValueError:
                continue

    if len(rows) < 100:
        sys.exit(f"{path}: found only {len(rows)} data rows - is this a step capture?")

    return meta, np.array(rows)


def resample(data):
    """Uniform 1 kHz grid. Amp is held (it is a step), the rest interpolated."""

    data = data[np.argsort(data[:, 0])]

    keep = np.concatenate(([True], np.diff(data[:, 0]) > 0))
    data = data[keep]

    t_raw = data[:, 0]
    t = np.arange(t_raw[0], t_raw[-1], DT)

    index = np.clip(np.searchsorted(t_raw, t, side="right") - 1, 0, len(t_raw) - 1)

    return {
        "t": t - t[0],
        "amp": data[index, 1],
        "roll": np.interp(t, t_raw, data[:, 2]),
        "rate": np.interp(t, t_raw, data[:, 3]),
        "rpm": np.interp(t, t_raw, data[:, 4]),
    }


# =====================================================================
# MODEL AND FIT
# =====================================================================

def plant_tf(k, c, b, ta):

    den = np.array([1.0, c, k])

    if ta > 1e-4:
        den = np.polymul([ta, 1.0], den)

    return np.array([b]), den


def simulate_open_loop(p, t, u):
    """Roll and roll rate of the model for input u (held at 0 before t=0)."""

    k, c, b, tau, ta, theta_eq = p

    u_delayed = np.interp(t - tau, t, u, left=0.0)

    num, den = plant_tf(k, c, b, ta)

    numd, dend, _ = signal.cont2discrete((num, den), DT, method="zoh")
    theta = signal.lfilter(numd.ravel(), dend, u_delayed)

    numr, denr, _ = signal.cont2discrete((np.polymul(num, [1.0, 0.0]), den), DT, method="zoh")
    rate = signal.lfilter(numr.ravel(), denr, u_delayed)

    return theta + theta_eq, rate


def fit_model(d):

    t, u, roll = d["t"], d["amp"], d["roll"]

    # Zero-phase smoothing of the gyro (no added delay)
    b_lp, a_lp = signal.butter(2, 15.0, fs=1.0 / DT)
    rate = signal.filtfilt(b_lp, a_lp, d["rate"])

    on = np.abs(u) > 0.5

    if not on.any():
        sys.exit("The amp never changes in this file - nothing to identify.")

    first_on = int(np.argmax(on))
    last_on = len(u) - 1 - int(np.argmax(on[::-1]))

    amp = float(u[first_on])

    theta_pre = float(np.mean(roll[:max(first_on, 10)]))

    end = slice(max(first_on, last_on - int(0.5 / DT)), last_on + 1)
    d_theta = float(np.mean(roll[end])) - theta_pre

    # Early slope after the step tells the sign of b, even for an unstable rig
    early = slice(first_on, min(first_on + int(0.4 / DT), last_on))
    slope_sign = np.sign(np.mean(roll[early]) - theta_pre) * np.sign(amp) or 1.0

    # A gyro column with no signal (dead gyro / read bug) must not be fitted
    if np.std(rate) < 0.1:
        print("WARNING: gyro rate column is flat - fitting the roll angle only."
              " Check the gyro (readMPU6050 must request 10 bytes).")
        rate_weight = 0.0
    else:
        rate_weight = 0.5 * np.std(roll) / np.std(rate)

    def residual(p):

        theta, rate_model = simulate_open_loop(p, t, u)

        r = np.concatenate([theta - roll, rate_weight * (rate_model - rate)])

        return np.nan_to_num(np.clip(r, -1e4, 1e4), nan=1e4)

    lower = np.array([-300.0, -2.0, -1e5, 0.0, 0.0, -90.0])
    upper = np.array([3000.0, 300.0, 1e5, 0.3, 0.5, 90.0])

    starts = []

    for fn in (0.5, 1.0, 2.0, 4.0):

        for zeta in (0.05, 0.3, 1.0):

            for ta in (0.002, 0.05):

                k = (2 * math.pi * fn) ** 2

                b = k * d_theta / amp if abs(d_theta) > 0.05 else slope_sign * k * 0.01

                starts.append([k, 2 * zeta * math.sqrt(k), b, 0.03, ta, theta_pre])

    # Starts for a rig that falls over (negative stiffness)
    for k in (-1.0, -10.0):
        starts.append([k, 1.0, slope_sign * 1.0, 0.03, 0.01, theta_pre])

    best = None

    for p0 in starts:

        p0 = np.clip(np.array(p0, dtype=float), lower + 1e-6, upper - 1e-6)

        try:
            result = optimize.least_squares(residual, p0, bounds=(lower, upper),
                                            x_scale="jac", max_nfev=300)
        except (ValueError, np.linalg.LinAlgError):
            continue

        if best is None or result.cost < best.cost:
            best = result

    if best is None:
        sys.exit("Model fit failed")

    p = best.x

    theta_model, _ = simulate_open_loop(p, t, u)

    ss_res = float(np.sum((roll - theta_model) ** 2))
    ss_tot = float(np.sum((roll - np.mean(roll)) ** 2))

    fit = {
        "p": p,
        "r2": 1.0 - ss_res / max(ss_tot, 1e-12),
        "rms": math.sqrt(ss_res / len(roll)),
        "theta_model": theta_model,
        "rate_smooth": rate,
        "step_amp": amp,
        "d_theta": d_theta,
    }

    return fit


# =====================================================================
# FIRMWARE-EXACT DISCRETE FILTERS
# =====================================================================

def biquad_lowpass(fc):
    """Same formulas and pass-through rule as lowpassSet() in the firmware."""

    fs = 1.0 / DT

    if fc <= 0 or fc > 0.45 * fs:
        return np.array([1.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0])

    w0 = 2 * math.pi * fc / fs
    alpha = math.sin(w0) / (2 * BUTTERWORTH_Q)
    c = math.cos(w0)
    a0 = 1 + alpha

    b = np.array([(1 - c) / 2, 1 - c, (1 - c) / 2]) / a0
    a = np.array([1.0, -2 * c / a0, (1 - alpha) / a0])

    return b, a


def biquad_notch(f0):
    """Same formulas and pass-through rule as notchSet() in the firmware."""

    fs = 1.0 / DT

    if f0 < 5.0 or f0 > 0.45 * fs:
        return np.array([1.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0])

    w0 = 2 * math.pi * f0 / fs
    alpha = math.sin(w0) / (2 * NOTCH_Q)
    c = math.cos(w0)
    a0 = 1 + alpha

    b = np.array([1.0, -2 * c, 1.0]) / a0
    a = np.array([1.0, -2 * c / a0, (1 - alpha) / a0])

    return b, a


def tf_to_ss_discrete(b, a):
    """Discrete transfer function -> (A, B, C, D), empty state if static."""

    b = np.trim_zeros(np.asarray(b, dtype=float), "b")
    a = np.trim_zeros(np.asarray(a, dtype=float), "b")

    if len(a) <= 1 and len(b) <= 1:
        gain = b[0] / a[0] if len(b) else 0.0
        return np.zeros((0, 0)), np.zeros((0, 1)), np.zeros((1, 0)), np.array([[gain]])

    n = max(len(a), len(b))
    b = np.concatenate([b, np.zeros(n - len(b))])
    a = np.concatenate([a, np.zeros(n - len(a))])

    A, B, C, D = signal.tf2ss(b, a)

    return A, B, C, D


def series(ss1, ss2):
    """ss2 after ss1 (single input, single output)."""

    A1, B1, C1, D1 = ss1
    A2, B2, C2, D2 = ss2

    n1, n2 = A1.shape[0], A2.shape[0]

    A = np.zeros((n1 + n2, n1 + n2))
    A[:n1, :n1] = A1
    A[n1:, :n1] = B2 @ C1
    A[n1:, n1:] = A2

    B = np.vstack([B1, B2 @ D1])
    C = np.hstack([D2 @ C1, C2])
    D = D2 @ D1

    return A, B, C, D


def freq_response_discrete(b, a, z):
    return np.polyval(b[::-1], 1 / z) / np.polyval(a[::-1], 1 / z)


# =====================================================================
# CLOSED LOOP (linear, for stability and margins)
# =====================================================================

class Loop:
    """Discrete closed loop identical in structure to the firmware."""

    def __init__(self, p, sign, anglpf, ratelpf, rotor_hz):

        self.p = np.array(p, dtype=float)
        self.sign = sign

        self.angle_filter = biquad_lowpass(anglpf)

        rate_chain = [biquad_notch(rotor_hz), biquad_notch(2 * rotor_hz), biquad_lowpass(ratelpf)]
        self.rate_chain = rate_chain

        ss = tf_to_ss_discrete(*rate_chain[0])

        for stage in rate_chain[1:]:
            ss = series(ss, tf_to_ss_discrete(*stage))

        self.rate_ss = ss
        self.angle_ss = tf_to_ss_discrete(*self.angle_filter)

    def plant_ss(self, gain=1.0):

        k, c, b, tau, ta, _ = self.p

        b_eff = b * self.sign * gain

        if ta > 1e-4:
            A = np.array([[0, 1, 0], [-k, -c, b_eff], [0, 0, -1 / ta]])
            B = np.array([[0], [0], [1 / ta]])
        else:
            A = np.array([[0, 1], [-k, -c]])
            B = np.array([[0], [b_eff]])

        C = np.zeros((2, A.shape[0]))
        C[0, 0] = 1.0
        C[1, 1] = 1.0

        Ad, Bd, Cd, _, _ = signal.cont2discrete((A, B, C, np.zeros((2, 1))), DT, method="zoh")

        return Ad, Bd, Cd

    def delay_samples(self, extra_s=0.0):
        return max(0, int(round((self.p[3] + extra_s) / DT)))

    def closed_loop_matrix(self, kp, ki, kd, gain=1.0, extra_delay_s=0.0):

        Ap, Bp, Cp = self.plant_ss(gain)
        Aa, Ba, Ca, Da = self.angle_ss
        Ar, Br, Cr, Dr = self.rate_ss

        n_delay = self.delay_samples(extra_delay_s)

        npl, na, nr = Ap.shape[0], Aa.shape[0], Ar.shape[0]

        # State: [plant | delay line | angle filter | rate filters | integral]
        # The integral state is left out when ki = 0: it would otherwise sit
        # at an eigenvalue of exactly 1 and look like an instability.
        has_integral = ki != 0.0

        ip = slice(0, npl)
        idl = slice(npl, npl + n_delay)
        ia = slice(npl + n_delay, npl + n_delay + na)
        ir = slice(ia.stop, ia.stop + nr)
        ii = ir.stop

        n = ii + 1 if has_integral else ii

        theta = np.zeros(n)
        theta[ip] = Cp[0]

        theta_dot = np.zeros(n)
        theta_dot[ip] = Cp[1]

        y_angle = np.zeros(n)
        y_angle[ia] = Ca[0]
        y_angle += Da[0, 0] * theta

        y_rate = np.zeros(n)
        y_rate[ir] = Cr[0]
        y_rate += Dr[0, 0] * theta_dot

        # Firmware: integral += ki*e*dt, then u = kp*e + integral - kd*rate, e = -angle
        u = -(kp + ki * DT) * y_angle - kd * y_rate

        if has_integral:
            u[ii] += 1.0

        M = np.zeros((n, n))

        u_delayed = u if n_delay == 0 else np.eye(n)[idl.stop - 1]

        M[ip] = Ap @ np.eye(n)[ip] + np.outer(Bp[:, 0], u_delayed)

        if n_delay > 0:
            M[idl.start] = u
            for j in range(1, n_delay):
                M[idl.start + j, idl.start + j - 1] = 1.0

        if na:
            M[ia] = Aa @ np.eye(n)[ia] + np.outer(Ba[:, 0], theta)

        if nr:
            M[ir] = Ar @ np.eye(n)[ir] + np.outer(Br[:, 0], theta_dot)

        if has_integral:
            M[ii, ii] = 1.0
            M[ii] += -ki * DT * y_angle

        return M

    def is_stable(self, kp, ki, kd, gain=1.0, extra_delay_s=0.0):

        M = self.closed_loop_matrix(kp, ki, kd, gain, extra_delay_s)

        return np.max(np.abs(np.linalg.eigvals(M))) < 1.0 - 1e-6

    def plant_response(self, f):
        """Discrete plant (with delay) from amp to roll and to roll rate."""

        z = np.exp(1j * 2 * np.pi * f * DT)

        Ap, Bp, Cp = self.plant_ss()

        n_delay = self.delay_samples()

        eye = np.eye(Ap.shape[0])

        p_theta = np.empty(len(z), dtype=complex)
        p_rate = np.empty(len(z), dtype=complex)

        for i, zi in enumerate(z):

            x = np.linalg.solve(zi * eye - Ap, Bp[:, 0])

            p_theta[i] = Cp[0] @ x
            p_rate[i] = Cp[1] @ x

        delay = z ** (-n_delay)

        return z, p_theta * delay, p_rate * delay

    def filter_responses(self, z):

        fa = freq_response_discrete(*self.angle_filter, z)

        fr = np.ones_like(z)

        for stage in self.rate_chain:
            fr *= freq_response_discrete(*stage, z)

        return fa, fr

    def loop_components(self, f):
        """Frequency-response pieces so L = kp*A1 + ki*A2 + kd*A3."""

        z, p_theta, p_rate = self.plant_response(f)

        fa, fr = self.filter_responses(z)

        integrator = DT * z / (z - 1)

        a1 = fa * p_theta
        a2 = integrator * fa * p_theta
        a3 = fr * p_rate

        return a1, a2, a3

    def margins(self, kp, ki, kd, f):

        a1, a2, a3 = self.loop_components(f)

        return margins_from_loop(kp * a1 + ki * a2 + kd * a3, f)


def margins_from_loop(L, f):
    """Crossover (highest |L| = 1 crossing), phase margin, gain margin."""

    mag = np.abs(L)

    above = mag >= 1.0
    crossings = np.where(above[:-1] & ~above[1:])[0]

    if len(crossings) == 0:
        return None, None, None

    i = crossings[-1]

    # Linear interpolation in log-magnitude
    m0, m1 = math.log(mag[i]), math.log(mag[i + 1])
    frac = m0 / (m0 - m1) if m0 != m1 else 0.0

    fc = f[i] * (f[i + 1] / f[i]) ** frac

    phase = np.angle(L[i] + frac * (L[i + 1] - L[i]), deg=True)

    pm = (phase + 180.0) % 360.0

    if pm > 180.0:
        pm -= 360.0

    # Phase crossovers (L crosses the negative real axis) above the gain crossover
    gm_db = None

    j = np.arange(i, len(f) - 1)

    mask = (L.real[j] < 0) & (np.sign(L.imag[j]) != np.sign(L.imag[j + 1]))

    if mask.any():
        gm_db = float(np.min(-20 * np.log10(np.maximum(np.abs(L[j[mask]]), 1e-12))))

    return fc, pm, gm_db


# =====================================================================
# DESIGN
# =====================================================================

def robust(loop, kp, ki, kd, fc_hz):
    """Stable at nominal, 0.5x and 2x gain, and with the delay a 45 deg PM allows."""

    if fc_hz is None or fc_hz <= 0:
        return False

    if not loop.is_stable(kp, ki, kd):
        return False

    if not loop.is_stable(kp, ki, kd, gain=1.0 / GM_FACTOR):
        return False

    if not loop.is_stable(kp, ki, kd, gain=GM_FACTOR):
        return False

    extra = math.radians(PM_TARGET_DEG) / (2 * math.pi * fc_hz)

    return loop.is_stable(kp, ki, kd, extra_delay_s=extra)


MS_MAX = 2.0        # peak |1/(1+L)|: implies >= 6 dB gain margin, >= 29 deg PM
MT_MAX = 1.3        # peak tracking response: limits overshoot


def design(loop, f_full):
    """
    PID with the highest TRACKING bandwidth (roll follows the target) that
    keeps peak sensitivity <= 2, tracking peak <= 1.3, and passes the
    eigenvalue robustness checks.
    """

    f = np.logspace(-2, 2, 700)

    z, p_theta, p_rate = loop.plant_response(f)

    fa, fr = loop.filter_responses(z)

    integrator = DT * z / (z - 1)

    a1 = fa * p_theta
    a2 = integrator * a1
    a3 = fr * p_rate

    # The target enters only through P and I (D acts on the measurement)
    r1 = p_theta
    r2 = integrator * p_theta

    kp_grid = np.logspace(-1, 2.7, 60)
    kd_grid = np.logspace(-2.5, 1.7, 60)[:, None]

    candidates = []

    # Integral corner ki/kp. A pendulum rig fights the setpoint with its own
    # stiffness, so it needs a strong integral (high corner) to track.
    for corner_hz in (0.05, 0.1, 0.2, 0.4, 0.8, 1.5):

        for kp in kp_grid:

            ki = kp * 2 * math.pi * corner_hz

            L = kp * a1 + ki * a2 + kd_grid * a3

            one_plus_L = 1.0 + L

            sensitivity = np.max(np.abs(1.0 / one_plus_L), axis=1)

            T = (kp * r1 + ki * r2) / one_plus_L

            mag_t = np.abs(T)

            peak_t = np.max(mag_t, axis=1)

            below = mag_t < 0.707

            has_bw = below.any(axis=1)

            bw = np.where(has_bw, f[np.argmax(below, axis=1)], 0.0)

            ok = (sensitivity <= MS_MAX) & (peak_t <= MT_MAX) & has_bw

            for idx in np.where(ok)[0]:

                # Screen on phase margin here so the slow eigenvalue checks
                # below mostly see candidates that will pass
                fc, pm, _ = margins_from_loop(L[idx], f)

                if fc is not None and pm is not None and pm >= PM_TARGET_DEG:
                    candidates.append((bw[idx], kp, ki, float(kd_grid[idx, 0])))

    candidates.sort(reverse=True)

    a1f, a2f, a3f = loop.loop_components(f_full)

    for bw, kp, ki, kd in candidates[:3000]:

        fc, pm, gm = margins_from_loop(kp * a1f + ki * a2f + kd * a3f, f_full)

        if fc and robust(loop, kp, ki, kd, fc):
            return {"kp": kp, "ki": ki, "kd": kd, "bw": bw, "fc": fc, "pm": pm, "gm": gm}

    return None


def lead_analysis(loop, f_eval):
    """
    For each frequency: controller phase needed for a 45 deg PM, and the most
    a filtered PD can give there (90 deg minus the D-path filter lag).
    """

    f_grid = np.logspace(-2, math.log10(200), 3000)

    z, p_theta, _ = loop.plant_response(f_grid)

    plant_phase = np.degrees(np.unwrap(np.angle(p_theta)))

    needed = -180.0 + PM_TARGET_DEG - np.interp(np.log(f_eval), np.log(f_grid), plant_phase)

    z_eval = np.exp(1j * 2 * np.pi * np.asarray(f_eval) * DT)

    _, fr = loop.filter_responses(z_eval)

    pd_max = 90.0 + np.angle(fr, deg=True)

    return needed, pd_max


def lag_budget(loop, fc_hz):

    k, c, b, tau, ta, _ = loop.p

    w = 2 * math.pi * fc_hz

    z = np.exp(1j * w * DT)

    angle_lag = -np.angle(freq_response_discrete(*loop.angle_filter, z), deg=True)

    rate_lag = 0.0

    for stage in loop.rate_chain:
        rate_lag -= np.angle(freq_response_discrete(*stage, z), deg=True)

    return {
        "delay": math.degrees(w * tau),
        "actuator": math.degrees(math.atan(w * ta)),
        "angle_filter": float(angle_lag),
        "rate_filters": float(rate_lag),
    }


# =====================================================================
# NONLINEAR CLOSED-LOOP SIMULATION (firmware replica, with saturation)
# =====================================================================

class Biquad:

    def __init__(self, b, a, prime=0.0):

        self.b, self.a = b, a
        self.x1 = self.x2 = self.y1 = self.y2 = prime

    def __call__(self, x):

        b, a = self.b, self.a

        y = b[0] * x + b[1] * self.x1 + b[2] * self.x2 - a[1] * self.y1 - a[2] * self.y2

        self.x2, self.x1 = self.x1, x
        self.y2, self.y1 = self.y1, y

        return y


def simulate_closed_loop(loop, kp, ki, kd, amp_limit, target, t_end=6.0, t_step=0.5):

    Ap, Bp, Cp = loop.plant_ss()

    n_delay = loop.delay_samples()

    buffer = [0.0] * (n_delay + 1)

    x = np.zeros(Ap.shape[0])

    angle_lpf = Biquad(*loop.angle_filter)
    rate_stages = [Biquad(*s) for s in loop.rate_chain]

    integral = 0.0

    n = int(t_end / DT)

    t = np.arange(n) * DT
    roll = np.zeros(n)
    amp = np.zeros(n)

    for i in range(n):

        theta = Cp[0] @ x
        theta_dot = Cp[1] @ x

        roll_f = angle_lpf(theta)

        rate_f = theta_dot

        for stage in rate_stages:
            rate_f = stage(rate_f)

        r = target if t[i] >= t_step else 0.0

        error = r - roll_f

        p_term = kp * error
        d_term = -kd * rate_f

        unsat = p_term + integral + d_term

        saturated = abs(unsat) >= amp_limit
        reduces = (unsat > 0) != (error > 0)

        if not saturated or reduces:
            integral = float(np.clip(integral + ki * error * DT, -1e9, 1e9))

        u = float(np.clip(p_term + integral + d_term, -amp_limit, amp_limit))

        buffer.append(u)
        u_delayed = buffer.pop(0)

        x = Ap @ x + Bp[:, 0] * u_delayed

        roll[i] = theta
        amp[i] = u

        if abs(theta) > 1e3:
            roll[i:] = np.nan
            break

    return t, roll, amp


def step_metrics(t, roll, target, t_step=0.5):

    if np.any(~np.isfinite(roll)):
        return {"stable": False}

    after = t >= t_step

    y = roll[after]
    tt = t[after] - t_step

    final = float(np.mean(y[-int(0.5 / DT):]))

    overshoot = 100.0 * (np.max(y * np.sign(target)) - abs(target)) / abs(target) if target else 0.0

    band = 0.05 * abs(target)
    outside = np.where(np.abs(y - target) > band)[0]

    settle = float(tt[outside[-1]]) if len(outside) else 0.0

    late = y[-int(1.0 / DT):]
    still_oscillating = (np.max(late) - np.min(late)) > 0.1 * abs(target)

    return {
        "stable": not still_oscillating,
        "reached": abs(final - target) <= band,
        "final": final,
        "overshoot": max(0.0, float(overshoot)),
        "settle": settle,
    }


# =====================================================================
# REPORT
# =====================================================================

def analyze(path, target, amp_limit_arg, show_plot):

    meta, raw = load_step_file(path)

    d = resample(raw)

    sign = meta.get("sign", 1.0) or 1.0
    anglpf = meta.get("anglpf", 10.0)
    ratelpf = meta.get("ratelpf", 20.0)

    rotor_hz = float(np.mean(np.abs(d["rpm"]))) / 60.0

    base = meta.get("base", 600.0)
    max_thr = meta.get("maxthr", DEFAULT_MAX_THROTTLE)
    amax = amp_limit_arg if amp_limit_arg else meta.get("amax", 300.0)

    amp_limit = max(1.0, min(amax, base - 48.0, max_thr - base))

    print()
    print("=" * 66)
    print(f"STEP RESPONSE ANALYSIS  -  {path}")
    print("=" * 66)
    print(f"Step amp {meta.get('amp', float('nan')):.0f}   base {base:.0f}   "
          f"phase0 {meta.get('phase0', float('nan')):.1f} deg   rotor {rotor_hz * 60:.0f} RPM")
    print(f"Filters: dlpf {meta.get('dlpf', 3):.0f}   acclpf {meta.get('acclpf', 0):.0f} Hz   "
          f"anglpf {anglpf:.0f} Hz   ratelpf {ratelpf:.0f} Hz")

    print("\nFitting model ...")

    fit = fit_model(d)

    k, c, b, tau, ta, theta_eq = fit["p"]

    print("\n--- IDENTIFIED MODEL (amp -> roll) ---")

    if k > 0:
        fn = math.sqrt(k) / (2 * math.pi)
        zeta = c / (2 * math.sqrt(k))
        print(f"Rig behaves like a pendulum: natural freq {fn:.2f} Hz, damping ratio {zeta:.3f}")
        print(f"Static gain: {b / k:.4f} deg per amp unit "
              f"(amp {fit['step_amp']:.0f} -> {fit['step_amp'] * b / k:.1f} deg)")
    else:
        print(f"Rig is UNSTABLE on its own: diverges with time constant {1 / math.sqrt(max(-k, 1e-9)):.2f} s")

    print(f"Moment gain b: {b:.4f} deg/s^2 per amp unit")
    print(f"Delay tau: {tau * 1000:.1f} ms     actuator lag ta: {ta * 1000:.1f} ms")
    print(f"Fit quality: R^2 = {fit['r2']:.3f}, RMS error {fit['rms']:.2f} deg")

    if fit["r2"] < 0.8:
        print("WARNING: poor fit - repeat the step (rig free, no contact, amp that keeps"
              " roll within about +/-15 deg) before trusting the numbers below.")

    # Loop with the sign actually set in the firmware (for the current gains)
    loop_current = Loop(fit["p"], sign, anglpf, ratelpf, rotor_hz)

    # Loop for the design, with the sign corrected if needed
    design_sign = -sign if b * sign < 0 else sign

    loop = Loop(fit["p"], design_sign, anglpf, ratelpf, rotor_hz)

    f = np.logspace(-2, math.log10(200), 2500)

    # ---- current gains ----
    kp0, ki0, kd0 = meta.get("kp", 0.0), meta.get("ki", 0.0), meta.get("kd", 0.0)

    print("\n--- YOUR CURRENT GAINS ---")
    print(f"kp {kp0:.3f}   ki {ki0:.3f}   kd {kd0:.3f}")

    has_current = bool(kp0 or kd0)

    if has_current:

        stable0 = loop_current.is_stable(kp0, ki0, kd0)
        fc0, pm0, gm0 = loop_current.margins(kp0, ki0, kd0, f)

        print(f"Closed loop: {'stable' if stable0 else 'UNSTABLE'}", end="")

        if fc0:
            print(f"   crossover {fc0:.2f} Hz   phase margin {pm0:.0f} deg", end="")
            if gm0 is not None:
                print(f"   gain margin {gm0:.1f} dB", end="")

        print()

    if design_sign != sign:
        print("\n*** Control sign looks WRONG for this phase0: positive controller output"
              " rolls the rig negative. Type 'flip' in the firmware. The suggestions"
              " below assume you did. ***")

    # ---- design ----
    print("\nSearching for the highest-bandwidth robust PID ...")

    best = design(loop, f)

    if best is None:
        print("No robust PID found. The delay/lag is too large for this plant -"
              " see the lag budget below.")
        fc_ref = 0.5
    else:
        fc_ref = best["fc"]

        print("\n--- SUGGESTED GAINS ---")
        print("(robust: peak sensitivity <= 2, stable at 0.5x..2x gain and with the")
        print(" extra delay a 45 deg phase margin allows)")
        print(f"kp {best['kp']:.3f}   ki {best['ki']:.3f}   kd {best['kd']:.3f}")
        print(f"Tracking bandwidth {best['bw']:.2f} Hz   crossover {best['fc']:.2f} Hz   "
              f"phase margin {best['pm']:.0f} deg", end="")
        if best["gm"] is not None:
            print(f"   gain margin {best['gm']:.1f} dB")
        else:
            print()

        print("\nFirmware commands:")
        print(f"  ctrl off\n  kp {best['kp']:.3f}\n  ki {best['ki']:.3f}\n  kd {best['kd']:.3f}\n  ctrl on")

    # ---- lag budget and lead verdict ----
    budget = lag_budget(loop, fc_ref)

    print(f"\n--- PHASE LAG AT {fc_ref:.2f} Hz (where the loop crosses over) ---")
    print(f"pure delay ({tau * 1000:.0f} ms):      {budget['delay']:6.1f} deg")
    print(f"actuator lag ({ta * 1000:.0f} ms):     {budget['actuator']:6.1f} deg")
    print(f"angle low-pass ({anglpf:.0f} Hz):     {budget['angle_filter']:6.1f} deg")
    print(f"rate notches + low-pass:     {budget['rate_filters']:6.1f} deg (D path)")

    f_eval = fc_ref * np.array([1.0, 1.5, 2.0, 3.0])
    needed, pd_max = lead_analysis(loop, f_eval)

    print("\n--- LEAD COMPENSATOR CHECK ---")
    print("To cross over at each frequency with a 45 deg phase margin, the controller")
    print("must supply 'needed'. A filtered PD can supply at most 'PD max'.")
    print("     freq    needed    PD max   ->")

    def classify(need, pd):

        if need <= pd - 15:
            return "PD + I is enough"

        if need <= pd + 50:
            extra = math.radians(min(need - pd + 15, 89))
            ratio = (1 + math.sin(extra)) / (1 - math.sin(extra))
            return f"extra lead stage needed (~{ratio:.0f}x more high-freq gain / vibration)"

        return "not practical - delay limited"

    for fe, need, pd in zip(f_eval, needed, pd_max):
        print(f"  {fe:6.2f} Hz  {need:7.1f}   {pd:7.1f}   ->  {classify(need, pd)}")

    print()

    if needed[1] <= pd_max[1] - 15:
        print("Verdict: NO higher-order lead needed - PD + I has phase to spare even at")
        print("1.5x the suggested crossover. Use the suggested gains.")
    elif needed[1] <= pd_max[1] + 50:
        print("Verdict: PD + I is right for the suggested bandwidth. Going 1.5x faster")
        print("would need an extra lead stage, which also amplifies rotor vibration.")
        print("Cutting the largest item in the lag budget is the cleaner way to get speed.")
    else:
        print("Verdict: the loop is DELAY-LIMITED. No lead compensator recovers phase")
        print("lost to pure delay - reduce the delay (rotor/blade response, filters).")

    # ---- time simulations ----
    k_eff = loop.p[0]
    b_eff = abs(loop.p[2])

    if k_eff > 0:

        reachable = amp_limit * b_eff / k_eff

        print(f"\nLargest steady roll this amp limit can hold: about {reachable:.1f} deg")

        if abs(target) > 0.7 * reachable:

            target = math.copysign(round(0.7 * reachable, 1), target)

            print(f"(simulating a {target:.1f} deg step instead, so the amp limit is not the only story)")

    print(f"\n--- SIMULATED STEP TO {target:.1f} deg (amp limit {amp_limit:.0f}) ---")

    sims = []

    if best is not None:

        t_s, roll_s, amp_s = simulate_closed_loop(loop, best["kp"], best["ki"], best["kd"],
                                                  amp_limit, target)

        sims.append(("suggested", t_s, roll_s, amp_s))

        print_metrics("Suggested gains", step_metrics(t_s, roll_s, target))

    if has_current:

        t_c, roll_c, amp_c = simulate_closed_loop(loop_current, kp0, ki0, kd0, amp_limit, target)

        sims.append(("current", t_c, roll_c, amp_c))

        print_metrics("Current gains", step_metrics(t_c, roll_c, target))

    make_plots(path, d, fit, loop, f, best, (kp0, ki0, kd0), sims, target, show_plot)


def print_metrics(name, m):

    if not m.get("stable", False):
        print(f"{name}: does NOT settle (oscillates or diverges)")
        return

    if not m["reached"]:
        print(f"{name}: steady but ends at {m['final']:.1f} deg - does not reach the target"
              f" within the simulated time (too little integral or amp limit)")
        return

    print(f"{name}: settles to {m['final']:.1f} deg, overshoot {m['overshoot']:.0f}%, "
          f"within 5% after {m['settle']:.2f} s")


def make_plots(path, d, fit, loop, f, best, current, sims, target, show):

    import matplotlib

    if not show:
        matplotlib.use("Agg")

    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(4, 1, figsize=(10, 13))

    # 1. Fit
    ax = axes[0]
    ax.plot(d["t"], d["roll"], label="measured roll", lw=1)
    ax.plot(d["t"], fit["theta_model"], label="model", lw=1.5)
    ax.set_ylabel("roll [deg]")
    ax.set_title(f"Step fit  (R^2 = {fit['r2']:.3f})")
    ax2 = ax.twinx()
    ax2.plot(d["t"], d["amp"], color="gray", ls="--", lw=1, label="amp")
    ax2.set_ylabel("amp")
    ax.legend(loc="upper left")
    ax.grid(alpha=0.3)

    # 2-3. Bode of the loop
    a1, a2, a3 = loop.loop_components(f)

    for label, gains in (("suggested", best), ("current", current)):

        if label == "suggested":
            if gains is None:
                continue
            kp, ki, kd = gains["kp"], gains["ki"], gains["kd"]
        else:
            kp, ki, kd = gains
            if not (kp or kd):
                continue

        L = kp * a1 + ki * a2 + kd * a3

        axes[1].semilogx(f, 20 * np.log10(np.abs(L)), label=label)
        axes[2].semilogx(f, np.unwrap(np.angle(L)) * 180 / np.pi, label=label)

    axes[1].axhline(0, color="k", lw=0.8)
    axes[1].set_ylabel("|L| [dB]")
    axes[1].set_title("Open-loop gain L = C * P  (crossover where it crosses 0 dB)")
    axes[1].set_xlim(0.05, 20)
    axes[1].set_ylim(-40, 40)
    axes[1].legend()
    axes[1].grid(alpha=0.3, which="both")

    axes[2].axhline(-180, color="k", lw=0.8)
    axes[2].set_ylabel("phase L [deg]")
    axes[2].set_xlabel("frequency [Hz]")
    axes[2].set_xlim(0.05, 20)
    axes[2].set_ylim(-400, 90)
    axes[2].grid(alpha=0.3, which="both")

    # 4. Closed-loop sims
    ax = axes[3]

    for label, t, roll, amp in sims:
        ax.plot(t, roll, label=f"{label} roll")

    ax.axhline(target, color="k", ls=":", lw=1, label="target")
    ax.set_ylabel("roll [deg]")
    ax.set_xlabel("time [s]")
    ax.set_title("Simulated closed-loop step (firmware replica, with amp limit)")
    ax.legend()
    ax.grid(alpha=0.3)

    fig.tight_layout()

    out = path.rsplit(".", 1)[0] + "_analysis.png"
    fig.savefig(out, dpi=120)

    print(f"\nPlots saved to {out}")

    if show:
        plt.show()


# =====================================================================
# CAPTURE
# =====================================================================

def capture(args):

    try:
        import serial
    except ImportError:
        sys.exit("Capture needs pyserial:  pip install pyserial")

    ser = serial.Serial(args.port, 115200, timeout=0.05)

    def send(cmd):
        ser.write((cmd + "\n").encode())
        print(f">> {cmd}")

    def read_for(seconds, until=None):

        lines = []
        end = time.time() + seconds

        while time.time() < end:

            raw = ser.readline()

            if not raw:
                continue

            line = raw.decode(errors="replace").strip()

            if not line:
                continue

            lines.append(line)

            # Echo firmware messages, but not the thousands of data rows
            if not line[:1].isdigit():
                print(line)

            refusals = ("***", "ABORTED", "refusing", "Start the motor first",
                        "Rotor not up to speed", "Step amp must", "Need pre")

            if any(r in line for r in refusals):
                raise RuntimeError(line)

            if until and line.startswith(until):
                break

        return lines

    collected = []

    try:
        time.sleep(0.2)
        ser.reset_input_buffer()

        send("ctrl off")

        if args.phase0 is not None:
            send(f"phase0 {args.phase0}")

        send(f"throttle {args.base}")

        print(f"Waiting {args.settle:.0f} s for the rotor to settle ...")

        read_for(args.settle)

        send(f"step {args.amp} {args.hold} {args.pre} {args.post}")

        total = args.pre + args.hold + args.post + 30.0

        print("Recording ...")

        collected = read_for(total, until="STEP_END")

        if not any(l.startswith("STEP_END") for l in collected):
            raise RuntimeError("timed out waiting for STEP_END")

    except KeyboardInterrupt:
        print("\nInterrupted")
        collected = []

    except RuntimeError as e:
        print(f"\nCapture failed: {e}")
        collected = []

    finally:
        if not args.keep_running:
            send("stop")
        ser.close()

    if not collected:
        sys.exit(1)

    begin = [i for i, l in enumerate(collected) if l.startswith("STEP_BEGIN")]

    if not begin:
        sys.exit("No STEP_BEGIN in the received data")

    block = collected[begin[-1]:]

    name = args.out or datetime.datetime.now().strftime("step_%Y%m%d_%H%M%S.csv")

    with open(name, "w", encoding="utf-8") as f:

        for line in block:

            if line.startswith("STEP_BEGIN"):
                f.write("# " + line + "\n")
            elif line.startswith("STEP_END"):
                continue
            else:
                f.write(line + "\n")

    print(f"Saved {name}")

    analyze(name, args.target, args.amax, not args.no_plot)


# =====================================================================
# MAIN
# =====================================================================

def main():

    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)

    sub = parser.add_subparsers(dest="mode", required=True)

    cap = sub.add_parser("capture", help="run a step on the Teensy and analyze it")
    cap.add_argument("--port", required=True, help="e.g. COM5")
    cap.add_argument("--base", type=float, required=True, help="base throttle")
    cap.add_argument("--amp", type=float, required=True, help="step amplitude (DShot units)")
    cap.add_argument("--phase0", type=float, help="phase0 in deg (else keep the firmware value)")
    cap.add_argument("--hold", type=float, default=3.0)
    cap.add_argument("--pre", type=float, default=1.0)
    cap.add_argument("--post", type=float, default=3.0)
    cap.add_argument("--settle", type=float, default=5.0, help="seconds to wait after spin-up")
    cap.add_argument("--keep-running", action="store_true", help="do not send 'stop' at the end")
    cap.add_argument("--out", help="output CSV name")
    cap.add_argument("--target", type=float, default=10.0, help="target for the simulated step")
    cap.add_argument("--amax", type=float, help="amp limit for the simulation")
    cap.add_argument("--no-plot", action="store_true")

    ana = sub.add_parser("analyze", help="analyze a saved step file")
    ana.add_argument("file")
    ana.add_argument("--target", type=float, default=10.0, help="target for the simulated step")
    ana.add_argument("--amax", type=float, help="amp limit for the simulation")
    ana.add_argument("--no-plot", action="store_true")

    args = parser.parse_args()

    if args.mode == "capture":
        capture(args)
    else:
        analyze(args.file, args.target, args.amax, not args.no_plot)


if __name__ == "__main__":
    main()
