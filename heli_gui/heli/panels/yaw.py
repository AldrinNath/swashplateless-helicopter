"""Yaw: tail rotor rate + heading loops - setup, gains, step tests with metrics, live plots."""

import math
import time
import tkinter as tk
from tkinter import messagebox, ttk

from ..widgets import LivePlot, Readouts
from .base import Panel
from .motors import MotorChannel

GAINS = [
    ("yawKp", "Rate P", "tail DShot per deg/s"),
    ("yawKi", "Rate I", "per deg (removes steady drift)"),
    ("yawKd", "Rate D", "per deg/s^2 (damping)"),
    ("hdgKp", "Heading P", "deg/s per deg of error"),
    ("tailRatio", "FF ratio (mode 0)", "tail DShot per main DShot"),
    ("yawFFk", "FF per rpm (mode 1)", "tail DShot per main rpm"),
    ("yawFF0", "FF offset (mode 1)", "tail DShot"),
    ("yawFFacc", "Spin-up FF A (mode 1)", "rpm*s, 0 = off (Yaw model tab)"),
    ("yawSchedRpm", "Gain sched. RPM", "gains tuned at; 0 = off"),
    ("yawMaxOut", "Output limit", "DShot"),
    ("yawIntMax", "Integral limit", "DShot"),
    ("yawLpfHz", "Rate filter", "Hz"),
    ("yawRateMax", "Max rate", "deg/s"),
]

MODES = [(0, "Open loop (tail slider / feed-forward)"), (1, "Rate loop"), (2, "Heading hold (rate + heading)")]

GUIDE = (
    "Tuning order (helicopter on a yaw bearing, roll/pitch locked):\n"
    "1. Open loop: main at hover-ish speed, raise the tail slider - if the nose turns LEFT, tailDir = +1.\n"
    "2. Feed-forward: find the tail value where yaw stops; tailRatio = tail / main. Apply.\n"
    "3. Rate loop, Ki = Kd = 0: raise Kp until rate steps oscillate, then halve it.\n"
    "4. Add Ki until the rate holds without drift (2..5x Kp is typical).\n"
    "5. Small Kd only if the rate overshoots / rings.\n"
    "6. Heading hold: raise Heading P until a 30 deg step overshoots ~5-10%."
)


def step_metrics(t, y, t0, start, target):
    """Rise (10-90 %), overshoot (%), 5 % settling time and final error of one step."""
    idx = [i for i, ti in enumerate(t) if ti >= t0]
    if len(idx) < 10:
        return None
    ts = [t[i] - t0 for i in idx]
    ys = [y[i] for i in idx]
    span = target - start
    if abs(span) < 1e-6:
        return None
    frac = [(v - start) / span for v in ys]
    t10 = next((ts[i] for i, f in enumerate(frac) if f >= 0.1), None)
    t90 = next((ts[i] for i, f in enumerate(frac) if f >= 0.9), None)
    overshoot = max(0.0, (max(frac) - 1.0) * 100.0)
    settle = None
    for i in range(len(frac)):
        if all(abs(f - 1.0) <= 0.05 for f in frac[i:]):
            settle = ts[i]
            break
    tail = ys[-max(1, len(ys) // 5):]
    final_err = target - sum(tail) / len(tail)
    rise = (t90 - t10) if (t10 is not None and t90 is not None) else None
    return rise, overshoot, settle, final_err


class YawPanel(Panel):
    title = "Yaw"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        self.params = {}
        self.step = None            # (kind, t0, start, target)

        left = ttk.Frame(self)
        left.pack(side="left", fill="y")

        # ---- setup
        setup = ttk.LabelFrame(left, text="Setup", padding=6)
        setup.pack(fill="x")
        self.mode_var = tk.IntVar(value=0)
        for value, text in MODES:
            ttk.Radiobutton(setup, text=text, value=value, variable=self.mode_var,
                            command=lambda: self.send(f"set yawMode {self.mode_var.get()}")).pack(anchor="w")
        self.sw_var = tk.BooleanVar()
        ttk.Checkbutton(setup, text="RC mode switch (CH6) selects the mode", variable=self.sw_var,
                        command=lambda: self.send(f"set yawModeSw {1 if self.sw_var.get() else 0}")).pack(anchor="w")
        row = ttk.Frame(setup)
        row.pack(anchor="w", pady=(4, 0))
        ttk.Label(row, text="tailDir").pack(side="left")
        self.dir_var = tk.IntVar(value=1)
        ttk.Radiobutton(row, text="+1 (more tail -> nose LEFT)", value=1, variable=self.dir_var,
                        command=lambda: self.send("set tailDir 1")).pack(side="left")
        ttk.Radiobutton(row, text="-1", value=-1, variable=self.dir_var,
                        command=lambda: self.send("set tailDir -1")).pack(side="left")

        # ---- main rotor + arm
        arm = ttk.LabelFrame(left, text="Bench run", padding=6)
        arm.pack(fill="x", pady=(6, 0))
        bar = ttk.Frame(arm)
        bar.pack(fill="x")
        ttk.Button(bar, text="ARM (bench)", command=self.arm).pack(side="left")
        ttk.Button(bar, text="DISARM", command=lambda: self.send("disarm")).pack(side="left", padx=4)
        ttk.Button(bar, text="Zero heading", command=lambda: self.send("yawzero")).pack(side="left")
        self.main = MotorChannel(arm, self, "main", "Main motor", 1000)
        self.main.pack(fill="x", pady=(4, 0))
        self.tail = MotorChannel(arm, self, "tail", "Tail (open loop only)", 500)
        self.tail.pack(fill="x", pady=(4, 0))

        # ---- gains
        gains = ttk.LabelFrame(left, text="Gains (Apply = live, Save = keep)", padding=6)
        gains.pack(fill="x", pady=(6, 0))
        self.gain_vars = {}
        for r, (name, label, unit) in enumerate(GAINS):
            ttk.Label(gains, text=label).grid(row=r, column=0, sticky="w")
            var = tk.StringVar(value="")
            e = ttk.Entry(gains, textvariable=var, width=8)
            e.grid(row=r, column=1, padx=4, pady=1)
            e.bind("<Return>", lambda ev: self.apply())
            ttk.Label(gains, text=unit, font=("Segoe UI", 8), foreground="#4b5563").grid(row=r, column=2, sticky="w")
            self.gain_vars[name] = var
        gb = ttk.Frame(gains)
        gb.grid(row=len(GAINS), column=0, columnspan=3, sticky="w", pady=(4, 0))
        ttk.Button(gb, text="Apply", command=self.apply).pack(side="left")
        ttk.Button(gb, text="Save", command=lambda: (self.apply(), self.send("save"))).pack(side="left", padx=4)
        ttk.Button(gb, text="FF from now", command=self.ff_from_now).pack(side="left")

        ffb = ttk.LabelFrame(left, text="Feed-forward from rotor RPM (recommended)", padding=6)
        ffb.pack(fill="x", pady=(6, 0))
        self.ffmode_var = tk.BooleanVar()
        ttk.Checkbutton(ffb, text="Use tail = k * main RPM + offset (yawFFMode 1)", variable=self.ffmode_var,
                        command=lambda: self.send(f"set yawFFMode {1 if self.ffmode_var.get() else 0}")).pack(anchor="w")
        fr = ttk.Frame(ffb)
        fr.pack(anchor="w", pady=(2, 0))
        ttk.Button(fr, text="Add point (heading steady)", command=self.add_ff_rpm_point).pack(side="left")
        ttk.Button(fr, text="Fit line", command=self.fit_ff_rpm).pack(side="left", padx=4)
        ttk.Button(fr, text="Clear", command=lambda: (self.ff_rpm_points.clear(), self.ff_rpm_label.configure(text=""))).pack(side="left")
        self.ff_rpm_label = ttk.Label(ffb, text="", font=("Consolas", 8), justify="left", wraplength=300)
        self.ff_rpm_label.pack(anchor="w")
        self.ff_rpm_points = []

        mid = ttk.Frame(self)
        mid.pack(side="left", fill="y", padx=8)

        # ---- steps
        steps = ttk.LabelFrame(mid, text="Step tests", padding=6)
        steps.pack(fill="x")
        ttk.Label(steps, text="Heading step (deg, relative)").pack(anchor="w")
        hb = ttk.Frame(steps)
        hb.pack(anchor="w")
        for d in (-90, -30, -10, 10, 30, 90):
            ttk.Button(hb, text=f"{d:+d}", width=4, command=lambda d=d: self.heading_step(d)).pack(side="left", padx=1)
        ttk.Button(steps, text="Hold current heading", command=self.hold_here).pack(anchor="w", pady=2)
        ttk.Label(steps, text="Rate setpoint (deg/s, rate mode)").pack(anchor="w", pady=(6, 0))
        rb = ttk.Frame(steps)
        rb.pack(anchor="w")
        for d in (-90, -30, 0, 30, 90):
            ttk.Button(rb, text=f"{d:+d}" if d else "0", width=4, command=lambda d=d: self.rate_step(d)).pack(side="left", padx=1)
        self.metrics = ttk.Label(steps, text="", font=("Consolas", 9), justify="left")
        self.metrics.pack(anchor="w", pady=(6, 0))

        self.values = Readouts(mid, [
            ("yaw", "Heading", "{:+.1f} deg"), ("ysp", "Heading sp", "{:+.1f} deg"),
            ("rf", "Yaw rate", "{:+.1f} deg/s"), ("rsp", "Rate sp", "{:+.1f} deg/s"),
            ("tailc", "Tail cmd", "{:.0f}"), ("yff", "  feed-fwd", "{:.0f}"),
            ("yp", "  P", "{:+.1f}"), ("yi", "  I", "{:+.1f}"), ("yd", "  D", "{:+.1f}"),
            ("mainc", "Main cmd", "{:.0f}"), ("rpm", "Main RPM", "{:.0f}"),
        ], columns=1)
        self.values.pack(fill="x", pady=(8, 0))
        self.loop_label = ttk.Label(mid, text="", font=("Segoe UI", 10, "bold"))
        self.loop_label.pack(anchor="w", pady=(4, 0))
        ttk.Label(mid, text=GUIDE, wraplength=300, justify="left", font=("Segoe UI", 8)).pack(anchor="w", pady=(8, 0))

        self.plot = LivePlot(self, self.tel, [
            ("Heading (deg)", [("yaw", "heading"), ("ysp", "setpoint")]),
            ("Yaw rate (deg/s)", [("rf", "rate"), ("rsp", "setpoint")]),
            ("Tail (DShot)", [("tailc", "tail cmd"), ("yff", "feed-fwd"), ("yp", "P"), ("yi", "I"), ("yd", "D")]),
        ], window_s=10, height=5)
        self.plot.pack(side="left", fill="both", expand=True)

    # ---------- actions
    def arm(self):
        if messagebox.askokcancel("Arm", "Helicopter on the yaw stand, everyone clear of both rotors.\n"
                                         "Esc / STOP stops everything. Arm now?"):
            self.send("arm")

    def apply(self):
        for name, var in self.gain_vars.items():
            text = var.get().strip()
            if not text:
                continue
            try:
                value = float(text)
            except ValueError:
                self.app.log(f"{name}: not a number", "err")
                return
            if name not in self.params or abs(value - self.params[name]) > 1e-9:
                self.send(f"set {name} {value:g}")

    def ff_from_now(self):
        # 1 s averages; the governor's mean command when it runs (mainc jumps with the cyclic)
        def mean_last(name, n=50):
            _, ys = self.tel.series(name)
            ys = ys[-n:]
            return sum(ys) / len(ys) if ys else 0.0
        main = mean_last("govo") if mean_last("govo") > 0 else mean_last("mainc")
        tail = mean_last("tailc")
        if main <= 0 or tail <= 0:
            self.app.log("Run main and tail in open loop until yaw stops, then press this", "err")
            return
        self.gain_vars["tailRatio"].set(f"{tail / main:.3f}")
        self.apply()

    def _mean_last(self, name, n=50):
        _, ys = self.tel.series(name)
        ys = ys[-n:]
        return sum(ys) / len(ys) if ys else 0.0

    def add_ff_rpm_point(self):
        # steady heading hold: the tail command is exactly what cancels the torque at this RPM
        rpm = self._mean_last("rpm_abs")
        tail = self._mean_last("tailc")
        rate = abs(self._mean_last("rf"))
        if not self.tel.get("yact") or rpm < 500 or tail <= 0:
            self.ff_rpm_label.configure(text="run the main rotor with the yaw loop active (rate or heading hold)")
            return
        if rate > 3:
            self.ff_rpm_label.configure(text=f"not steady (yaw rate {rate:.1f} deg/s) - wait and retry")
            return
        self.ff_rpm_points.append((rpm, tail))
        self.ff_rpm_label.configure(text="points: " + ", ".join(f"{r:.0f} rpm -> {t:.0f}" for r, t in self.ff_rpm_points))

    def fit_ff_rpm(self):
        pts = self.ff_rpm_points
        if len(pts) < 2 or max(r for r, _ in pts) - min(r for r, _ in pts) < 400:
            self.ff_rpm_label.configure(text="need 2+ points at least 400 rpm apart (e.g. 2000 and 3000)")
            return
        mx = sum(r for r, _ in pts) / len(pts)
        my = sum(t for _, t in pts) / len(pts)
        k = sum((r - mx) * (t - my) for r, t in pts) / sum((r - mx) ** 2 for r, _ in pts)
        off = my - k * mx
        self.gain_vars["yawFFk"].set(f"{k:.4f}")
        self.gain_vars["yawFF0"].set(f"{off:.0f}")
        self.ff_rpm_label.configure(text=f"tail = {k:.4f} * rpm {off:+.0f}   (at 3000 rpm: {k * 3000 + off:.0f})\n"
                                         "Apply, tick 'Use tail = k * main RPM', Save")

    def heading_step(self, delta):
        start = self.tel.get("ysp", self.tel.get("yaw", 0))
        target = ((start + delta + 180) % 360) - 180
        self.send(f"yawsp {target:.1f}")
        self.step = ("yaw", time.monotonic(), self.tel.get("yaw", 0), self.tel.get("yaw", 0) + delta,
                     self.tel.get("ms", 0) / 1000.0)
        self.metrics.configure(text="measuring...")

    def hold_here(self):
        self.send(f"yawsp {self.tel.get('yaw', 0):.1f}")

    def rate_step(self, rate):
        start = self.tel.get("rsp", 0)
        self.send(f"yawrate {rate}")
        if rate != start:
            self.step = ("rf", time.monotonic(), self.tel.get("rf", 0), float(rate), self.tel.get("ms", 0) / 1000.0)
            self.metrics.configure(text="measuring...")

    # ---------- firmware lines
    def on_line(self, kind, fields, raw):
        if kind != "P" or len(fields) < 2:
            return
        try:
            value = float(fields[1])
        except ValueError:
            return
        name = fields[0]
        self.params[name] = value
        if name in self.gain_vars:
            self.gain_vars[name].set(f"{value:g}")
        elif name == "yawMode":
            self.mode_var.set(int(value))
        elif name == "yawFFMode":
            self.ffmode_var.set(value > 0.5)
        elif name == "yawModeSw":
            self.sw_var.set(value > 0.5)
        elif name == "tailDir":
            self.dir_var.set(1 if value >= 0 else -1)
        elif name == "mainMax":
            self.main.set_limit(value)
        elif name == "tailMax":
            self.tail.set_limit(value)

    def _finish_step(self):
        kind, started, start, target, t0 = self.step
        if time.monotonic() - started < 3.0:
            return
        self.step = None
        t, y = self.tel.series(kind)
        if kind == "yaw":
            # unwrap so a step across +-180 still measures correctly
            un = []
            for v in y:
                if un:
                    v = un[-1] + ((v - un[-1] + 180) % 360) - 180
                un.append(v)
            y = un
        m = step_metrics(t, y, t0, start, target)
        if not m:
            self.metrics.configure(text="step too small / no data")
            return
        rise, over, settle, err = m
        unit = "deg" if kind == "yaw" else "deg/s"
        fmt = lambda v, f: f.format(v) if v is not None and not (isinstance(v, float) and math.isnan(v)) else "-"
        self.metrics.configure(text=(
            f"{'Heading' if kind == 'yaw' else 'Rate'} step {start:+.0f} -> {target:+.0f} {unit}\n"
            f"rise 10-90%  {fmt(rise, '{:.2f} s')}\n"
            f"overshoot    {over:.0f} %\n"
            f"settle (5%)  {fmt(settle, '{:.2f} s')}\n"
            f"final error  {err:+.1f} {unit}"))

    def refresh(self):
        row = self.tel.latest
        if not row:
            return
        self.values.update_from(row)
        mode = int(row.get("ymode", 0))
        if row.get("yact"):
            self.loop_label.configure(text=f"LOOP ACTIVE - {MODES[mode][1]}", foreground="#15803d")
        else:
            self.loop_label.configure(text="loop idle (open loop or main stopped)", foreground="#6b7280")
        if self.step:
            self._finish_step()
        self.plot.update_plot()
