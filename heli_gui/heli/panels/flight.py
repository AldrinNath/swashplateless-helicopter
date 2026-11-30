"""Flight: pre-flight checklist, RPM governor bench test + feed-forward fit, live RC -> setpoint -> response."""

import tkinter as tk
from tkinter import messagebox, ttk

from ..widgets import BAD, GOOD, OFF, WARN, LivePlot, Readouts, ScrollColumn
from .base import Panel

GOV_GAINS = [("govFF", "Feed-forward", "DShot per rpm"), ("govFF0", "FF offset", "DShot"),
             ("govKp", "P", "DShot per rpm"), ("govKi", "I", "DShot per rpm*s"),
             ("govIntMax", "I limit", "DShot"), ("govRamp", "Spool ramp", "rpm/s"),
             ("rpmMaxStick", "RPM at full stick", "rpm"), ("govMinRpm", "RPM at 5 % stick", "rpm"),
             ("fsLandS", "RC-lost spool-down", "s (0 = cut)"),
             ("thrCurve", "Throttle curve", "1 = through hover"), ("rpmHover", "Hover RPM", "rpm"),
             ("thrHoverPct", "Hover stick", "%"), ("thrFlat", "Flatten at hover", "0..0.9")]


def stick_to_rpm(thr, p):
    """Same as stickToRpm() in the firmware; thr 0..1, p = parameter values."""
    if thr < 0.05:
        return 0.0
    s = min(1.0, max(0.0, (thr - 0.05) / 0.95))
    lo, hi = p.get("govMinRpm", 800), p.get("rpmMaxStick", 3500)
    hov, h = p.get("rpmHover", 3080), (p.get("thrHoverPct", 50) - 5) / 95
    if p.get("thrCurve", 0) < 0.5 or not (lo < hov < hi):
        return lo + s * (hi - lo)
    u = (s - h) / h if s < h else (s - h) / (1 - h)
    k = p.get("thrFlat", 0.5)
    v = (1 - k) * u + k * u ** 3
    return hov + v * ((hov - lo) if v < 0 else (hi - hov))

HELP = (
    "Transmitter: arm switch (CH5) OFF -> throttle down -> arm switch ON.\n"
    "Throttle: below 5 % = rotor off, 5..100 % = govMinRpm..rpmMaxStick through the hover point\n"
    "(thrCurve 1: flattened around hover by thrFlat for fine height control; smooth spool-up).\n"
    "Right stick: roll / pitch ANGLE up to +-cycMaxAngle. Left stick sideways: yaw.\n"
    "Arm switch OFF = motors off at once. RC lost while flying = level + spool down."
)


class FlightPanel(Panel):
    title = "Flight"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        self.params = {}
        self.ff_points = []
        self.version = ""

        scroller = ScrollColumn(self)
        scroller.pack(side="left", fill="y")
        left = scroller.inner

        chk = ttk.LabelFrame(left, text="Pre-flight checklist (live)", padding=6)
        chk.pack(fill="x")
        self.checks = {}
        items = [("fw", "Firmware v2.0 or newer"), ("gov", "Governor on (govOn = 1)"),
                 ("cyc", "Cyclic angle mode (cycMode = 3)"), ("yaw", "Yaw heading hold (yawMode = 2)"),
                 ("ang", "Max angle 15 deg (cycMaxAngle)"), ("rpm", "Full-stick RPM within blade rating"),
                 ("lim", "rpmLimit above full-stick RPM"), ("max", "mainMax covers full-stick RPM"),
                 ("min", "Cyclic on above 2000, off below 1500 rpm"), ("rc", "RC link OK"), ("sw", "Arm switch OFF"),
                 ("thr", "Throttle stick low"), ("imu", "IMU running, accel OK")]
        for r, (key, text) in enumerate(items):
            c = tk.Canvas(chk, width=14, height=14, highlightthickness=0)
            dot = c.create_oval(2, 2, 12, 12, fill=OFF, outline="")
            c.grid(row=r, column=0, pady=1)
            label = ttk.Label(chk, text=text)
            label.grid(row=r, column=1, sticky="w")
            self.checks[key] = (c, dot, label, text)
        ttk.Button(chk, text="Fix settings (set + save)", command=self.fix_settings).grid(
            row=len(items), column=0, columnspan=2, sticky="w", pady=(4, 0))

        gov = ttk.LabelFrame(left, text="Governor bench test (GUI-armed)", padding=6)
        gov.pack(fill="x", pady=(6, 0))
        bar = ttk.Frame(gov)
        bar.grid(row=0, column=0, columnspan=4, sticky="w")
        ttk.Button(bar, text="ARM (bench)", command=self.arm).pack(side="left")
        ttk.Button(bar, text="DISARM", command=lambda: self.send("disarm")).pack(side="left", padx=4)
        rb = ttk.Frame(gov)
        rb.grid(row=1, column=0, columnspan=4, sticky="w", pady=(4, 0))
        for rpm in (1500, 2000, 2500, 3000, 3500):
            ttk.Button(rb, text=str(rpm), width=5, command=lambda r=rpm: self.send(f"mt rpm {r}")).pack(side="left", padx=1)
        ttk.Button(rb, text="Off", width=4, command=lambda: self.send("mt rpm 0")).pack(side="left", padx=1)
        fb = ttk.Frame(gov)
        fb.grid(row=2, column=0, columnspan=4, sticky="w", pady=(4, 0))
        ttk.Button(fb, text="Add FF point", command=self.add_ff_point).pack(side="left")
        ttk.Button(fb, text="Fit FF", command=self.fit_ff).pack(side="left", padx=4)
        ttk.Button(fb, text="Clear", command=self.clear_ff).pack(side="left")
        self.ff_label = ttk.Label(gov, text="", font=("Consolas", 8), justify="left")
        self.ff_label.grid(row=3, column=0, columnspan=4, sticky="w")

        gains = ttk.LabelFrame(left, text="Governor / RC settings", padding=6)
        gains.pack(fill="x", pady=(6, 0))
        self.vars = {}
        for r, (name, label, unit) in enumerate(GOV_GAINS):
            ttk.Label(gains, text=label).grid(row=r, column=0, sticky="w")
            var = tk.StringVar()
            ttk.Entry(gains, textvariable=var, width=8).grid(row=r, column=1, padx=4, pady=1)
            ttk.Label(gains, text=unit, font=("Segoe UI", 8), foreground="#4b5563").grid(row=r, column=2, sticky="w")
            self.vars[name] = var
        gb = ttk.Frame(gains)
        gb.grid(row=len(GOV_GAINS), column=0, columnspan=3, sticky="w", pady=(4, 0))
        ttk.Button(gb, text="Apply", command=self.apply).pack(side="left")
        ttk.Button(gb, text="Save", command=lambda: (self.apply(), self.send("save"))).pack(side="left", padx=4)
        self.curve = tk.Canvas(gains, width=280, height=170, bg="white", highlightthickness=1,
                               highlightbackground="#d1d5db")
        self.curve.grid(row=len(GOV_GAINS) + 1, column=0, columnspan=3, sticky="w", pady=(6, 0))
        self.curve_text = ttk.Label(gains, text="", font=("Consolas", 8), justify="left")
        self.curve_text.grid(row=len(GOV_GAINS) + 2, column=0, columnspan=3, sticky="w")
        self._curve_key = None

        mid = ttk.Frame(self)
        mid.pack(side="left", fill="y", padx=8)
        self.state_label = ttk.Label(mid, text="-", font=("Segoe UI", 13, "bold"))
        self.state_label.pack(anchor="w")
        self.values = Readouts(mid, [
            ("thr", "Throttle stick", "{:.0%}"), ("rpmtg", "RPM target", "{:.0f}"), ("rpmsp", "RPM setpoint", "{:.0f}"),
            ("rpm_abs", "RPM actual", "{:.0f}"), ("govo", "Main DShot", "{:.0f}"), ("govi", "Gov integral", "{:+.0f}"),
            ("rollsp", "Roll sp", "{:+.1f}"), ("roll", "Roll", "{:+.1f}"), ("pitchsp", "Pitch sp", "{:+.1f}"),
            ("pitch", "Pitch", "{:+.1f}"), ("rsp", "Yaw rate sp", "{:+.0f}"), ("rf", "Yaw rate", "{:+.0f}"),
            ("tailc", "Tail DShot", "{:.0f}"), ("cycr", "Roll amp", "{:+.0f}"), ("cycp", "Pitch amp", "{:+.0f}"),
        ], columns=1)
        self.values.pack(fill="x", pady=(4, 0))
        ttk.Label(mid, text=HELP, wraplength=300, justify="left", font=("Segoe UI", 8)).pack(anchor="w", pady=(8, 0))

        self.plot = LivePlot(self, self.tel, [
            ("Rotor RPM", [("rpm_abs", "actual"), ("rpmsp", "setpoint")]),
            ("Main DShot", [("govo", "governor"), ("mainc", "sent")]),
            ("Roll / pitch (deg)", [("roll", "roll"), ("rollsp", "roll sp"), ("pitch", "pitch"), ("pitchsp", "pitch sp")]),
            ("Yaw rate (deg/s)", [("rf", "rate"), ("rsp", "setpoint")]),
        ], window_s=15, height=6)
        self.plot.pack(side="left", fill="both", expand=True)

    # ---------- actions
    def arm(self):
        if messagebox.askokcancel("Arm", "Helicopter tied down / on the stand, rotor and tail clear.\n"
                                         "The governor will spin the rotor to the RPM you click. Arm now?"):
            self.send("arm")

    def apply(self):
        for name, var in self.vars.items():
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

    def fix_settings(self):
        p = self.params
        full = p.get("rpmMaxStick", 3500)
        need_max = p.get("govFF", 0.55) * full + p.get("govFF0", -300) + 150
        # keeps your full-stick RPM (rpmMaxStick); only the limits follow it
        wanted = {"govOn": 1, "cycMode": 3, "yawMode": 2, "cycMaxAngle": 15, "cycOnRpm": 2000, "cycOffRpm": 1500}
        if p.get("rpmLimit", 0) < full + 300:
            wanted["rpmLimit"] = min(6000, full + 300)
        if p.get("mainMax", 0) < need_max:
            wanted["mainMax"] = min(2047, round(need_max + 100))
        changes = {k: v for k, v in wanted.items() if abs(p.get(k, -1e9) - v) > 1e-9}
        if not changes:
            self.app.log("Settings already OK", "ok")
            return
        text = "\n".join(f"{k} = {v:g}" for k, v in changes.items())
        if messagebox.askyesno("Fix settings", f"Set and save:\n\n{text}"):
            for k, v in changes.items():
                self.send(f"set {k} {v:g}")
            self.send("save")

    def add_ff_point(self):
        t, rpm = self.tel.series("rpm_abs")
        _, sp = self.tel.series("rpmsp")
        _, out = self.tel.series("govo")
        if len(rpm) < 50 or not sp or sp[-1] <= 0:
            self.ff_label.configure(text="run the governor at a steady RPM first")
            return
        r = sum(rpm[-50:]) / 50
        o = sum(out[-50:]) / 50
        if abs(sp[-1] - r) > 60:
            self.ff_label.configure(text=f"not steady yet (setpoint {sp[-1]:.0f}, actual {r:.0f})")
            return
        self.ff_points.append((r, o))
        self.ff_label.configure(text="points: " + ", ".join(f"{a:.0f}rpm->{b:.0f}" for a, b in self.ff_points))

    def fit_ff(self):
        if len(self.ff_points) < 2:
            self.ff_label.configure(text="need 2+ points at different RPM (e.g. 1500 and 3000)")
            return
        xs = [a for a, _ in self.ff_points]
        ys = [b for _, b in self.ff_points]
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        sxx = sum((x - mx) ** 2 for x in xs)
        if sxx < 1e4:
            self.ff_label.configure(text="points too close in RPM")
            return
        slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
        offset = my - slope * mx
        self.vars["govFF"].set(f"{slope:.4f}")
        self.vars["govFF0"].set(f"{offset:.0f}")
        self.ff_label.configure(text=f"fit: DShot = {slope:.4f} * rpm {offset:+.0f}  -> Apply, Save")

    def clear_ff(self):
        self.ff_points = []
        self.ff_label.configure(text="")

    # ---------- firmware lines
    def on_line(self, kind, fields, raw):
        if kind == "V" and len(fields) >= 2:
            self.version = fields[1]
        if kind != "P" or len(fields) < 2:
            return
        try:
            value = float(fields[1])
        except ValueError:
            return
        self.params[fields[0]] = value
        if fields[0] in self.vars:
            self.vars[fields[0]].set(f"{value:g}")

    def _curve_params(self):
        """Parameter values with the (not yet applied) entries on top, so the graph previews edits."""
        p = dict(self.params)
        for name, var in self.vars.items():
            try:
                p[name] = float(var.get())
            except ValueError:
                pass
        return p

    def draw_curve(self, stick=None):
        p = self._curve_params()
        key = tuple(round(p.get(k, 0), 4) for k in
                    ("govMinRpm", "rpmMaxStick", "rpmHover", "thrHoverPct", "thrFlat", "thrCurve")) + (
            None if stick is None else round(stick, 3),)
        if key == self._curve_key:
            return
        self._curve_key = key
        c = self.curve
        c.delete("all")
        w, h, m = 280, 170, 30
        top = max(p.get("rpmMaxStick", 3500), p.get("rpmHover", 3080)) * 1.05
        x = lambda t: m + t * (w - m - 8)
        y = lambda r: h - 18 - r / top * (h - 26)
        for t in (0, 0.25, 0.5, 0.75, 1.0):
            c.create_line(x(t), y(0), x(t), y(top), fill="#eef0f3")
            c.create_text(x(t), h - 9, text=f"{t:.0%}", font=("Segoe UI", 7), fill="#6b7280")
        for r in range(0, int(top) + 1, 1000):
            c.create_line(x(0), y(r), x(1), y(r), fill="#eef0f3")
            c.create_text(m - 3, y(r), text=f"{r // 1000}k", anchor="e", font=("Segoe UI", 7), fill="#6b7280")
        lin = dict(p, thrCurve=0)
        pts_l = [v for i in range(5, 101) for v in (x(i / 100), y(stick_to_rpm(i / 100, lin)))]
        pts = [v for i in range(5, 101) for v in (x(i / 100), y(stick_to_rpm(i / 100, p)))]
        c.create_line(*pts_l, fill="#9ca3af", dash=(3, 3))
        c.create_line(*pts, fill="#2563eb", width=2)
        hov, hp = p.get("rpmHover", 3080), p.get("thrHoverPct", 50) / 100
        if p.get("thrCurve", 0) > 0.5:
            c.create_oval(x(hp) - 4, y(hov) - 4, x(hp) + 4, y(hov) + 4, outline="#16a34a", width=2)
        if stick is not None and stick >= 0.05:
            r = stick_to_rpm(stick, p)
            c.create_oval(x(stick) - 4, y(r) - 4, x(stick) + 4, y(r) + 4, fill="#dc2626", outline="")
        c.create_text(m + 4, 8, text="RPM vs throttle stick (dashed = straight line)", anchor="w",
                      font=("Segoe UI", 7), fill="#374151")
        # RPM per 1 % of stick at hover, curve vs straight line
        d = lambda q, t: (stick_to_rpm(t + 0.005, q) - stick_to_rpm(t - 0.005, q))
        self.curve_text.configure(text=f"at {hov:.0f} rpm: {d(p, hp):.0f} rpm per 1 % stick "
                                       f"(straight line {d(lin, hp):.0f})")

    def _check(self, key, ok, warn=False):
        c, dot, label, text = self.checks[key]
        c.itemconfigure(dot, fill=GOOD if ok else (WARN if warn else BAD))

    def refresh(self):
        row = self.tel.latest
        p = self.params
        try:
            major = float(self.version.split(".")[0] + "." + self.version.split(".")[1]) if self.version else 0
        except (ValueError, IndexError):
            major = 0
        self._check("fw", major >= 2.0)
        self._check("gov", p.get("govOn", 0) > 0.5)
        self._check("cyc", round(p.get("cycMode", -1)) == 3)
        self._check("yaw", round(p.get("yawMode", -1)) == 2, warn=True)
        self._check("ang", abs(p.get("cycMaxAngle", 0) - 15) < 0.01, warn=True)
        full = p.get("rpmMaxStick", 0)
        self._check("rpm", 0 < full <= 3500, warn=True)        # yellow above 3500: blade load
        self._check("lim", p.get("rpmLimit", 0) >= full + 200)
        need = p.get("govFF", 0.55) * full + p.get("govFF0", -300) + 150
        self._check("max", p.get("mainMax", 0) >= min(need, 2047) and need <= 2047)
        c, dot, label, text = self.checks["max"]
        label.configure(text=text if need <= 2047 else f"Full-stick RPM needs DShot ~{need - 150:.0f}: no headroom left")
        self._check("min", p.get("cycOnRpm", 0) >= 2000 and 0 < p.get("cycOffRpm", 0) <= p.get("cycOnRpm", 0), warn=True)
        self.draw_curve(row.get("thr") if row else None)
        if not row:
            return
        self._check("rc", bool(row.get("rcok")))
        self._check("sw", not row.get("armsw") or self.tel.state_name() == "ARMED_RC", warn=True)
        self._check("thr", row.get("thr", 1) < 0.05 or self.tel.state_name() == "ARMED_RC", warn=True)
        self._check("imu", 900 < row.get("imuhz", 0) < 1100 and bool(row.get("accok")))

        state = self.tel.state_name()
        if row.get("land"):
            text, color = "RC LOST - LEVELLING + SPOOLING DOWN", "#b91c1c"
        elif state == "ARMED_RC":
            text, color = "FLYING ON RC", "#b91c1c"
        elif state == "ARMED_GUI":
            text, color = "ARMED (GUI bench)", "#a21caf"
        else:
            text, color = state, "#374151"
        self.state_label.configure(text=text, foreground=color)
        self.values.update_from(row)
        self.plot.update_plot()
