"""Cyclic: phase identification (sweep + fit), open-loop check, roll/pitch angle + rate PID tuning."""

import time
import tkinter as tk
from tkinter import messagebox, ttk

import matplotlib
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from ..cyclic_fit import combine_single_axis, fit_sweep, phase_slope
from ..widgets import LivePlot, Readouts
from .base import Panel
from .motors import MotorChannel
from .yaw import step_metrics

MODES = [(0, "Off"), (1, "Open loop (amplitude)"), (2, "Rate loop"), (3, "Angle loop (angle + rate)")]

AXIS_GAINS = [("AngKp", "Angle P", "deg/s per deg"), ("RateKp", "Rate P", "amp per deg/s"),
              ("RateKi", "Rate I", "amp per deg"), ("RateKd", "Rate D", "amp per deg/s^2")]

SHARED = [("cycPhase", "Phase (deg)"), ("cycPitchSign", "Pitch sign"), ("cycPhaseSlope", "Slope /1000rpm"),
          ("cycRefRpm", "Ref RPM"), ("cycOnRpm", "On above RPM"), ("cycOffRpm", "Off below RPM"), ("cycMax", "Max amp"),
          ("cycBaseFrac", "Amp / throttle"), ("cycDeadFrac", "Dead zone comp"), ("cycDeadW", "Dead zone blend"),
("cycMaxAngle", "Max angle"), ("cycMaxRate", "Max rate"), ("cycIntMax", "Int limit"),
          ("cycLpfHz", "Rate LPF Hz"), ("cycNotch", "Notch on"), ("cycNotchQ", "Notch Q"), ("tiltLimit", "Tilt limit")]

GUIDE = (
    "1. Stand: 2-axis gimbal (or roll stand, then turn the heli 90 deg for pitch).\n"
    "2. Main at hover RPM, cycMode Off -> Run sweep. Check the fit, Apply phase, Save.\n"
    "3. Open loop: +Roll amp must roll RIGHT, +Pitch amp nose UP. If not, re-check the fit.\n"
    "4. Rate loop: Use suggested gains, rate steps; raise Rate P until it rings, halve it.\n"
    "5. Add Rate I until no drift; small Rate D only for overshoot.\n"
    "6. Angle loop: angle steps, Angle P for ~5-10 % overshoot. Save + back up."
)


class CyclicPanel(Panel):
    title = "Cyclic"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        self.params = {}
        self.limits = {}                # name -> (min, max) from the firmware
        self.sweep_rows = []
        self.sweep_info = None          # (amp, steps, pulse_ms, rest_ms)
        self.fit = None
        self.phase_points = []          # (rpm, phase) of applied fits, for the slope
        self.roll_fit = None            # last roll-only sweep (roll stand)
        self.pitch_fit = None           # last pitch-only sweep (pitch stand)
        self.step = None

        left = ttk.Frame(self)
        left.pack(side="left", fill="y")

        setup = ttk.LabelFrame(left, text="Mode", padding=6)
        setup.pack(fill="x")
        self.mode_var = tk.IntVar(value=0)
        for value, text in MODES:
            ttk.Radiobutton(setup, text=text, value=value, variable=self.mode_var,
                            command=lambda: self.send(f"set cycMode {self.mode_var.get()}")).pack(anchor="w")

        bench = ttk.LabelFrame(left, text="Bench run", padding=6)
        bench.pack(fill="x", pady=(6, 0))
        bar = ttk.Frame(bench)
        bar.pack(fill="x")
        ttk.Button(bar, text="ARM (bench)", command=self.arm).pack(side="left")
        ttk.Button(bar, text="DISARM", command=lambda: self.send("disarm")).pack(side="left", padx=4)
        self.main = MotorChannel(bench, self, "main", "Main motor", 1000)
        self.main.pack(fill="x", pady=(4, 0))

        ol = ttk.LabelFrame(left, text="Open-loop check (mode 1)", padding=6)
        ol.pack(fill="x", pady=(6, 0))
        self.ol_amp = tk.StringVar(value="150")
        ttk.Label(ol, text="Amplitude").grid(row=0, column=0, sticky="w")
        ttk.Entry(ol, textvariable=self.ol_amp, width=6).grid(row=0, column=1, sticky="w")
        for i, (label, r, p) in enumerate([("+Roll (right)", 1, 0), ("-Roll", -1, 0), ("+Pitch (nose up)", 0, 1),
                                           ("-Pitch", 0, -1), ("Zero", 0, 0)]):
            ttk.Button(ol, text=label, command=lambda r=r, p=p: self.open_loop(r, p)).grid(
                row=1 + i // 2, column=i % 2, sticky="ew", padx=1, pady=1)

        gains = ttk.LabelFrame(left, text="Gains (Apply = live, Save = keep)", padding=6)
        gains.pack(fill="x", pady=(6, 0))
        ttk.Label(gains, text="").grid(row=0, column=0)
        ttk.Label(gains, text="Roll", font=("Segoe UI", 9, "bold")).grid(row=0, column=1)
        ttk.Label(gains, text="Pitch", font=("Segoe UI", 9, "bold")).grid(row=0, column=2)
        self.vars = {}
        for r, (suffix, label, unit) in enumerate(AXIS_GAINS, start=1):
            ttk.Label(gains, text=label).grid(row=r, column=0, sticky="w")
            for c, axis in enumerate(("roll", "pitch"), start=1):
                var = tk.StringVar()
                e = ttk.Entry(gains, textvariable=var, width=8)
                e.grid(row=r, column=c, padx=2, pady=1)
                e.bind("<Return>", lambda ev: self.apply())
                self.vars[axis + suffix] = var
            ttk.Label(gains, text=unit, font=("Segoe UI", 7), foreground="#4b5563").grid(row=r, column=3, sticky="w")
        base = len(AXIS_GAINS) + 1
        for i, (name, label) in enumerate(SHARED):
            r, c = divmod(i, 2)
            ttk.Label(gains, text=label, font=("Segoe UI", 8)).grid(row=base + r, column=2 * c if c == 0 else 2, sticky="w")
            var = tk.StringVar()
            ttk.Entry(gains, textvariable=var, width=8).grid(row=base + r, column=1 if c == 0 else 3, padx=2, pady=1, sticky="w")
            self.vars[name] = var
        gb = ttk.Frame(gains)
        gb.grid(row=base + (len(SHARED) + 1) // 2, column=0, columnspan=4, sticky="w", pady=(4, 0))
        ttk.Button(gb, text="Apply", command=self.apply).pack(side="left")
        ttk.Button(gb, text="Save", command=lambda: (self.apply(), self.send("save"))).pack(side="left", padx=4)
        ttk.Button(gb, text="Use suggested", command=self.use_suggested).pack(side="left")

        mid = ttk.Frame(self)
        mid.pack(side="left", fill="y", padx=8)

        sw = ttk.LabelFrame(mid, text="Phase identification (sweep)", padding=6)
        sw.pack(fill="x")
        self.sw_vars = {}
        for i, (key, label, default) in enumerate([("amp", "Amplitude", "200"), ("steps", "Steps (even)", "12"),
                                                   ("pulse", "Pulse ms", "250"), ("rest", "Rest ms", "1500")]):
            ttk.Label(sw, text=label).grid(row=i // 2, column=(i % 2) * 2, sticky="w")
            var = tk.StringVar(value=default)
            ttk.Entry(sw, textvariable=var, width=6).grid(row=i // 2, column=(i % 2) * 2 + 1, padx=2, pady=1)
            self.sw_vars[key] = var
        sb = ttk.Frame(sw)
        sb.grid(row=2, column=0, columnspan=4, sticky="w", pady=(4, 0))
        ttk.Button(sb, text="Run sweep", command=self.run_sweep).pack(side="left")
        ttk.Button(sb, text="Stop", command=lambda: self.send("cycstop")).pack(side="left", padx=4)
        ttk.Button(sb, text="Apply phase", command=self.apply_phase).pack(side="left")
        ttk.Button(sb, text="Slope from sweeps", command=self.apply_slope).pack(side="left", padx=4)
        self.sw_status = ttk.Label(sw, text="", font=("Consolas", 8), justify="left", wraplength=360)
        self.sw_status.grid(row=3, column=0, columnspan=4, sticky="w")

        self.fig = Figure(figsize=(3.8, 3.2), dpi=90)
        self.ax = self.fig.add_subplot(111)
        self.fig.subplots_adjust(left=0.16, right=0.97, top=0.9, bottom=0.14)
        self.canvas = FigureCanvasTkAgg(self.fig, master=sw)
        self.canvas.get_tk_widget().grid(row=4, column=0, columnspan=4)
        self._draw_sweep()

        idf = ttk.LabelFrame(mid, text="Identification run (1 kHz recording -> IDnnn.CSV on the SD card)", padding=6)
        idf.pack(fill="x", pady=(6, 0))
        self.id_axis = tk.StringVar(value="pitch")
        self.id_type = tk.StringVar(value="chirp")
        ttk.Label(idf, text="Axis").grid(row=0, column=0, sticky="w")
        ttk.Combobox(idf, textvariable=self.id_axis, values=["pitch", "roll"], width=6, state="readonly").grid(row=0, column=1, padx=2, pady=1)
        ttk.Label(idf, text="Signal").grid(row=0, column=2, sticky="w")
        ttk.Combobox(idf, textvariable=self.id_type, values=["chirp", "square", "prbs"], width=7, state="readonly").grid(row=0, column=3, padx=2, pady=1)
        self.id_vars = {}
        for i, (key, label, default) in enumerate([("amp", "Amplitude", "150"), ("f0", "From Hz", "0.3"),
                                                   ("f1", "To Hz", "8"), ("dur", "Seconds", "14")]):
            ttk.Label(idf, text=label).grid(row=1 + i // 2, column=(i % 2) * 2, sticky="w")
            var = tk.StringVar(value=default)
            ttk.Entry(idf, textvariable=var, width=6).grid(row=1 + i // 2, column=(i % 2) * 2 + 1, padx=2, pady=1)
            self.id_vars[key] = var
        ib = ttk.Frame(idf)
        ib.grid(row=3, column=0, columnspan=4, sticky="w", pady=(4, 0))
        ttk.Button(ib, text="Run", command=self.run_id).pack(side="left")
        ttk.Button(ib, text="Stop", command=lambda: self.send("cycstop")).pack(side="left", padx=4)
        ttk.Button(ib, text="Slow 0.3-8 Hz", command=lambda: self._id_preset("150", "0.3", "8")).pack(side="left")
        ttk.Button(ib, text="Fast 6-45 Hz", command=lambda: self._id_preset("250", "6", "45")).pack(side="left", padx=4)
        self.id_status = ttk.Label(idf, font=("Consolas", 8), justify="left", wraplength=360,
                                   text="Main at test RPM, any cyclic mode (Off = open loop).\n"
                                        "Then: SD tab -> download IDnnn.CSV -> MATLAB cyclic_identify.")
        self.id_status.grid(row=4, column=0, columnspan=4, sticky="w")

        st = ttk.LabelFrame(mid, text="Step tests", padding=6)
        st.pack(fill="x", pady=(6, 0))
        ttk.Label(st, text="Angle (mode 3), deg").grid(row=0, column=0, columnspan=6, sticky="w")
        for i, (label, r, p) in enumerate([("R-10", -10, 0), ("R+10", 10, 0), ("P-10", 0, -10), ("P+10", 0, 10), ("Level", 0, 0)]):
            ttk.Button(st, text=label, width=6, command=lambda r=r, p=p: self.angle_step(r, p)).grid(row=1, column=i, padx=1)
        ttk.Label(st, text="Rate (mode 2), deg/s").grid(row=2, column=0, columnspan=6, sticky="w", pady=(4, 0))
        for i, (label, r, p) in enumerate([("p-30", -30, 0), ("p+30", 30, 0), ("q-30", 0, -30), ("q+30", 0, 30), ("Zero", 0, 0)]):
            ttk.Button(st, text=label, width=6, command=lambda r=r, p=p: self.rate_step(r, p)).grid(row=3, column=i, padx=1)
        self.metrics = ttk.Label(st, text="", font=("Consolas", 9), justify="left")
        self.metrics.grid(row=4, column=0, columnspan=6, sticky="w", pady=(4, 0))

        self.values = Readouts(mid, [
            ("roll", "Roll", "{:+.1f}"), ("rollsp", "Roll sp", "{:+.1f}"), ("pitch", "Pitch", "{:+.1f}"),
            ("pitchsp", "Pitch sp", "{:+.1f}"), ("cycr", "Roll amp", "{:+.0f}"), ("cycp", "Pitch amp", "{:+.0f}"),
            ("cph", "Phase now", "{:.1f}"), ("clim", "Amp limit", "{:.0f}"), ("rpm", "RPM", "{:.0f}"),
        ], columns=2)
        self.values.pack(fill="x", pady=(6, 0))
        self.loop_label = ttk.Label(mid, text="", font=("Segoe UI", 10, "bold"))
        self.loop_label.pack(anchor="w")
        ttk.Label(mid, text=GUIDE, wraplength=380, justify="left", font=("Segoe UI", 8)).pack(anchor="w", pady=(4, 0))

        self.plot = LivePlot(self, self.tel, [
            ("Roll (deg)", [("roll", "roll"), ("rollsp", "setpoint")]),
            ("Pitch (deg)", [("pitch", "pitch"), ("pitchsp", "setpoint")]),
            ("Rates (deg/s)", [("pf", "p"), ("prsp", "p sp"), ("qf", "q"), ("qrsp", "q sp")]),
            ("Cyclic amplitude (DShot)", [("cycr", "roll"), ("cycp", "pitch")]),
        ], window_s=10, height=6)
        self.plot.pack(side="left", fill="both", expand=True)

    # ---------- actions
    def arm(self):
        if messagebox.askokcancel("Arm", "Helicopter on the gimbal / roll stand, both rotors clear.\n"
                                         "Esc / STOP stops everything. Arm now?"):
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

    def open_loop(self, r, p):
        try:
            amp = float(self.ol_amp.get())
        except ValueError:
            return
        self.send(f"cycol {r * amp:g} {p * amp:g}")

    def run_sweep(self):
        try:
            amp = float(self.sw_vars["amp"].get())
            steps = int(self.sw_vars["steps"].get())
            pulse = int(self.sw_vars["pulse"].get())
            rest = int(self.sw_vars["rest"].get())
        except ValueError:
            self.sw_status.configure(text="sweep settings must be numbers")
            return
        if self.tel.get("rpm", 0) == 0:
            self.sw_status.configure(text="Arm and run the main motor at hover speed first")
            return
        self.sweep_rows = []
        self.sweep_info = (amp, steps, pulse, rest)
        self.fit = None
        self._draw_sweep()
        self.send(f"cycsweep {amp:g} {steps} {pulse} {rest}")
        self.sw_status.configure(text=f"running: {steps} pulses, about {steps * (pulse + rest) / 1000:.0f} s")

    def _id_preset(self, amp, f0, f1):
        self.id_type.set("chirp")
        for key, value in (("amp", amp), ("f0", f0), ("f1", f1), ("dur", "14")):
            self.id_vars[key].set(value)

    def run_id(self):
        try:
            amp = float(self.id_vars["amp"].get())
            f0 = float(self.id_vars["f0"].get())
            f1 = float(self.id_vars["f1"].get())
            dur = float(self.id_vars["dur"].get())
        except ValueError:
            self.id_status.configure(text="identification settings must be numbers")
            return
        if self.tel.get("rpm", 0) == 0:
            self.id_status.configure(text="Arm and run the main motor at the test speed first")
            return
        self.send(f"cycid {self.id_axis.get()} {self.id_type.get()} {amp:g} {f0:g} {f1:g} {dur:g}")
        self.id_status.configure(text="starting...")

    def apply_phase(self):
        if not self.fit:
            self.sw_status.configure(text="run a sweep first")
            return
        f = self.fit
        msg = ""
        if f.axis == "both":
            phase, sign = f.roll_phase, f.pitch_sign
            msg = "Both axes set."
        else:
            if f.axis == "roll":
                self.roll_fit = f
            else:
                self.pitch_fit = f
            if self.roll_fit and self.pitch_fit:
                phase, sign, err = combine_single_axis(self.roll_fit, self.pitch_fit)
                msg = f"Roll + pitch sweeps combined (90 deg spacing off by {err:.0f} deg)."
                if err > 30:
                    msg += " Large - check the two sweeps were at the same RPM."
            elif f.axis == "roll":
                phase, sign = f.roll_phase, None
                msg = "Roll axis set. Pitch sign still unknown: sweep on the pitch stand next."
            else:
                # keep the current pitch sign and place the pitch axis correctly
                sign_now = 1 if self.params.get("cycPitchSign", 1) >= 0 else -1
                phase, sign = ((f.pitch_phase - sign_now * 90 + 180) % 360) - 180, None
                msg = ("PITCH axis set (roll may be mirrored until a roll sweep is done) - "
                       "fine for pitch tests on this stand.")
        self.send(f"set cycPhase {phase:.1f}")
        if sign:
            self.send(f"set cycPitchSign {sign}")
        self.send(f"set cycRefRpm {f.rpm:.0f}")
        self.phase_points.append((f.rpm, phase))
        self.sw_status.configure(text=self.sw_status.cget("text") + f"\nApplied: {msg} Press Save to keep it.")

    def apply_slope(self):
        res = phase_slope(self.phase_points)
        if not res:
            self.sw_status.configure(text="Apply sweeps at 2+ speeds at least 200 rpm apart first")
            return
        slope, ref_rpm, ref_phase = res
        self.send(f"set cycPhaseSlope {slope:.1f}")
        self.send(f"set cycRefRpm {ref_rpm:.0f}")
        self.send(f"set cycPhase {ref_phase:.1f}")
        self.sw_status.configure(text=f"phase {ref_phase:.1f} deg at {ref_rpm:.0f} rpm, slope {slope:+.1f} deg/1000 rpm")

    def use_suggested(self):
        if not self.fit or not self.fit.suggested:
            self.app.log("Run a sweep first (gains are estimated from it)", "err")
            return
        filled = []
        for name, value in self.fit.suggested.items():
            if name in self.vars:
                lo, hi = self.limits.get(name, (float("-inf"), float("inf")))
                value = min(max(value, lo), hi)
                # start at half the estimate: the stand makes the rotor look weaker than in flight
                if "Rate" in name:
                    value = round(value / 2, 3)
                self.vars[name].set(f"{value:g}")
                filled.append(name)
        axes = sorted({n.replace("AngKp", "").replace("RateKp", "").replace("RateKi", "").replace("RateKd", "") for n in filled})
        self.app.log(f"Suggested gains (half of estimate) filled for: {', '.join(axes)} - press Apply", "ok")

    def angle_step(self, r, p):
        self.send(f"att {r} {p}")
        self._start_step("roll" if r or not p else "pitch", r if r or not p else p)

    def rate_step(self, r, p):
        self.send(f"crate {r} {p}")
        self._start_step("pf" if r or not p else "qf", r if r or not p else p)

    def _start_step(self, field, target):
        self.step = (field, time.monotonic(), self.tel.get(field, 0), float(target), self.tel.get("ms", 0) / 1000.0)
        self.metrics.configure(text="measuring...")

    # ---------- firmware lines
    def on_line(self, kind, fields, raw):
        if kind == "P" and len(fields) >= 2:
            try:
                value = float(fields[1])
            except ValueError:
                return
            self.params[fields[0]] = value
            if len(fields) >= 4:
                try:
                    self.limits[fields[0]] = (float(fields[2]), float(fields[3]))
                except ValueError:
                    pass
            if fields[0] in self.vars:
                self.vars[fields[0]].set(f"{value:g}")
            elif fields[0] == "cycMode":
                self.mode_var.set(int(value))
            elif fields[0] == "mainMax":
                self.main.set_limit(value)
        elif kind == "SWP_BEGIN":
            self.sweep_rows = []
        elif kind == "SWP" and len(fields) >= 7:
            try:
                self.sweep_rows.append((float(fields[1]), float(fields[2]), float(fields[3]), float(fields[6])))
            except ValueError:
                return
            self.sw_status.configure(text=f"pulse {len(self.sweep_rows)}: phase {fields[1]}  dp {fields[2]}  dq {fields[3]}")
            self._draw_sweep()
        elif kind == "SWP_END":
            rpm = float(fields[0]) if fields else 0.0
            self._finish_sweep(rpm)
        elif kind == "SWP_ABORT":
            self.sw_status.configure(text="sweep aborted: " + ",".join(fields))
        elif kind == "CID_BEGIN":
            self.id_status.configure(text=f"recording {fields[-1] if fields else '?'} s of excitation - keep clear")
        elif kind == "CID_END":
            self.id_status.configure(text="recorded, writing to the SD card (about 3 s)...")
        elif kind == "CID_SAVED" and fields:
            self.id_status.configure(text=f"saved {fields[0]} ({fields[1] if len(fields) > 1 else '?'} samples).\n"
                                          "SD tab -> download it -> MATLAB: cyclic_identify('<file>')")
        elif kind == "CID_ABORT":
            self.id_status.configure(text="identification aborted: " + ",".join(fields))

    def _finish_sweep(self, rpm):
        amp, steps, pulse, rest = self.sweep_info or (200, 12, 250, 1500)
        rows = [(p, dp, dq) for p, dp, dq, _ in self.sweep_rows]
        self.fit = fit_sweep(rows, amp, pulse / 1000.0, rpm)
        if not self.fit:
            self.sw_status.configure(text="not enough pulses for a fit")
            return
        f = self.fit
        sign = {1: "+1", -1: "-1", 0: "unknown"}[f.pitch_sign]
        if f.axis == "pitch":
            head = f"PITCH phase {f.pitch_phase:+.1f} deg (pitch-only stand)   R^2 {f.r2:.2f}\n"
        else:
            head = f"roll phase {f.roll_phase:+.1f} deg   pitch sign {sign}   R^2 {f.r2:.2f}\n"
        text = (f"Sweep at {rpm:.0f} rpm, amp {amp:g}\n" + head +
                f"response roll {f.k_roll:.1f} deg/s  pitch {f.k_pitch:.1f} deg/s per pulse\n"
                f"gain roll {f.b_roll:.3f}  pitch {f.b_pitch:.3f} deg/s^2 per amp")
        if f.notes:
            text += "\n! " + "\n! ".join(f.notes)
        self.sw_status.configure(text=text)
        self._draw_sweep()

    def _draw_sweep(self):
        ax = self.ax
        ax.clear()
        ax.set_title("Rate response per pulse", fontsize=8)
        ax.set_xlabel("dp roll (deg/s)", fontsize=7)
        ax.set_ylabel("dq pitch (deg/s)", fontsize=7)
        ax.tick_params(labelsize=7)
        ax.axhline(0, color="#9ca3af", lw=0.8)
        ax.axvline(0, color="#9ca3af", lw=0.8)
        lim = 1.0
        cmap = matplotlib.colormaps["hsv"]
        for phase, dp, dq, _ in self.sweep_rows:
            color = cmap((phase % 360) / 360.0)
            ax.annotate("", xy=(dp, dq), xytext=(0, 0), arrowprops=dict(arrowstyle="->", color=color, lw=1.2))
            ax.text(dp, dq, f"{phase:.0f}", fontsize=6)
            lim = max(lim, abs(dp), abs(dq))
        if self.fit:
            f = self.fit
            if f.axis == "pitch":
                ax.annotate("", xy=(0, f.k_pitch), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color="k", lw=2))
                ax.text(0, f.k_pitch, f" +pitch @ {f.pitch_phase:.0f} deg", fontsize=7)
            else:
                ax.annotate("", xy=(f.k_roll, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color="k", lw=2))
                ax.text(f.k_roll, 0, f" +roll @ {f.roll_phase:.0f} deg", fontsize=7)
        lim *= 1.25
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect("equal", adjustable="box")
        self.canvas.draw_idle()

    def _finish_step(self):
        field, started, start, target, t0 = self.step
        if time.monotonic() - started < 3.0:
            return
        self.step = None
        t, y = self.tel.series(field)
        m = step_metrics(t, y, t0, start, target)
        if not m:
            self.metrics.configure(text="step too small / no data")
            return
        rise, over, settle, err = m
        fmt = lambda v, f: f.format(v) if v is not None else "-"
        self.metrics.configure(text=(f"{field} step {start:+.1f} -> {target:+.1f}\n"
                                     f"rise {fmt(rise, '{:.2f} s')}  overshoot {over:.0f} %\n"
                                     f"settle {fmt(settle, '{:.2f} s')}  final error {err:+.2f}"))

    def refresh(self):
        row = self.tel.latest
        if not row:
            return
        self.values.update_from(row)
        mode = int(row.get("cmode", 0))
        if row.get("swp"):
            self.loop_label.configure(text="PHASE SWEEP RUNNING", foreground="#b45309")
        elif row.get("cact"):
            self.loop_label.configure(text=f"CYCLIC ACTIVE - {MODES[mode][1]}", foreground="#15803d")
        else:
            self.loop_label.configure(text="cyclic idle (off, disarmed or RPM not yet above cycOnRpm / below cycOffRpm)", foreground="#6b7280")
        if self.step:
            self._finish_step()
        self.plot.update_plot()
