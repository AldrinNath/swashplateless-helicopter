"""Optical flow (MechFlow V1: PMW3901 + VL53L1X): live data, rotation calibration, position-hold settings."""

import math
import tkinter as tk
from tkinter import ttk

from ..widgets import LivePlot, Readouts
from .base import Panel

HOLD = {0: "off", 1: "VELOCITY hold", 2: "POSITION hold", -1: "velocity hold wanted - flow/height not usable",
        -2: "position hold wanted - flow/height not usable"}

GUIDE = (
    "Wiring: module TX -> Teensy pin 0 (RX1), 5V, GND. Check first that the module TX idles at 3.3 V "
    "(Teensy pins are not 5 V tolerant). Mount it under the body, lens down, clear of the skids.\n"
    "1. Status: 'quality' > 60 over a textured floor, 'range' follows the height.\n"
    "2. Rotation calibration (rotor stopped): Start, rock the helicopter by hand in roll AND pitch "
    "(+-20 deg, ~1 Hz) for 15 s, 30-60 cm above texture, keeping the sensor in place. Stop + fit "
    "(fit should be > 80 %), Apply, Save. After it, the flow and gyro traces lie on top of each other.\n"
    "3. Translation check: hold it level at ~50 cm, Zero position (the nose direction becomes 'up' on the "
    "map), carry it 1 m along the NOSE without turning it: the trace goes straight up, x about +1.0 m, "
    "'Vel right' stays near 0. 1 m to the RIGHT: straight right, y about +1.0 m, 'Vel fwd' near 0.\n"
    "4. Flight: posMode 1, switch on posSwCh (default CH6) to MID = velocity hold. Hover > 0.5 m, flip "
    "the switch: it should stop drifting. Sticks command a speed. Then posMode 2 and switch HIGH = "
    "position hold. Switch low = normal angle mode at once. Throttle stays manual."
)


class FlowPanel(Panel):
    title = "Flow"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        self.params = {}
        self.trace = []

        left = ttk.Frame(self)
        left.pack(side="left", fill="y")

        st = ttk.LabelFrame(left, text="Sensor", padding=6)
        st.pack(fill="x")
        self.values = Readouts(st, [
            ("fq", "Flow quality", "{:.0f}"), ("frng", "Range (mm)", "{:.0f}"),
            ("fhgt", "Height (m)", "{:.3f}"), ("ffx", "Flow x (rad/s)", "{:+.3f}"),
            ("ffy", "Flow y (rad/s)", "{:+.3f}"), ("fgq", "Gyro q (rad/s)", "{:+.3f}"),
            ("fgp", "Gyro p (rad/s)", "{:+.3f}"), ("fvx", "Vel fwd (m/s)", "{:+.2f}"),
            ("fvy", "Vel right (m/s)", "{:+.2f}"), ("fpx", "Pos x (m)", "{:+.2f}"),
            ("fpy", "Pos y (m)", "{:+.2f}"), ("yaw", "Heading (deg)", "{:+.0f}"),
            ("ekh", "EKF height (m)", "{:.3f}"), ("ekvz", "EKF climb (m/s)", "{:+.2f}"),
            ("ekr", "Trim roll (deg)", "{:+.1f}"), ("ekp", "Trim pitch (deg)", "{:+.1f}"),
            ("ekg", "Innovation/gate", "{:.2f}"),
        ], columns=2)
        self.values.pack(fill="x")
        self.hold_label = ttk.Label(st, text="", font=("Segoe UI", 10, "bold"))
        self.hold_label.pack(anchor="w", pady=(4, 0))
        bar = ttk.Frame(st)
        bar.pack(fill="x", pady=(4, 0))
        ttk.Button(bar, text="Status", command=lambda: self.send("flow")).pack(side="left")
        ttk.Button(bar, text="Zero position", command=self.zero).pack(side="left", padx=4)
        self.status = ttk.Label(st, text="", font=("Consolas", 8), wraplength=380, justify="left")
        self.status.pack(anchor="w")

        cal = ttk.LabelFrame(left, text="Rotation calibration (rotor stopped)", padding=6)
        cal.pack(fill="x", pady=(6, 0))
        cb = ttk.Frame(cal)
        cb.pack(fill="x")
        ttk.Button(cb, text="Start", command=lambda: self.send("flowcal start")).pack(side="left")
        ttk.Button(cb, text="Stop + fit", command=lambda: self.send("flowcal stop")).pack(side="left", padx=4)
        ttk.Button(cb, text="Apply", command=lambda: self.send("flowcal apply")).pack(side="left")
        ttk.Button(cb, text="Save", command=lambda: self.send("save")).pack(side="left", padx=4)
        self.cal_label = ttk.Label(cal, text="not run", font=("Consolas", 8), wraplength=380, justify="left")
        self.cal_label.pack(anchor="w", pady=(4, 0))

        self.vars = {}
        self._param_box(left, "Flow + position hold (Apply = live, Save = keep)", [
            ("posMode", "Mode 0/1/2"), ("posSwCh", "Switch ch"), ("velKp", "Vel P deg/(m/s)"),
            ("velKi", "Vel I deg/m"), ("velIntMax", "Vel I limit deg"), ("posKp", "Pos P 1/s"),
            ("posMaxVel", "Pos max m/s"), ("posStickVel", "Stick m/s"), ("posMaxTilt", "Max tilt deg"),
            ("posMinHgt", "Min height m"), ("flowMinQual", "Min quality"), ("flowDelayMs", "Gyro delay ms")])
        self._param_box(left, "Estimator: 1 = EKF, 0 = low-pass (Vel LPF Hz)", [
            ("flowEst", "Estimator 0/1"), ("flowLpfHz", "Vel LPF Hz"), ("ekfAccNoise", "Accel noise"),
            ("ekfFlowNoise", "Flow noise"), ("ekfBiasNoise", "Trim noise"), ("ekfRngNoise", "Range noise"),
            ("ekfDrag", "Drag 1/s"), ("ekfGate", "Gate sigmas")])

        mid = ttk.Frame(self)
        mid.pack(side="left", fill="y", padx=8)
        ttk.Label(mid, text="Position trace (top view, 1 m grid)").pack(anchor="w")
        self.map = tk.Canvas(mid, width=300, height=300, bg="#111827", highlightthickness=0)
        self.map.pack()
        ttk.Button(mid, text="Clear trace", command=lambda: self.trace.clear()).pack(anchor="w", pady=4)
        ttk.Label(mid, text=GUIDE, wraplength=300, justify="left", font=("Segoe UI", 8)).pack(anchor="w", pady=(6, 0))

        self.plot = LivePlot(self, self.tel, [
            ("Pitch axis: flow vs gyro (rad/s) - should overlap when rocking", [("ffx", "flow x"), ("fgq", "gyro q")]),
            ("Roll axis: flow vs gyro (rad/s)", [("ffy", "flow y"), ("fgp", "gyro p")]),
            ("Forward velocity (m/s): estimate vs one-frame measurement", [("fvx", "estimate"), ("fvxm", "measured")]),
            ("Right velocity (m/s)", [("fvy", "estimate"), ("fvym", "measured")]),
            ("Height (m)", [("fhgt", "rangefinder"), ("ekh", "EKF")]),
            ("Flow quality (0-255)", [("fq", "quality")]),
        ], window_s=10, height=8.5)
        self.plot.pack(side="left", fill="both", expand=True)

    def _param_box(self, parent, title, names):
        box = ttk.LabelFrame(parent, text=title, padding=6)
        box.pack(fill="x", pady=(6, 0))
        for i, (name, label) in enumerate(names):
            r, c = divmod(i, 2)
            ttk.Label(box, text=label, font=("Segoe UI", 8)).grid(row=r, column=2 * c, sticky="w")
            var = tk.StringVar()
            ttk.Entry(box, textvariable=var, width=7).grid(row=r, column=2 * c + 1, padx=2, pady=1, sticky="w")
            self.vars[name] = var
        gb = ttk.Frame(box)
        gb.grid(row=(len(names) + 1) // 2, column=0, columnspan=4, sticky="w", pady=(4, 0))
        ttk.Button(gb, text="Apply", command=self.apply).pack(side="left")
        ttk.Button(gb, text="Save", command=lambda: (self.apply(), self.send("save"))).pack(side="left", padx=4)

    # ---------- actions
    def zero(self):
        self.send("flowzero")
        self.trace.clear()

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

    # ---------- firmware lines
    def on_line(self, kind, fields, raw):
        if kind == "P" and len(fields) >= 2:
            try:
                self.params[fields[0]] = float(fields[1])
            except ValueError:
                return
            if fields[0] in self.vars:
                self.vars[fields[0]].set(fields[1])
        elif kind == "FLOW":
            self.status.configure(text=raw[5:])
        elif kind == "FCAL" and len(fields) >= 8:
            n, lag, r2, m11, m12, m21, m22, rms = fields[:8]
            qual = ""
            if len(fields) >= 10:                     # fw 2.9.1+: frames skipped for low quality, mean quality
                qual = f"{fields[8]} frames below min quality, mean quality {fields[9]}\n"
            self.cal_label.configure(text=(f"{n} frames, gyro rms {rms} rad/s, best delay {lag} ms, fit {float(r2) * 100:.0f} %\n"
                                           f"M = [{m11} {m12}; {m21} {m22}]\n" + qual +
                                           ("good - press Apply, then Save" if float(r2) > 0.8 else
                                              "POOR fit - rock about the sensor, over more texture, a bit harder")))
        elif kind == "FCAL_FAIL":
            self.cal_label.configure(text="failed: " + ",".join(fields))

    def refresh(self):
        row = self.tel.latest
        if not row:
            return
        self.values.update_from(row)
        m = int(row.get("phm", 0))
        color = "#15803d" if m > 0 else ("#b45309" if m < 0 else "#6b7280")
        self.hold_label.configure(text="Hold: " + HOLD.get(m, str(m)), foreground=color)
        if "fpx" in row:
            p = (row.get("fpx", 0.0), row.get("fpy", 0.0))
            if not self.trace or abs(p[0] - self.trace[-1][0]) + abs(p[1] - self.trace[-1][1]) > 0.005:
                self.trace.append(p)
                del self.trace[:-2000]
        self._draw_map(row.get("fpsi"))
        self.plot.update_plot()

    def _draw_map(self, psi=None):
        c = self.map
        c.delete("all")
        size, half = 300, 2.0                         # +-2 m
        sc = size / (2 * half)
        for k in range(-2, 3):
            x = size / 2 + k * sc
            c.create_line(x, 0, x, size, fill="#374151")
            c.create_line(0, x, size, x, fill="#374151")
        # x (forward at heading 0) points UP, y (right) points RIGHT
        pts = [(size / 2 + py * sc, size / 2 - px * sc) for px, py in self.trace]
        if len(pts) > 1:
            c.create_line(*[v for p in pts for v in p], fill="#60a5fa", width=2)
        x, y = pts[-1] if pts else (size / 2, size / 2)
        if psi is not None:                           # nose direction (fw 2.9.2+): up = nose at the last Zero
            a = math.radians(psi)
            c.create_line(x, y, x + 28 * math.sin(a), y - 28 * math.cos(a), fill="#f59e0b", width=3, arrow="last")
        c.create_oval(x - 5, y - 5, x + 5, y + 5, fill="#f59e0b", outline="")
        c.create_text(6, 6, anchor="nw", fill="#9ca3af", font=("Segoe UI", 8),
                      text="up = nose direction at the last Zero, arrow = nose now"
                      + (f" ({psi:+.0f} deg)" if psi is not None else ""))
