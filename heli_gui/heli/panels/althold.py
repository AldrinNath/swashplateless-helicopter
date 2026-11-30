"""Altitude hold: throttle stick = climb rate. Live state, settings, flight-test guide."""

import tkinter as tk
from tkinter import ttk

from ..widgets import LivePlot, Readouts
from .base import Panel

MODE = {1: "ENGAGED - stick = climb rate",
        2: "handed back - holding hover RPM until you move the throttle stick",
        -1: "switch flipped - engages in a steady hover (see console if it waits)",
        -2: "switch on but NOT armed for alt hold - flip it off and on to engage",
        0: "off - throttle stick sets RPM"}

GUIDE = (
    "Throttle stick 40-60 % = hold the height (it stops, then holds where it stopped). Above / below: climb / "
    "descend, 1.5 m/s at full stick. Ceiling 1.5 m (max): the climb slows to 0.8 m/s per m of room left "
    "(~0.5 m/s at 1.2 m) and stops there; descent slows the same way near the floor (at least 0.25 m/s).\n"
    "On the ground the rangefinder reads ~4-5 cm: below its 4 cm minimum range - normal.\n"
    "Engage: FLIP the switch (altSwCh, default CH6) off -> mid/high in a steady hover (climb < 0.3 m/s, "
    "0.3 m .. ceiling, RPM within 10 % of hover). Click = engaged. A switch already on at arming, or left on after "
    "a hand-back, does nothing - flip it off and on again.\n"
    "Hand-back: switch off, landed (below 10 cm, stick down 1 s), rangefinder lost / jumped (error beep). The "
    "rotor then HOLDS the hover RPM until you move the throttle stick 15 % (or past the hover point) - no jump. "
    "Stick < 5 % stops the motor at once. ARM switch = emergency stop; in alt hold throttle down = 'descend'.\n"
    "Long error beeps every 3 s = cyclic at its limit (CG / trim): land.\n"
    "Before the first flight: set 'Hover stick %' (Flight tab) to 50, so the stick hovers at centre in "
    "manual too - then every hand-back is smooth."
)


class AltHoldPanel(Panel):
    title = "Alt hold"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        self.params = {}
        left = ttk.Frame(self)
        left.pack(side="left", fill="y")

        st = ttk.LabelFrame(left, text="State", padding=6)
        st.pack(fill="x")
        self.values = Readouts(st, [
            ("ekh", "Height (m)", "{:.2f}"), ("ekvz", "Climb (m/s)", "{:+.2f}"),
            ("alh", "Held height (m)", "{:.2f}"), ("alvs", "Climb setpoint", "{:+.2f}"),
            ("ala", "Accel asked (m/s2)", "{:+.2f}"), ("rpm_abs", "Rotor RPM", "{:.0f}"),
            ("rpmtg", "Governor target", "{:.0f}"), ("alrpmi", "Learned hover RPM", "{:.0f}"),
            ("thr", "Throttle stick", "{:.0%}"), ("ekbz", "Accel offset (m/s2)", "{:+.2f}"),
        ], columns=2)
        self.values.pack(fill="x")
        self.mode_label = ttk.Label(st, text="", font=("Segoe UI", 10, "bold"))
        self.mode_label.pack(anchor="w", pady=(4, 0))

        box = ttk.LabelFrame(left, text="Settings (Apply = live, Save = keep)", padding=6)
        box.pack(fill="x", pady=(6, 0))
        self.vars = {}
        names = [("altMode", "On 0/1"), ("altSwCh", "Switch ch"), ("altVzMax", "Max climb m/s"),
                 ("altDeadzone", "Dead zone"), ("altKv", "Climb P"), ("altKi", "Climb I"),
                 ("altKh", "Height P"), ("altMaxHgt", "Ceiling m"), ("altMinHgt", "Min height m"),
                 ("govRamp", "Gov ramp rpm/s")]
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

        ttk.Label(left, text=GUIDE, wraplength=380, justify="left", font=("Segoe UI", 8)).pack(anchor="w", pady=(6, 0))

        self.plot = LivePlot(self, self.tel, [
            ("Height (m): EKF vs rangefinder vs held", [("ekh", "EKF"), ("fhgt", "rangefinder"), ("alh", "held")]),
            ("Climb rate (m/s)", [("ekvz", "EKF"), ("alvs", "setpoint")]),
            ("Rotor RPM", [("rpm_abs", "rotor"), ("rpmtg", "governor target"), ("alrpmi", "learned hover")]),
            ("Throttle stick", [("thr", "stick")]),
        ], window_s=15, height=8)
        self.plot.pack(side="left", fill="both", expand=True, padx=(8, 0))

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

    def on_line(self, kind, fields, raw):
        if kind == "P" and len(fields) >= 2:
            try:
                self.params[fields[0]] = float(fields[1])
            except ValueError:
                return
            if fields[0] in self.vars:
                self.vars[fields[0]].set(fields[1])

    def refresh(self):
        row = self.tel.latest
        if not row:
            return
        self.values.update_from(row)
        m = int(row.get("alm", 0))
        color = "#15803d" if m > 0 else ("#b45309" if m < 0 else "#6b7280")
        self.mode_label.configure(text="Alt hold: " + MODE.get(m, str(m)), foreground=color)
        self.plot.update_plot()
