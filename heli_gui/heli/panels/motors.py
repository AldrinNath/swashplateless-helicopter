"""Motors: bench motor test (GUI-armed), ESC identification beeps, encoder and RPM."""

import tkinter as tk
from tkinter import messagebox, ttk

from ..widgets import Gauge, LivePlot, Readouts
from .base import Panel


class MotorChannel(ttk.LabelFrame):
    """Slider + entry + step buttons for one motor. Sends 'mt <name> <value>'."""

    def __init__(self, parent, panel, name, label, maximum):
        super().__init__(parent, text=label, padding=6)
        self.panel = panel
        self.name = name
        self.var = tk.IntVar(value=0)
        self.scale = ttk.Scale(self, from_=0, to=maximum, orient="horizontal", length=320,
                               command=lambda v: self.var.set(int(float(v))))
        self.scale.grid(row=0, column=0, columnspan=6, sticky="ew")
        self.scale.bind("<ButtonRelease-1>", lambda e: self.send())
        ttk.Entry(self, textvariable=self.var, width=7).grid(row=1, column=0, pady=4)
        ttk.Button(self, text="Set", width=5, command=self.send).grid(row=1, column=1)
        for i, step in enumerate((-50, -10, +10, +50)):
            ttk.Button(self, text=f"{step:+d}", width=4, command=lambda s=step: self.bump(s)).grid(row=1, column=2 + i)
        ttk.Button(self, text="Zero", command=self.zero).grid(row=2, column=0, columnspan=2, sticky="w")
        self.limit_label = ttk.Label(self, text=f"limit {maximum}", font=("Segoe UI", 8))
        self.limit_label.grid(row=2, column=2, columnspan=4, sticky="e")

    def set_limit(self, maximum):
        self.scale.configure(to=maximum)
        self.limit_label.configure(text=f"limit {maximum:.0f} (param {'mainMax' if self.name == 'main' else 'tailMax'})")

    def bump(self, step):
        self.var.set(max(0, self.var.get() + step))
        self.send()

    def zero(self):
        self.var.set(0)
        self.send()

    def send(self):
        try:
            value = int(self.var.get())
        except (tk.TclError, ValueError):
            return
        self.scale.set(value)
        self.panel.send(f"mt {self.name} {value}")


class MotorsPanel(Panel):
    title = "Motors"

    def __init__(self, parent, app):
        super().__init__(parent, app)

        left = ttk.Frame(self)
        left.pack(side="left", fill="y")

        arm = ttk.LabelFrame(left, text="Bench test", padding=6)
        arm.pack(fill="x")
        ttk.Button(arm, text="ARM (bench test)", command=self.arm).pack(side="left")
        ttk.Button(arm, text="Motors to zero", command=self.zero_all).pack(side="left", padx=6)
        ttk.Button(arm, text="DISARM", command=lambda: self.send("disarm")).pack(side="left")

        self.main = MotorChannel(left, self, "main", "Main motor (pin 9)  DShot 0 / 48..2047", 1000)
        self.main.pack(fill="x", pady=(8, 0))
        self.tail = MotorChannel(left, self, "tail", "Tail motor (pin 8)  DShot 0 / 48..2047", 500)
        self.tail.pack(fill="x", pady=(8, 0))

        esc = ttk.LabelFrame(left, text="ESC identification (motors stopped, disarmed)", padding=6)
        esc.pack(fill="x", pady=(8, 0))
        for i, (label, cmd) in enumerate([("Beep main ESC", "escbeep main 1"), ("Beep tail ESC", "escbeep tail 1"),
                                          ("Main tone 3", "escbeep main 3"), ("Tail tone 3", "escbeep tail 3")]):
            ttk.Button(esc, text=label, command=lambda c=cmd: self.send(c)).grid(row=i // 2, column=i % 2, padx=2, pady=2, sticky="ew")

        note = ttk.LabelFrame(left, text="Direction check", padding=6)
        note.pack(fill="x", pady=(8, 0))
        ttk.Label(note, justify="left", font=("Segoe UI", 8), wraplength=360, text=(
            "The body yaws opposite to the main rotor. Rotor CCW seen from above -> the body turns "
            "nose-right -> the tail rotor must push the tail to the RIGHT (blow air to the left). "
            "Rotor CW -> the opposite. With the main motor at low speed, check the IMU yaw rate r: "
            "adding tail throttle must drive r back toward zero. If it makes it worse, swap two tail "
            "motor wires (or reverse it in the ESC configurator).")).pack(anchor="w")

        right = ttk.Frame(self)
        right.pack(side="left", fill="both", expand=True, padx=(10, 0))
        top = ttk.Frame(right)
        top.pack(fill="x")
        self.gauge = Gauge(top, size=150, label="encoder angle")
        self.gauge.pack(side="left")
        self.values = Readouts(top, [
            ("rpm", "Main RPM", "{:.0f}"), ("mainc", "Main cmd", "{:.0f}"), ("tailc", "Tail cmd", "{:.0f}"),
            ("r", "Yaw rate r", "{:+.1f} deg/s"), ("encerr", "Encoder errors", "{:.0f}"), ("isrus", "ISR max", "{:.0f} us"),
        ], columns=1, big=True)
        self.values.pack(side="left", padx=10)
        self.enc_label = ttk.Label(top, text="", justify="left", font=("Consolas", 9))
        self.enc_label.pack(side="left", padx=10)
        ttk.Button(top, text="Check magnet", command=lambda: self.send("enc")).pack(side="left")

        self.plot = LivePlot(right, self.tel, [
            ("Main RPM", [("rpm", "rpm")]),
            ("DShot commands", [("mainc", "main"), ("tailc", "tail")]),
            ("Yaw rate r (deg/s)", [("r", "r")]),
        ], window_s=20, height=5)
        self.plot.pack(fill="both", expand=True)

    def arm(self):
        if not messagebox.askokcancel(
                "Arm for bench test",
                "Motors can spin after this.\n\n"
                "- Helicopter tied down / in the test stand\n"
                "- Nobody near the rotor disc or tail rotor\n"
                "- RC arm switch OFF (flipping it disarms)\n\n"
                "Esc or the STOP button stops everything."):
            return
        self.main.var.set(0)
        self.tail.var.set(0)
        self.send("arm")

    def zero_all(self):
        self.main.zero()
        self.tail.zero()

    def on_line(self, kind, fields, raw):
        if kind == "P" and len(fields) >= 2:
            try:
                value = float(fields[1])
            except ValueError:
                return
            if fields[0] == "mainMax":
                self.main.set_limit(value)
            elif fields[0] == "tailMax":
                self.tail.set_limit(value)
        elif kind == "ENC" and len(fields) >= 9:
            ok, agc, mag, lf, cof, magh, magl = fields[:7]
            verdict = "OK"
            if magh == "1":
                verdict = "magnet too STRONG / close"
            elif magl == "1":
                verdict = "magnet too WEAK / far"
            elif cof == "1":
                verdict = "CORDIC overflow"
            self.enc_label.configure(text=f"AGC {agc} (ideal ~128)\nMAG {mag}\n{verdict}")
        elif kind == "E" and fields and fields[0] == "STATE" and len(fields) >= 2:
            if fields[1] != "ARMED_GUI":
                self.main.var.set(0)
                self.main.scale.set(0)
                self.tail.var.set(0)
                self.tail.scale.set(0)

    def refresh(self):
        row = self.tel.latest
        if not row:
            return
        self.gauge.draw(row.get("enc", 0) * 360.0 / 16384.0, f"{row.get('rpm', 0):.0f} rpm")
        self.values.update_from(row)
        self.plot.update_plot()
