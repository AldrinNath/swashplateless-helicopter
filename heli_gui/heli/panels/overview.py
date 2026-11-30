"""Overview: self-test results, health tiles, state explanation and a bring-up checklist."""

import tkinter as tk
from tkinter import ttk

from ..telemetry import STATE_INFO
from ..widgets import BAD, GOOD, OFF, WARN, Readouts
from .base import Panel

LEVEL_TAG = {"PASS": "pass", "WARN": "warn", "FAIL": "fail", "INFO": "info"}

CHECKLIST = [
    "LED: red, green and blue each lit during the self-test",
    "Buzzer heard (2500 Hz)",
    "IMU: roll + when the right side goes down, pitch + when the nose goes up",
    "IMU: yaw rate r + when the nose turns right",
    "RC: every stick moves its own channel in the right direction",
    "RC: arm switch and mode switch mapped (CH5 / CH6)",
    "Main ESC beeps on 'ESC beep main', tail ESC on 'ESC beep tail'",
    "Main rotor turns the right way, RPM reading is steady",
    "Tail rotor pushes the tail the right way (against the rotor torque)",
    "SD card passes the speed test, a log file can be started and stopped",
    "Transmitter failsafe set: throttle low, arm switch OFF",
]


class OverviewPanel(Panel):
    title = "Overview"

    def __init__(self, parent, app):
        super().__init__(parent, app)

        left = ttk.Frame(self)
        left.pack(side="left", fill="both", expand=True)
        right = ttk.Frame(self)
        right.pack(side="left", fill="y", padx=(8, 0))

        # ---- self-test
        box = ttk.LabelFrame(left, text="Self-test", padding=6)
        box.pack(fill="both", expand=True)
        bar = ttk.Frame(box)
        bar.pack(fill="x")
        ttk.Button(bar, text="Run self-test", command=lambda: self.run_test(False)).pack(side="left")
        ttk.Button(bar, text="Full (with SD speed)", command=lambda: self.run_test(True)).pack(side="left", padx=4)
        ttk.Button(bar, text="Calibrate gyro", command=lambda: self.send("cal")).pack(side="left", padx=4)
        ttk.Button(bar, text="Level (store trims)", command=lambda: self.send("level")).pack(side="left", padx=4)
        self.summary = ttk.Label(bar, text="", font=("Segoe UI", 10, "bold"))
        self.summary.pack(side="right")

        self.tree = ttk.Treeview(box, columns=("result", "detail"), show="tree headings", height=12)
        self.tree.heading("#0", text="Item")
        self.tree.heading("result", text="Result")
        self.tree.heading("detail", text="Detail")
        self.tree.column("#0", width=110, stretch=False)
        self.tree.column("result", width=60, stretch=False, anchor="center")
        self.tree.column("detail", width=520)
        self.tree.tag_configure("pass", background="#dcfce7")
        self.tree.tag_configure("warn", background="#fef9c3")
        self.tree.tag_configure("fail", background="#fee2e2")
        self.tree.tag_configure("info", background="#e0f2fe")
        self.tree.pack(fill="both", expand=True, pady=(6, 0))

        # ---- checklist
        chk = ttk.LabelFrame(left, text="Bring-up checklist (tick when verified)", padding=6)
        chk.pack(fill="x", pady=(8, 0))
        self.checks = []
        for i, text in enumerate(CHECKLIST):
            var = tk.BooleanVar()
            ttk.Checkbutton(chk, text=text, variable=var).grid(row=i // 2, column=i % 2, sticky="w", padx=4)
            self.checks.append(var)

        # ---- state explanation
        st = ttk.LabelFrame(right, text="Current state", padding=6)
        st.pack(fill="x")
        self.state_canvas = tk.Canvas(st, width=48, height=48, highlightthickness=0)
        self.state_dot = self.state_canvas.create_oval(4, 4, 44, 44, fill=OFF, outline="#374151")
        self.state_canvas.grid(row=0, column=0, rowspan=3, padx=(0, 8))
        self.state_name = ttk.Label(st, text="-", font=("Segoe UI", 14, "bold"))
        self.state_name.grid(row=0, column=1, sticky="w")
        self.state_led = ttk.Label(st, text="")
        self.state_led.grid(row=1, column=1, sticky="w")
        self.state_text = ttk.Label(st, text="", wraplength=260)
        self.state_text.grid(row=2, column=1, sticky="w")

        # ---- health tiles
        hl = ttk.LabelFrame(right, text="Health", padding=6)
        hl.pack(fill="x", pady=(8, 0))
        self.health = {}
        for i, (key, label) in enumerate([("imu", "IMU"), ("enc", "Encoder"), ("rc", "RC link"),
                                          ("sd", "SD log"), ("isr", "Motor ISR"), ("vib", "Vibration")]):
            lamp = tk.Canvas(hl, width=14, height=14, highlightthickness=0)
            dot = lamp.create_oval(2, 2, 12, 12, fill=OFF, outline="")
            lamp.grid(row=i, column=0, pady=2)
            ttk.Label(hl, text=label, width=10).grid(row=i, column=1, sticky="w")
            var = tk.StringVar(value="-")
            ttk.Label(hl, textvariable=var, font=("Consolas", 9)).grid(row=i, column=2, sticky="w")
            self.health[key] = (lamp, dot, var)

        self.values = Readouts(right, [
            ("roll", "Roll", "{:+.1f} deg"), ("pitch", "Pitch", "{:+.1f} deg"), ("yaw", "Yaw", "{:+.1f} deg"),
            ("rpm", "Main RPM", "{:.0f}"), ("mainc", "Main cmd", "{:.0f}"), ("tailc", "Tail cmd", "{:.0f}"),
            ("thr", "RC throttle", "{:.0%}"), ("temp", "IMU temp", "{:.1f} C"),
        ], columns=1)
        self.values.pack(fill="x", pady=(8, 0))

        self.items = {}

    def run_test(self, full):
        for iid in self.tree.get_children():
            self.tree.delete(iid)
        self.items.clear()
        self.summary.configure(text="running...")
        self.send("selftest full" if full else "selftest")

    def on_line(self, kind, fields, raw):
        if kind == "R_BEGIN":
            for iid in self.tree.get_children():
                self.tree.delete(iid)
            self.items.clear()
            self.summary.configure(text="running...")
        elif kind == "R" and len(fields) >= 3:
            item, level = fields[0], fields[1]
            detail = ",".join(fields[2:])
            tag = LEVEL_TAG.get(level, "info")
            if item in self.items:
                self.tree.item(self.items[item], values=(level, detail), tags=(tag,))
            else:
                self.items[item] = self.tree.insert("", "end", text=item, values=(level, detail), tags=(tag,))
        elif kind == "R_END":
            ok = fields and fields[0] == "OK"
            self.summary.configure(text="ALL CRITICAL CHECKS OK" if ok else "FAULT - see red rows",
                                   foreground="#15803d" if ok else "#b91c1c")

    def _lamp(self, key, color, text):
        lamp, dot, var = self.health[key]
        lamp.itemconfigure(dot, fill=color)
        var.set(text)

    def refresh(self):
        row = self.tel.latest
        if not row:
            return
        name = self.tel.state_name()
        color, led, text = STATE_INFO.get(name, (OFF, "", ""))
        self.state_canvas.itemconfigure(self.state_dot, fill=color)
        self.state_name.configure(text=name)
        self.state_led.configure(text=f"LED: {led}")
        self.state_text.configure(text=text)

        hz = row.get("imuhz", 0)
        self._lamp("imu", GOOD if 900 < hz < 1100 else (WARN if hz > 0 else BAD), f"{hz:.0f} Hz, accel {'used' if row.get('accok') else 'gated'}")
        errs = row.get("encerr", 0)
        self._lamp("enc", GOOD if errs == 0 else WARN, f"{errs:.0f} errors, {row.get('encjump', 0):.0f} jumps")
        if row.get("rcok"):
            self._lamp("rc", GOOD, f"{row.get('rcn', 0):.0f} ch, {row.get('rcfps', 0):.0f} fps")
        else:
            self._lamp("rc", WARN, "no signal")
        self._lamp("sd", GOOD if row.get("sdlog") else OFF, "logging" if row.get("sdlog") else "idle")
        isr = row.get("isrus", 0)
        self._lamp("isr", GOOD if isr < 120 else WARN, f"max {isr:.0f} us of 250")
        vib = max(row.get("vibx", 0), row.get("viby", 0), row.get("vibz", 0))
        self._lamp("vib", GOOD if vib < 0.3 else (WARN if vib < 1.0 else BAD), f"{vib:.2f} g rms")
        self.values.update_from(row)
