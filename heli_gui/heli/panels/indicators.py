"""LED + buzzer: what every state looks/sounds like, preview and wiring tests."""

import time
import tkinter as tk
from tkinter import ttk

from ..telemetry import STATE_INFO, STATE_NAMES
from .base import Panel

COLOR_HEX = {"off": "#374151", "red": "#ef4444", "green": "#22c55e", "yellow": "#eab308", "blue": "#3b82f6",
             "magenta": "#d946ef", "cyan": "#06b6d4", "white": "#f9fafb"}

# Defaults (same as the firmware) until 'table' answers
DEFAULT_LED = {"BOOT": ("white", 0xFFFF), "CALIBRATING": ("blue", 0xAAAA), "FAULT": ("red", 0xFF00),
               "NO_RC": ("yellow", 0xFF00), "READY": ("green", 0xA000), "ARMED_RC": ("red", 0xFFFF),
               "ARMED_GUI": ("magenta", 0xFFFF), "FAILSAFE": ("red", 0xCCCC)}

BEEP_MEANING = {
    "boot": "power on", "selftest_ok": "self-test passed", "fault": "self-test failed (repeats every 10 s)",
    "cal_start": "gyro calibration started", "cal_done": "calibration done", "ready": "ready (disarmed)",
    "no_rc": "no RC at start", "arm": "ARMED - motors live", "disarm": "disarmed",
    "failsafe": "failsafe (repeats until disarmed)", "error": "command / arming refused",
    "rc_lost": "RC lost while disarmed", "rc_back": "RC signal back", "log_start": "SD log started",
    "log_stop": "SD log stopped", "click": "acknowledge",
}


class IndicatorsPanel(Panel):
    title = "LED & Buzzer"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        self.led = dict(DEFAULT_LED)
        self.beeps = {}

        left = ttk.Frame(self)
        left.pack(side="left", fill="both", expand=True)

        live = ttk.LabelFrame(left, text="Status LED now (mirrors the helicopter)", padding=6)
        live.pack(fill="x")
        self.mimic = tk.Canvas(live, width=60, height=60, highlightthickness=0)
        self.mimic_dot = self.mimic.create_oval(5, 5, 55, 55, fill="#374151", outline="#111827", width=2)
        self.mimic.pack(side="left")
        self.mimic_text = ttk.Label(live, text="-", font=("Segoe UI", 12, "bold"))
        self.mimic_text.pack(side="left", padx=10)

        self.table = ttk.LabelFrame(left, text="States (LED pattern: 16 steps of 100 ms)", padding=6)
        self.table.pack(fill="both", expand=True, pady=(8, 0))
        self._build_state_table()

        right = ttk.Frame(self)
        right.pack(side="left", fill="y", padx=(10, 0))

        test = ttk.LabelFrame(right, text="LED wiring test (2 s)", padding=6)
        test.pack(fill="x")
        for i, name in enumerate(["red", "green", "blue", "yellow", "cyan", "magenta", "white", "off"]):
            tk.Button(test, text=name, width=8, bg=COLOR_HEX[name], fg="black" if name in ("white", "yellow", "cyan") else "white",
                      command=lambda n=name: self.send(f"led {n} 2")).grid(row=i // 4, column=i % 4, padx=2, pady=2)
        ttk.Label(test, text="If the colours are inverted (on when they should be off),\nset ledInvert = 1 in Parameters.",
                  font=("Segoe UI", 8)).grid(row=2, column=0, columnspan=4, sticky="w")

        self.beep_box = ttk.LabelFrame(right, text="Beep patterns (click to play)", padding=6)
        self.beep_box.pack(fill="both", expand=True, pady=(8, 0))
        self._build_beeps()

        bz = ttk.LabelFrame(right, text="Buzzer", padding=6)
        bz.pack(fill="x", pady=(8, 0))
        self.hz_var = tk.StringVar(value="2500")
        ttk.Label(bz, text="Frequency (Hz)").grid(row=0, column=0)
        ttk.Entry(bz, textvariable=self.hz_var, width=7).grid(row=0, column=1, padx=4)
        ttk.Button(bz, text="Apply", command=lambda: self.send(f"set buzzerHz {self.hz_var.get()}")).grid(row=0, column=2)
        self.mute_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(bz, text="Mute (state beeps off)", variable=self.mute_var,
                        command=lambda: self.send(f"set buzzerOn {0 if self.mute_var.get() else 1}")).grid(row=1, column=0, columnspan=3, sticky="w")

    def _build_state_table(self):
        for w in self.table.winfo_children():
            w.destroy()
        self.strips = {}
        for r, name in enumerate(STATE_NAMES):
            color, bits = self.led.get(name, ("off", 0))
            ttk.Label(self.table, text=name, width=12, font=("Segoe UI", 9, "bold")).grid(row=r, column=0, sticky="w", pady=2)
            strip = tk.Canvas(self.table, width=16 * 12 + 2, height=16, highlightthickness=0)
            for k in range(16):
                on = (bits >> (15 - k)) & 1
                strip.create_rectangle(1 + k * 12, 2, 11 + k * 12, 14, fill=COLOR_HEX.get(color, "#888") if on else "#e5e7eb", outline="")
            strip.grid(row=r, column=1, padx=4)
            self.strips[name] = strip
            ttk.Label(self.table, text=STATE_INFO.get(name, ("", "", ""))[2], wraplength=300, font=("Segoe UI", 8)).grid(row=r, column=2, sticky="w")
            ttk.Button(self.table, text="Preview", width=8, command=lambda n=name: self.send(f"preview {n}")).grid(row=r, column=3, padx=4)

    def _build_beeps(self):
        for w in self.beep_box.winfo_children():
            w.destroy()
        names = list(self.beeps) or list(BEEP_MEANING)
        for r, name in enumerate(names):
            ttk.Button(self.beep_box, text=name, width=11, command=lambda n=name: self.send(f"beep {n}")).grid(row=r, column=0, pady=1, sticky="w")
            steps = self.beeps.get(name)
            if steps:
                c = tk.Canvas(self.beep_box, width=120, height=12, highlightthickness=0)
                x = 0
                total = max(sum(steps), 1)
                for k, ms in enumerate(steps):
                    w = ms / total * 118
                    if k % 2 == 0:
                        c.create_rectangle(x, 2, x + w, 10, fill="#f59e0b", outline="")
                    x += w
                c.grid(row=r, column=1, padx=4)
            ttk.Label(self.beep_box, text=BEEP_MEANING.get(name, ""), font=("Segoe UI", 8)).grid(row=r, column=2, sticky="w")

    def on_connect(self, connected):
        if connected:
            self.after(800, lambda: self.send("table"))

    def on_line(self, kind, fields, raw):
        if kind == "L" and len(fields) >= 3:
            try:
                self.led[fields[0]] = (fields[1], int(fields[2], 16))
            except ValueError:
                return
            if fields[0] == STATE_NAMES[-1]:
                self._build_state_table()
        elif kind == "B" and fields:
            try:
                self.beeps[fields[0]] = [int(x) for x in fields[1:]]
            except ValueError:
                return
            if fields[0] == "click":
                self._build_beeps()
        elif kind == "P" and len(fields) >= 2:
            if fields[0] == "buzzerHz":
                self.hz_var.set(fields[1])
            elif fields[0] == "buzzerOn":
                self.mute_var.set(float(fields[1]) < 0.5)

    def refresh(self):
        if not self.tel.latest:
            return
        name = self.tel.state_name()
        color, bits = self.led.get(name, ("off", 0))
        step = int(time.time() * 10) % 16
        on = (bits >> (15 - step)) & 1
        if self.tel.get("sdlog") and step == 15:
            fill = COLOR_HEX["cyan"]
        else:
            fill = COLOR_HEX.get(color, "#888") if on else COLOR_HEX["off"]
        self.mimic.itemconfigure(self.mimic_dot, fill=fill)
        self.mimic_text.configure(text=f"{name}  ({STATE_INFO.get(name, ('', '', ''))[1]})")
