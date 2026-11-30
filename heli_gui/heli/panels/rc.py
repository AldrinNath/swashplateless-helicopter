"""RC: channel bars, stick view, channel mapping and endpoint capture."""

import tkinter as tk
from tkinter import ttk

from ..widgets import BAD, GOOD, OFF, Lamp
from .base import Panel

ROLES = [("chRoll", "Roll"), ("chPitch", "Pitch"), ("chThr", "Throttle"),
         ("chYaw", "Yaw"), ("chArm", "Arm switch"), ("chMode", "Mode switch")]
CHANNELS = [f"CH{i}" for i in range(1, 9)]


class RcPanel(Panel):
    title = "RC"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        self.mapping = {"chRoll": 1, "chPitch": 2, "chThr": 3, "chYaw": 4, "chArm": 5, "chMode": 6}
        self.rc_min, self.rc_max = 1000.0, 2000.0
        self.capture = None

        left = ttk.Frame(self)
        left.pack(side="left", fill="both", expand=True)

        top = ttk.Frame(left)
        top.pack(fill="x")
        self.link_lamp = Lamp(top, "RC link")
        self.link_lamp.pack(side="left")
        self.arm_lamp = Lamp(top, "Arm switch")
        self.arm_lamp.pack(side="left", padx=12)
        self.mode_label = ttk.Label(top, text="Mode -")
        self.mode_label.pack(side="left", padx=12)

        self.bars = tk.Canvas(left, height=8 * 34 + 10, highlightthickness=0)
        self.bars.pack(fill="x", pady=6)

        sticks = ttk.Frame(left)
        sticks.pack()
        self.left_stick = tk.Canvas(sticks, width=150, height=150, bg="#f3f4f6", highlightthickness=1)
        self.left_stick.pack(side="left", padx=10)
        self.right_stick = tk.Canvas(sticks, width=150, height=150, bg="#f3f4f6", highlightthickness=1)
        self.right_stick.pack(side="left", padx=10)
        ttk.Label(left, text="Left: yaw / throttle      Right: roll / pitch   (mode 2)").pack()

        right = ttk.Frame(self)
        right.pack(side="left", fill="y", padx=(10, 0))

        mp = ttk.LabelFrame(right, text="Channel mapping", padding=6)
        mp.pack(fill="x")
        self.map_vars = {}
        for i, (key, label) in enumerate(ROLES):
            ttk.Label(mp, text=label).grid(row=i, column=0, sticky="w", pady=2)
            var = tk.StringVar(value=f"CH{self.mapping[key]}")
            ttk.Combobox(mp, textvariable=var, values=CHANNELS, width=6, state="readonly").grid(row=i, column=1, padx=4)
            self.map_vars[key] = var
        ttk.Button(mp, text="Apply mapping", command=self.apply_mapping).grid(row=len(ROLES), column=0, columnspan=2, pady=(6, 0))

        cal = ttk.LabelFrame(right, text="Stick endpoints", padding=6)
        cal.pack(fill="x", pady=(8, 0))
        self.cal_label = ttk.Label(cal, text="min 1000  max 2000", font=("Consolas", 9))
        self.cal_label.pack(anchor="w")
        self.cal_btn = ttk.Button(cal, text="Start capture", command=self.toggle_capture)
        self.cal_btn.pack(anchor="w", pady=4)
        ttk.Label(cal, text="Start, move both sticks to every corner,\nthen Stop: sets rcMin / rcMax.",
                  font=("Segoe UI", 8)).pack(anchor="w")

        hint = ttk.LabelFrame(right, text="FS-i6 / FS-iA10B setup", padding=6)
        hint.pack(fill="x", pady=(8, 0))
        ttk.Label(hint, justify="left", font=("Segoe UI", 8), text=(
            "System > RX setup > Output mode > PPM\n"
            "Functions > Aux. channels: CH5 = SwA, CH6 = SwC\n"
            "System > RX setup > Failsafe: throttle low,\n"
            "   CH5 (arm) OFF - then hold the buttons to store\n"
            "Wiring: PPM signal -> pin 14, + -> VIN, - -> GND\n"
            "Arming: switch must be seen OFF first, throttle low"
        )).pack(anchor="w")

    def apply_mapping(self):
        for key, var in self.map_vars.items():
            self.send(f"set {key} {int(var.get()[2:])}")

    def toggle_capture(self):
        if self.capture is None:
            self.capture = [9999.0, 0.0]
            self.cal_btn.configure(text="Stop capture")
        else:
            lo, hi = self.capture
            self.capture = None
            self.cal_btn.configure(text="Start capture")
            if hi - lo > 600:
                self.send(f"set rcMin {lo:.0f}")
                self.send(f"set rcMax {hi:.0f}")
            else:
                self.app.log("Endpoint capture: sticks did not move far enough - nothing changed")

    def on_line(self, kind, fields, raw):
        if kind == "P" and len(fields) >= 2:
            name = fields[0]
            try:
                value = float(fields[1])
            except ValueError:
                return
            if name in self.mapping:
                self.mapping[name] = int(value)
                self.map_vars[name].set(f"CH{int(value)}")
            elif name == "rcMin":
                self.rc_min = value
            elif name == "rcMax":
                self.rc_max = value
            self.cal_label.configure(text=f"min {self.rc_min:.0f}  max {self.rc_max:.0f}")

    def _norm(self, us):
        mid = (self.rc_min + self.rc_max) / 2
        half = (self.rc_max - self.rc_min) / 2
        return max(-1.0, min(1.0, (us - mid) / half)) if us > 0 else 0.0

    def _stick(self, canvas, x, y):
        canvas.delete("all")
        canvas.create_line(75, 5, 75, 145, fill="#d1d5db")
        canvas.create_line(5, 75, 145, 75, fill="#d1d5db")
        px, py = 75 + x * 65, 75 - y * 65
        canvas.create_oval(px - 8, py - 8, px + 8, py + 8, fill="#2563eb", outline="")

    def refresh(self):
        row = self.tel.latest
        if not row:
            return
        ok = bool(row.get("rcok"))
        self.link_lamp.set(GOOD if ok else BAD, f"RC link {'OK' if ok else 'LOST'}  {row.get('rcn', 0):.0f} ch  {row.get('rcfps', 0):.0f} fps")
        armed = bool(row.get("armsw"))
        self.arm_lamp.set(BAD if armed else OFF, f"Arm switch {'ON' if armed else 'off'}")
        self.mode_label.configure(text=f"Mode switch position {row.get('mode', 0):.0f}")

        ch = [row.get(f"ch{i}", 0) for i in range(1, 9)]
        if self.capture is not None:
            for v in ch[:4]:
                if v > 0:
                    self.capture[0] = min(self.capture[0], v)
                    self.capture[1] = max(self.capture[1], v)
            self.cal_label.configure(text=f"capturing {self.capture[0]:.0f} .. {self.capture[1]:.0f}")

        roles = {self.mapping[key]: label for key, label in ROLES}
        c = self.bars
        c.delete("all")
        width = max(c.winfo_width(), 400)
        x0, x1 = 120, width - 70
        for i, v in enumerate(ch):
            y = 6 + i * 34
            c.create_text(4, y + 12, anchor="w", text=f"CH{i + 1} {roles.get(i + 1, '')}", font=("Segoe UI", 9))
            c.create_rectangle(x0, y, x1, y + 24, outline="#9ca3af")
            frac = (v - 900) / 1200 if v > 0 else 0
            frac = max(0.0, min(1.0, frac))
            c.create_rectangle(x0, y, x0 + frac * (x1 - x0), y + 24, fill="#60a5fa" if v > 0 else OFF, outline="")
            mid = x0 + (1500 - 900) / 1200 * (x1 - x0)
            c.create_line(mid, y, mid, y + 24, fill="#374151", dash=(2, 2))
            c.create_text(x1 + 6, y + 12, anchor="w", text=f"{v:.0f} us" if v > 0 else "-", font=("Consolas", 9))

        def val(key):
            n = self.mapping[key]
            return ch[n - 1] if 1 <= n <= 8 else 0

        thr = (val("chThr") - self.rc_min) / (self.rc_max - self.rc_min) * 2 - 1 if val("chThr") > 0 else -1
        self._stick(self.left_stick, self._norm(val("chYaw")), max(-1, min(1, thr)))
        self._stick(self.right_stick, self._norm(val("chRoll")), self._norm(val("chPitch")))
