"""IMU: attitude display, orientation check, mounting, vibration and live plots."""

import tkinter as tk
from tkinter import ttk

from ..widgets import BAD, GOOD, OFF, WARN, Horizon, LivePlot, Readouts
from .base import Panel

ACAL_SIDES = ["+X up", "X down", "+Y up", "Y down", "Z up (flat)", "Z down (flipped)"]

ROTATIONS = ["0: X arrow to the nose", "1: X arrow to the right", "2: X arrow to the tail", "3: X arrow to the left"]

# Orientation wizard: (instruction, field, sign, threshold)
ORIENTATION_STEPS = [
    ("Hold level and still", None, 0, 0),
    ("Lower the RIGHT side (roll right)", "roll", +1, 15),
    ("Lower the LEFT side (roll left)", "roll", -1, 15),
    ("Raise the NOSE (pitch up)", "pitch", +1, 15),
    ("Lower the NOSE (pitch down)", "pitch", -1, 15),
    ("Turn the nose to the RIGHT (yaw right)", "r", +1, 40),
]


class ImuPanel(Panel):
    title = "IMU"

    def __init__(self, parent, app):
        super().__init__(parent, app)

        left = ttk.Frame(self)
        left.pack(side="left", fill="y")
        self.horizon = Horizon(left, size=240)
        self.horizon.pack()

        bar = ttk.Frame(left)
        bar.pack(fill="x", pady=6)
        ttk.Button(bar, text="Calibrate gyro", command=lambda: self.send("cal")).pack(side="left")
        ttk.Button(bar, text="Level", command=lambda: self.send("level")).pack(side="left", padx=4)
        ttk.Button(bar, text="Zero yaw", command=lambda: self.send("yawzero")).pack(side="left")

        self.values = Readouts(left, [
            ("p", "p (roll rate)", "{:+.1f}"), ("q", "q (pitch rate)", "{:+.1f}"), ("r", "r (yaw rate)", "{:+.1f}"),
            ("ax", "ax (g)", "{:+.3f}"), ("ay", "ay (g)", "{:+.3f}"), ("az", "az (g)", "{:+.3f}"),
            ("imuhz", "Sample rate", "{:.0f} Hz"), ("temp", "Temperature", "{:.1f} C"),
        ], columns=1)
        self.values.pack(fill="x")

        # ---- mounting
        mount = ttk.LabelFrame(left, text="Mounting (chip X arrow / upside down)", padding=6)
        mount.pack(fill="x", pady=(8, 0))
        self.rot_var = tk.StringVar(value=ROTATIONS[0])
        ttk.Combobox(mount, textvariable=self.rot_var, values=ROTATIONS, state="readonly", width=26).pack(fill="x")
        self.flip_var = tk.BooleanVar()
        ttk.Checkbutton(mount, text="Chip upside down", variable=self.flip_var).pack(anchor="w")
        ttk.Button(mount, text="Apply mounting", command=self.apply_mounting).pack(anchor="w", pady=(4, 0))

        mid = ttk.Frame(self)
        mid.pack(side="left", fill="y", padx=8)

        # ---- orientation wizard
        wiz = ttk.LabelFrame(mid, text="Orientation check", padding=6)
        wiz.pack(fill="x")
        self.step_lamps = []
        for i, (text, *_rest) in enumerate(ORIENTATION_STEPS):
            c = tk.Canvas(wiz, width=14, height=14, highlightthickness=0)
            dot = c.create_oval(2, 2, 12, 12, fill=OFF, outline="")
            c.grid(row=i, column=0, pady=2)
            ttk.Label(wiz, text=text).grid(row=i, column=1, sticky="w")
            self.step_lamps.append((c, dot))
        ttk.Button(wiz, text="Reset check", command=self.reset_wizard).grid(row=len(ORIENTATION_STEPS), column=1, sticky="w", pady=4)
        self.wiz_msg = ttk.Label(wiz, text="", wraplength=230, foreground="#b91c1c")
        self.wiz_msg.grid(row=len(ORIENTATION_STEPS) + 1, column=0, columnspan=2, sticky="w")
        self.wiz_done = [False] * len(ORIENTATION_STEPS)

        # ---- 6-side accelerometer calibration
        acal = ttk.LabelFrame(mid, text="Accelerometer calibration (6 sides)", padding=6)
        acal.pack(fill="x", pady=(8, 0))
        ttk.Label(acal, wraplength=230, justify="left", font=("Segoe UI", 8), text=(
            "Rest the IMU (or the helicopter) still on each side in turn and press Capture. "
            "The side is detected by itself; any order. Then Level on a flat surface and Save.")).grid(
            row=0, column=0, columnspan=4, sticky="w")
        self.acal_lamps = []
        for slot, name in enumerate(ACAL_SIDES):
            c = tk.Canvas(acal, width=14, height=14, highlightthickness=0)
            dot = c.create_oval(2, 2, 12, 12, fill=OFF, outline="")
            c.grid(row=1 + slot // 2, column=2 * (slot % 2), pady=1)
            ttk.Label(acal, text=name, font=("Segoe UI", 8)).grid(row=1 + slot // 2, column=2 * (slot % 2) + 1, sticky="w")
            self.acal_lamps.append((c, dot))
        bar2 = ttk.Frame(acal)
        bar2.grid(row=4, column=0, columnspan=4, sticky="w", pady=(4, 0))
        ttk.Button(bar2, text="Capture this side", command=lambda: self.send("acccal")).pack(side="left")
        ttk.Button(bar2, text="Restart", command=lambda: self.send("acccal reset")).pack(side="left", padx=4)
        ttk.Button(bar2, text="Save", command=lambda: self.send("save")).pack(side="left")
        ttk.Button(acal, text="Accel diagnostics (keep still 5 s)", command=self.run_diag).grid(
            row=7, column=0, columnspan=4, sticky="w", pady=(4, 0))
        self.diag_label = ttk.Label(acal, text="", font=("Consolas", 8), justify="left")
        self.diag_label.grid(row=8, column=0, columnspan=4, sticky="w")
        self.diag_lines = []
        self.acal_label = ttk.Label(acal, text="", font=("Consolas", 8), justify="left")
        self.acal_label.grid(row=5, column=0, columnspan=4, sticky="w")
        self.norm_label = ttk.Label(acal, text="", font=("Consolas", 9))
        self.norm_label.grid(row=6, column=0, columnspan=4, sticky="w")

        # ---- vibration
        vib = ttk.LabelFrame(mid, text="Vibration (accel RMS)", padding=6)
        vib.pack(fill="x", pady=(8, 0))
        self.vib_canvas = tk.Canvas(vib, width=230, height=90, highlightthickness=0)
        self.vib_canvas.pack()
        ttk.Label(vib, text="< 0.3 g good   0.3-1 g soft-mount   > 1 g fix balance",
                  font=("Segoe UI", 8)).pack(anchor="w")
        self.gate_label = ttk.Label(vib, text="")
        self.gate_label.pack(anchor="w")

        self.plot = LivePlot(self, self.tel, [
            ("Attitude (deg)", [("roll", "roll"), ("pitch", "pitch"), ("yaw", "yaw")]),
            ("Body rates (deg/s)", [("p", "p"), ("q", "q"), ("r", "r")]),
            ("Accel (g)", [("ax", "ax"), ("ay", "ay"), ("az", "az")]),
        ], window_s=10, height=5)
        self.plot.pack(side="left", fill="both", expand=True)

    def apply_mounting(self):
        rot = int(self.rot_var.get()[0])
        self.send(f"set imuRot {rot}")
        self.send(f"set imuFlip {1 if self.flip_var.get() else 0}")
        self.reset_wizard()

    def reset_wizard(self):
        self.wiz_done = [False] * len(ORIENTATION_STEPS)
        self.wiz_msg.configure(text="")
        for c, dot in self.step_lamps:
            c.itemconfigure(dot, fill=OFF)

    def run_diag(self):
        self.diag_lines = []
        self.diag_label.configure(text="running...")
        self.send("accdiag")

    def on_line(self, kind, fields, raw):
        if kind == "ADIAG" and len(fields) >= 8:
            self.diag_lines.append(f"+-{fields[0]:>2} g: |a| {float(fields[7]):.3f}  "
                                   f"({float(fields[4]):+.2f} {float(fields[5]):+.2f} {float(fields[6]):+.2f})")
            self.diag_label.configure(text="\n".join(self.diag_lines))
        elif kind == "ADIAG_CAL" and len(fields) >= 7:
            self.diag_lines.append(f"calibrated now: |a| {float(fields[6]):.3f}"
                                   + ("   (no calibration stored)" if all(float(v) == 0 for v in fields[:3]) else ""))
            self.diag_label.configure(text="\n".join(self.diag_lines))
        elif kind == "ACAL" and fields:
            try:
                mask = int(fields[0])
            except ValueError:
                return
            for slot, (c, dot) in enumerate(self.acal_lamps):
                c.itemconfigure(dot, fill=GOOD if mask & (1 << slot) else OFF)
            self.acal_label.configure(text=f"{bin(mask).count('1')} of 6 sides captured")
        elif kind == "ACAL_DONE" and len(fields) >= 6:
            off = ", ".join(f"{float(v):+.3f}" for v in fields[:3])
            gain = ", ".join(f"{float(v):.3f}" for v in fields[3:6])
            self.acal_label.configure(text=f"Done. offset (g) {off}\ngain {gain}\nNow Level, then Save.")
            for c, dot in self.acal_lamps:
                c.itemconfigure(dot, fill=OFF)
        elif kind == "P" and len(fields) >= 2:
            if fields[0] == "imuRot":
                idx = int(float(fields[1]))
                self.rot_var.set(ROTATIONS[max(0, min(3, idx))])
            elif fields[0] == "imuFlip":
                self.flip_var.set(float(fields[1]) > 0.5)

    def _wizard(self, row):
        for i, (text, field, sign, thr) in enumerate(ORIENTATION_STEPS):
            if self.wiz_done[i]:
                continue
            if field is None:
                ok = abs(row.get("roll", 99)) < 5 and abs(row.get("pitch", 99)) < 5 and abs(row.get("r", 99)) < 3
                if ok:
                    self.wiz_done[i] = True
                continue
            if row.get(field, 0) * sign > thr:
                self.wiz_done[i] = True
        for i, (c, dot) in enumerate(self.step_lamps):
            c.itemconfigure(dot, fill=GOOD if self.wiz_done[i] else OFF)
        if all(self.wiz_done):
            self.wiz_msg.configure(text="All directions correct.", foreground="#15803d")
        else:
            self.wiz_msg.configure(
                text="If a step lights the WRONG one (e.g. right-down lights 'left'), change the mounting "
                     "rotation / upside-down setting and Apply.", foreground="#6b7280")

    def refresh(self):
        row = self.tel.latest
        if not row:
            return
        self.horizon.draw(row.get("roll", 0), row.get("pitch", 0), row.get("yaw", 0))
        self.values.update_from(row)
        self._wizard(row)
        norm = (row.get("ax", 0) ** 2 + row.get("ay", 0) ** 2 + row.get("az", 0) ** 2) ** 0.5
        self.norm_label.configure(text=f"|a| now {norm:.3f} g  {'OK' if 0.97 < norm < 1.03 else '(should be 1.000 at rest)'}",
                                  foreground="#15803d" if 0.97 < norm < 1.03 else "#b45309")

        c = self.vib_canvas
        c.delete("all")
        for i, axis in enumerate(("x", "y", "z")):
            v = row.get("vib" + axis, 0)
            w = min(v / 2.0, 1.0) * 180
            color = GOOD if v < 0.3 else (WARN if v < 1.0 else BAD)
            y = 8 + i * 28
            c.create_text(4, y + 9, text=axis, anchor="w")
            c.create_rectangle(20, y, 200, y + 18, outline="#9ca3af")
            c.create_rectangle(20, y, 20 + w, y + 18, fill=color, outline="")
            c.create_text(205, y + 9, text=f"{v:.2f}", anchor="w", font=("Consolas", 8))
        sat = f"   clipped: accel {row.get('asat', 0):.0f}  gyro {row.get('gsat', 0):.0f}"
        self.gate_label.configure(text=("Accel used by the filter" if row.get("accok") else "Accel GATED (|a| far from 1 g)") + sat)
        self.plot.update_plot()
