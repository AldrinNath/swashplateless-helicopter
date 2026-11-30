#!/usr/bin/env python3
"""
Rotor GUI - PC control panel for the swashplateless roll rig.

Talks to roll_closed_loop.ino on the Teensy 4.1 over USB serial (pyserial):

  - connect / disconnect, big STOP button (Esc key works anywhere)
  - motor base throttle, closed-loop on/off, roll target, phase0, flip, level
  - open-loop cyclic amplitude and its limit
  - PID gains and limits, software low-pass filters, MPU6050 DLPF
  - live plots (roll, target, amp, RPM) and CSV recording of the live stream
  - open-loop step test: run, plot, save as CSV, analyze with step_identify.py
  - console with every firmware message and a raw command line

Close the Arduino Serial Monitor / Plotter first - only one program can
use the port at a time.

Needs:  pip install pyserial matplotlib numpy
        (pip install scipy too, for the step analysis)
"""

import collections
import csv
import datetime
import queue
import re
import subprocess
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import numpy as np

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("This GUI needs pyserial:  pip install pyserial")

import matplotlib

matplotlib.use("TkAgg")

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure

BAUD = 115200                  # ignored by Teensy USB, required by pyserial
STREAM_HZ = 100                # firmware 'gui on' rate
MAX_HISTORY_S = 120            # live data kept in memory
TEENSY_VID = 0x16C0

DEFAULT_DATA_DIR = Path.home() / "Documents" / "rotor_data"

STEP_ANALYZER = Path(__file__).with_name("step_identify.py")

PARAM_KEYS = ["kp", "ki", "kd", "ilim", "amax", "omax", "phase0", "target",
              "acclpf", "anglpf", "ratelpf", "dlpf", "sign", "base", "motor", "ctrl", "maxthr",
              "agate", "gyrodead", "alpha", "arange", "grange", "clip"]

ACCEL_RANGES = ["2", "4", "8", "16"]
GYRO_RANGES = ["250", "500", "1000", "2000"]

# The first 17 fields are enough (older firmware has no agate / gyrodead)
PARAM_MIN_FIELDS = 17

IMU_DIAG_KEYS = ["samples", "i2c_errors", "gyro_sat", "accel_sat", "accel_gated",
                 "median_fixes", "gyro_bias", "gyro_dead"]

DLPF_CHOICES = ["1  (188 Hz)", "2  (98 Hz)", "3  (42 Hz)", "4  (20 Hz)", "5  (10 Hz)", "6  (5 Hz)"]

# Firmware replies that mean a step test did not start
STEP_REFUSALS = ("Start the motor first", "Rotor not up to speed",
                 "Step amp must", "Need pre", "IMU not ready")


# =====================================================================
# SERIAL LINK
# =====================================================================

class SerialLink:
    """Owns the port. A reader thread turns bytes into lines on a queue."""

    def __init__(self, port):

        self.ser = serial.Serial(port, BAUD, timeout=0.1, write_timeout=1.0)

        self.lines = queue.Queue()
        self.lock = threading.Lock()
        self.running = True

        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self):

        buffer = b""

        while self.running:

            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except (serial.SerialException, OSError) as e:
                self.lines.put(("error", str(e)))
                return

            if not data:
                continue

            buffer += data

            while b"\n" in buffer:

                raw, buffer = buffer.split(b"\n", 1)

                self.lines.put(("line", raw.decode(errors="replace").strip()))

    def send(self, command):

        with self.lock:
            self.ser.write((command + "\n").encode())

    def close(self):

        self.running = False

        self.thread.join(timeout=0.5)

        try:
            self.ser.close()
        except (serial.SerialException, OSError):
            pass


# =====================================================================
# GUI
# =====================================================================

class RotorGui(tk.Tk):

    def __init__(self):

        super().__init__()

        self.title("Swashplateless Rotor - Roll Rig Control")
        self.geometry("1480x920")
        self.minsize(1150, 720)

        style = ttk.Style(self)

        try:
            style.theme_use("clam")
        except tk.TclError:
            pass

        style.configure("Section.TLabelframe.Label", font=("Segoe UI", 10, "bold"))
        style.configure("Big.TButton", font=("Segoe UI", 10, "bold"), padding=6)

        self.link = None
        self.vars = {}
        self.max_throttle = 2047.0

        # Work finished in background threads, run on the Tk thread
        self.ui_tasks = queue.Queue()

        # Live data (firmware time base, seconds)
        history = MAX_HISTORY_S * STREAM_HZ

        self.t = collections.deque(maxlen=history)
        self.roll = collections.deque(maxlen=history)
        self.roll_raw = collections.deque(maxlen=history)
        self.target = collections.deque(maxlen=history)
        self.amp = collections.deque(maxlen=history)
        self.rpm = collections.deque(maxlen=history)
        self.rate = collections.deque(maxlen=history)

        self.last_sample = None
        self.last_data_time = 0.0
        self.paused = False

        self.accel_used = True
        self.gyro_dead_reported = False

        # Live recording
        self.rec_file = None
        self.rec_writer = None
        self.rec_t0 = None
        self.rec_rows = 0

        # Step test
        self.step_running = False
        self.step_collecting = False
        self.step_started = 0.0
        self.step_expected = 0.0
        self.step_meta = ""
        self.step_rows = []
        self.last_step_file = None

        self.data_dir = DEFAULT_DATA_DIR

        self._build_top_bar()

        body = ttk.Panedwindow(self, orient=tk.HORIZONTAL)
        body.pack(fill=tk.BOTH, expand=True, padx=6, pady=(0, 4))

        left = ttk.Frame(body, width=420)
        right = ttk.Frame(body)

        body.add(left, weight=0)
        body.add(right, weight=1)

        self._build_controls(left)
        self._build_right(right)
        self._build_status_bar()

        self.bind_all("<Escape>", lambda e: self.stop_motor())
        self.protocol("WM_DELETE_WINDOW", self.on_close)

        self.refresh_ports()

        self.after(20, self._poll_serial)
        self.after(100, self._refresh_live)
        self.after(100, self._update_step_progress)

    # -----------------------------------------------------------------
    # LAYOUT
    # -----------------------------------------------------------------

    def _build_top_bar(self):

        bar = ttk.Frame(self, padding=(6, 6))
        bar.pack(fill=tk.X)

        ttk.Label(bar, text="Port").pack(side=tk.LEFT)

        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(bar, textvariable=self.port_var, width=34, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=4)

        ttk.Button(bar, text="Refresh", command=self.refresh_ports).pack(side=tk.LEFT, padx=2)

        self.connect_button = ttk.Button(bar, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side=tk.LEFT, padx=6)

        self.conn_label = tk.Label(bar, text="  DISCONNECTED  ", bg="#777", fg="white",
                                   font=("Segoe UI", 9, "bold"))
        self.conn_label.pack(side=tk.LEFT, padx=6)

        # Live indicators
        indicators = ttk.Frame(bar)
        indicators.pack(side=tk.LEFT, padx=18)

        self.motor_label = tk.Label(indicators, text=" MOTOR OFF ", bg="#777", fg="white",
                                    font=("Segoe UI", 9, "bold"))
        self.motor_label.pack(side=tk.LEFT, padx=3)

        self.ctrl_label = tk.Label(indicators, text=" CONTROL OFF ", bg="#777", fg="white",
                                   font=("Segoe UI", 9, "bold"))
        self.ctrl_label.pack(side=tk.LEFT, padx=3)

        self.readout = ttk.Label(indicators, text="", font=("Consolas", 10))
        self.readout.pack(side=tk.LEFT, padx=10)

        stop = tk.Button(bar, text="STOP  (Esc)", command=self.stop_motor,
                         bg="#c62828", fg="white", activebackground="#8e0000",
                         activeforeground="white", font=("Segoe UI", 13, "bold"),
                         padx=26, pady=4, relief=tk.RAISED, bd=3)
        stop.pack(side=tk.RIGHT, padx=6)

    def _build_controls(self, parent):

        tabs = ttk.Notebook(parent)
        tabs.pack(fill=tk.BOTH, expand=True)

        run = ttk.Frame(tabs, padding=6)
        tuning = ttk.Frame(tabs, padding=6)
        step = ttk.Frame(tabs, padding=6)

        tabs.add(run, text="  Run  ")
        tabs.add(tuning, text="  Tuning  ")
        tabs.add(step, text="  Step test  ")

        self._build_run_tab(run)
        self._build_tuning_tab(tuning)
        self._build_step_tab(step)

    def _entry(self, parent, row, label, name, default, unit="", width=9, column=0):

        ttk.Label(parent, text=label).grid(row=row, column=column, sticky="w", padx=4, pady=3)

        var = self.vars.setdefault(name, tk.StringVar(value=str(default)))

        entry = ttk.Entry(parent, textvariable=var, width=width)
        entry.grid(row=row, column=column + 1, sticky="w", padx=4, pady=3)

        if unit:
            ttk.Label(parent, text=unit, foreground="#555").grid(row=row, column=column + 2,
                                                                  sticky="w")

        return entry

    def _build_run_tab(self, tab):

        # Motor
        motor = ttk.Labelframe(tab, text="Motor", style="Section.TLabelframe", padding=6)
        motor.pack(fill=tk.X, pady=4)

        entry = self._entry(motor, 0, "Base throttle", "base", 600, "48 - 2047")
        entry.bind("<Return>", lambda e: self.set_throttle())

        buttons = ttk.Frame(motor)
        buttons.grid(row=1, column=0, columnspan=3, sticky="w", pady=(4, 0))

        ttk.Button(buttons, text="Start / set throttle", style="Big.TButton",
                   command=self.set_throttle).pack(side=tk.LEFT, padx=3)
        ttk.Button(buttons, text="Stop motor", command=self.stop_motor).pack(side=tk.LEFT, padx=3)

        # Closed loop
        loop = ttk.Labelframe(tab, text="Closed-loop roll control", style="Section.TLabelframe",
                              padding=6)
        loop.pack(fill=tk.X, pady=4)

        row = ttk.Frame(loop)
        row.pack(fill=tk.X)

        ttk.Button(row, text="Control ON", style="Big.TButton",
                   command=lambda: self.send("ctrl on")).pack(side=tk.LEFT, padx=3)
        ttk.Button(row, text="Control OFF",
                   command=lambda: self.send("ctrl off")).pack(side=tk.LEFT, padx=3)

        target_row = ttk.Frame(loop)
        target_row.pack(fill=tk.X, pady=(8, 0))

        ttk.Label(target_row, text="Target roll").pack(side=tk.LEFT, padx=(3, 6))

        self.vars["target"] = tk.StringVar(value="0")

        target_entry = ttk.Entry(target_row, textvariable=self.vars["target"], width=7)
        target_entry.pack(side=tk.LEFT)
        target_entry.bind("<Return>", lambda e: self.set_target())

        ttk.Label(target_row, text="deg").pack(side=tk.LEFT, padx=3)
        ttk.Button(target_row, text="Set", command=self.set_target).pack(side=tk.LEFT, padx=6)

        self.target_scale = tk.Scale(loop, from_=-40, to=40, orient=tk.HORIZONTAL, resolution=0.5,
                                     length=360, showvalue=True, tickinterval=10)
        self.target_scale.pack(fill=tk.X, pady=(4, 0))
        self.target_scale.bind("<ButtonRelease-1>", lambda e: self._target_from_scale())

        quick = ttk.Frame(loop)
        quick.pack(fill=tk.X, pady=(2, 0))

        for value in (-30, -20, -10, -5, 0, 5, 10, 20, 30):
            ttk.Button(quick, text=f"{value:+d}" if value else "0", width=4,
                       command=lambda v=value: self.set_target(v)).pack(side=tk.LEFT, padx=1)

        # Rotor phase
        phase = ttk.Labelframe(tab, text="Rotor phase and sign", style="Section.TLabelframe",
                               padding=6)
        phase.pack(fill=tk.X, pady=4)

        entry = self._entry(phase, 0, "phase0", "phase0", 103, "deg")
        entry.bind("<Return>", lambda e: self.send_value("phase0", "phase0"))

        ttk.Button(phase, text="Set",
                   command=lambda: self.send_value("phase0", "phase0")).grid(row=0, column=3, padx=4)

        buttons = ttk.Frame(phase)
        buttons.grid(row=1, column=0, columnspan=4, sticky="w", pady=(4, 0))

        ttk.Button(buttons, text="Flip control sign",
                   command=lambda: self.send("flip")).pack(side=tk.LEFT, padx=3)
        ttk.Button(buttons, text="Level (motor off)",
                   command=lambda: self.send("level")).pack(side=tk.LEFT, padx=3)

        # Open loop
        open_loop = ttk.Labelframe(tab, text="Open-loop cyclic (control OFF)",
                                   style="Section.TLabelframe", padding=6)
        open_loop.pack(fill=tk.X, pady=4)

        entry = self._entry(open_loop, 0, "Amplitude", "open", 150, "+/-")
        entry.bind("<Return>", lambda e: self.send_value("open", "open"))

        ttk.Button(open_loop, text="Apply",
                   command=lambda: self.send_value("open", "open")).grid(row=0, column=3, padx=4)
        ttk.Button(open_loop, text="Amp 0",
                   command=lambda: self.send("open 0")).grid(row=0, column=4, padx=2)

        self._entry(open_loop, 1, "Open-loop limit", "omax", 800)

        ttk.Button(open_loop, text="Set",
                   command=lambda: self.send_value("omax", "omax")).grid(row=1, column=3, padx=4)

        # Info
        info = ttk.Frame(tab)
        info.pack(fill=tk.X, pady=8)

        ttk.Button(info, text="Read settings from Teensy",
                   command=lambda: self.send("params")).pack(side=tk.LEFT, padx=3)
        ttk.Button(info, text="Status",
                   command=lambda: self.send("status")).pack(side=tk.LEFT, padx=3)

    def _build_tuning_tab(self, tab):

        pid = ttk.Labelframe(tab, text="PID gains and limits", style="Section.TLabelframe",
                             padding=6)
        pid.pack(fill=tk.X, pady=4)

        # Same defaults as the firmware
        self._entry(pid, 0, "kp", "kp", 20, "amp per deg")
        self._entry(pid, 1, "ki", "ki", 100, "amp per deg*s")
        self._entry(pid, 2, "kd", "kd", 10, "amp per deg/s")
        self._entry(pid, 3, "Integral limit", "ilim", 800, "amp")
        self._entry(pid, 4, "Max amp (closed loop)", "amax", 800, "amp")

        self.clip_var = tk.BooleanVar(value=True)

        ttk.Checkbutton(pid, text="Allow clipping (amp up to Max amp; throttle peaks\n"
                                  "flattened at 48 / max throttle)",
                        variable=self.clip_var,
                        command=self.apply_clipping).grid(row=5, column=0, columnspan=3,
                                                          sticky="w", padx=4, pady=(4, 0))

        ttk.Button(pid, text="Apply gains", style="Big.TButton",
                   command=self.apply_gains).grid(row=6, column=0, columnspan=3, sticky="w",
                                                  pady=(6, 0), padx=4)

        filters = ttk.Labelframe(tab, text="Software low-pass filters (0 = off)",
                                 style="Section.TLabelframe", padding=6)
        filters.pack(fill=tk.X, pady=4)

        self._entry(filters, 0, "Accel (before atan2)", "acclpf", 5, "Hz")
        self._entry(filters, 1, "Roll angle", "anglpf", 10, "Hz")
        self._entry(filters, 2, "Roll rate (D term)", "ratelpf", 20, "Hz")

        ttk.Button(filters, text="Apply filters",
                   command=self.apply_filters).grid(row=3, column=0, columnspan=3, sticky="w",
                                                    pady=(6, 0), padx=4)

        dlpf = ttk.Labelframe(tab, text="MPU6050 hardware filter (DLPF)",
                              style="Section.TLabelframe", padding=6)
        dlpf.pack(fill=tk.X, pady=4)

        self.dlpf_var = tk.StringVar(value=DLPF_CHOICES[2])

        ttk.Combobox(dlpf, textvariable=self.dlpf_var, values=DLPF_CHOICES, width=14,
                     state="readonly").pack(side=tk.LEFT, padx=4)

        ttk.Button(dlpf, text="Apply", command=self.apply_dlpf).pack(side=tk.LEFT, padx=6)

        imu = ttk.Labelframe(tab, text="IMU", style="Section.TLabelframe", padding=6)
        imu.pack(fill=tk.X, pady=4)

        entry = self._entry(imu, 0, "Accel gate", "agate", 0.25, "+/- g of 1 g (0 = off)")
        entry.bind("<Return>", lambda e: self.send_value("agate", "agate", 0, 2))

        ttk.Button(imu, text="Set", command=lambda: self.send_value("agate", "agate", 0, 2)).grid(
            row=0, column=3, padx=4)

        entry = self._entry(imu, 1, "Gyro weight alpha", "alpha", 0.98, "0.995 at high RPM")
        entry.bind("<Return>", lambda e: self.send_value("alpha", "alpha", 0.9, 0.9999))

        ttk.Button(imu, text="Set",
                   command=lambda: self.send_value("alpha", "alpha", 0.9, 0.9999)).grid(
            row=1, column=3, padx=4)

        ttk.Label(imu, text="Accel range").grid(row=2, column=0, sticky="w", padx=4, pady=3)

        self.arange_var = tk.StringVar(value="2")

        ttk.Combobox(imu, textvariable=self.arange_var, values=ACCEL_RANGES, width=6,
                     state="readonly").grid(row=2, column=1, sticky="w", padx=4)

        ttk.Label(imu, text="g", foreground="#555").grid(row=2, column=2, sticky="w")

        ttk.Button(imu, text="Set", command=lambda: self.send(f"arange {self.arange_var.get()}")).grid(
            row=2, column=3, padx=4)

        ttk.Label(imu, text="Gyro range").grid(row=3, column=0, sticky="w", padx=4, pady=3)

        self.grange_var = tk.StringVar(value="250")

        ttk.Combobox(imu, textvariable=self.grange_var, values=GYRO_RANGES, width=6,
                     state="readonly").grid(row=3, column=1, sticky="w", padx=4)

        ttk.Label(imu, text="deg/s", foreground="#555").grid(row=3, column=2, sticky="w")

        ttk.Button(imu, text="Set", command=lambda: self.send(f"grange {self.grange_var.get()}")).grid(
            row=3, column=3, padx=4)

        buttons = ttk.Frame(imu)
        buttons.grid(row=4, column=0, columnspan=4, sticky="w", pady=(4, 0))

        ttk.Button(buttons, text="IMU diagnostics",
                   command=lambda: self.send("imudiag")).pack(side=tk.LEFT, padx=3)
        ttk.Button(buttons, text="Recalibrate gyro (motor off)",
                   command=lambda: self.send("gyrocal")).pack(side=tk.LEFT, padx=3)

        self.imu_label = ttk.Label(imu, text="Press 'IMU diagnostics' to read the counters",
                                   foreground="#444", justify=tk.LEFT)
        self.imu_label.grid(row=5, column=0, columnspan=4, sticky="w", padx=4, pady=(6, 0))

        ttk.Button(tab, text="Read settings from Teensy",
                   command=lambda: self.send("params")).pack(anchor="w", pady=8, padx=4)

        hint = ("Check first: the Rate plot must move when you tilt\n"
                "the rig (gyro working), otherwise kd does nothing.\n"
                "Tuning order:\n"
                "1. ki 0, small kp, raise kd until a push settles\n"
                "    without overshoot.\n"
                "2. Raise kp slowly, keep kd >= 0.3 x kp.\n"
                "3. Add ki last to remove the steady offset.\n"
                "Slow growing swing -> more kd / less kp.\n"
                "Fast buzz -> less kd, or lower ratelpf.")

        ttk.Label(tab, text=hint, foreground="#444", justify=tk.LEFT).pack(anchor="w", padx=4,
                                                                         pady=6)

    def _build_step_tab(self, tab):

        params = ttk.Labelframe(tab, text="Open-loop step", style="Section.TLabelframe",
                                padding=6)
        params.pack(fill=tk.X, pady=4)

        self._entry(params, 0, "Step amplitude", "step_amp", 150, "amp")
        self._entry(params, 1, "Hold", "step_hold", 3, "s")
        self._entry(params, 2, "Before step", "step_pre", 1, "s")
        self._entry(params, 3, "After step", "step_post", 3, "s")

        ttk.Button(params, text="Run step test", style="Big.TButton",
                   command=self.run_step).grid(row=4, column=0, columnspan=3, sticky="w",
                                               pady=(6, 2), padx=4)

        self.step_progress = ttk.Progressbar(params, length=330, mode="determinate", maximum=100)
        self.step_progress.grid(row=5, column=0, columnspan=3, sticky="w", padx=4, pady=2)

        self.step_status = ttk.Label(params, text="Idle", foreground="#444")
        self.step_status.grid(row=6, column=0, columnspan=3, sticky="w", padx=4)

        ttk.Label(params, text="Motor must be running at the base throttle. The test\n"
                               "switches the controller off. Keep roll within ~15 deg.",
                  foreground="#666", justify=tk.LEFT).grid(row=7, column=0, columnspan=3,
                                                           sticky="w", padx=4, pady=(6, 0))

        output = ttk.Labelframe(tab, text="Data", style="Section.TLabelframe", padding=6)
        output.pack(fill=tk.X, pady=4)

        self.dir_label = ttk.Label(output, text=str(self.data_dir), foreground="#333",
                                   wraplength=330)
        self.dir_label.grid(row=0, column=0, columnspan=2, sticky="w", padx=4)

        ttk.Button(output, text="Change folder...",
                   command=self.choose_data_dir).grid(row=1, column=0, sticky="w", padx=4, pady=3)

        self.autosave_var = tk.BooleanVar(value=True)

        ttk.Checkbutton(output, text="Auto-save each step as CSV",
                        variable=self.autosave_var).grid(row=2, column=0, columnspan=2,
                                                         sticky="w", padx=4)

        ttk.Button(output, text="Save step CSV as...",
                   command=self.save_step_as).grid(row=3, column=0, sticky="w", padx=4, pady=3)

        ttk.Button(output, text="Load step CSV...",
                   command=self.load_step_file).grid(row=3, column=1, sticky="w", padx=4, pady=3)

        ttk.Button(output, text="Analyze step (system ID + gains)", style="Big.TButton",
                   command=self.analyze_step).grid(row=4, column=0, columnspan=2, sticky="w",
                                                   padx=4, pady=(6, 3))

        self.step_file_label = ttk.Label(output, text="No step data yet", foreground="#555",
                                         wraplength=330)
        self.step_file_label.grid(row=5, column=0, columnspan=2, sticky="w", padx=4)

    def _build_right(self, parent):

        tabs = ttk.Notebook(parent)
        tabs.pack(fill=tk.BOTH, expand=True)

        live = ttk.Frame(tabs)
        step = ttk.Frame(tabs)
        console = ttk.Frame(tabs)

        tabs.add(live, text="  Live  ")
        tabs.add(step, text="  Step result  ")
        tabs.add(console, text="  Console  ")

        self.right_tabs = tabs
        self.step_tab = step

        self._build_live(live)
        self._build_step_plot(step)
        self._build_console(console)

    def _build_live(self, parent):

        bar = ttk.Frame(parent, padding=(4, 4))
        bar.pack(fill=tk.X)

        self.show = {}

        for key, label in (("roll", "Roll"), ("roll_raw", "Roll raw"), ("target", "Target"),
                           ("rate", "Rate"), ("amp", "Amp"), ("rpm", "RPM")):

            self.show[key] = tk.BooleanVar(value=key != "roll_raw")

            ttk.Checkbutton(bar, text=label, variable=self.show[key]).pack(side=tk.LEFT, padx=3)

        ttk.Label(bar, text="   Window").pack(side=tk.LEFT)

        self.window_var = tk.StringVar(value="10")

        ttk.Spinbox(bar, from_=2, to=MAX_HISTORY_S, increment=1, width=5,
                    textvariable=self.window_var).pack(side=tk.LEFT, padx=2)

        ttk.Label(bar, text="s").pack(side=tk.LEFT)

        self.pause_button = ttk.Button(bar, text="Pause", command=self.toggle_pause)
        self.pause_button.pack(side=tk.LEFT, padx=8)

        ttk.Button(bar, text="Clear", command=self.clear_live).pack(side=tk.LEFT, padx=2)

        self.record_button = tk.Button(bar, text="  Record CSV  ", command=self.toggle_record,
                                       bg="#2e7d32", fg="white", activebackground="#1b5e20",
                                       activeforeground="white", font=("Segoe UI", 9, "bold"))
        self.record_button.pack(side=tk.LEFT, padx=10)

        self.record_label = ttk.Label(bar, text="", foreground="#b71c1c")
        self.record_label.pack(side=tk.LEFT)

        fig = Figure(figsize=(8, 7), dpi=100)
        fig.subplots_adjust(left=0.08, right=0.98, top=0.97, bottom=0.07, hspace=0.3)

        self.ax_roll = fig.add_subplot(4, 1, 1)
        self.ax_rate = fig.add_subplot(4, 1, 2, sharex=self.ax_roll)
        self.ax_amp = fig.add_subplot(4, 1, 3, sharex=self.ax_roll)
        self.ax_rpm = fig.add_subplot(4, 1, 4, sharex=self.ax_roll)

        self.lines = {
            "roll": self.ax_roll.plot([], [], label="roll", color="#1565c0", lw=1.4)[0],
            "roll_raw": self.ax_roll.plot([], [], label="roll raw", color="#90caf9", lw=0.8)[0],
            "target": self.ax_roll.plot([], [], label="target", color="#e65100", lw=1.4,
                                        ls="--")[0],
            "rate": self.ax_rate.plot([], [], label="gyro rate", color="#00838f", lw=1.0)[0],
            "amp": self.ax_amp.plot([], [], label="amp", color="#2e7d32", lw=1.2)[0],
            "rpm": self.ax_rpm.plot([], [], label="RPM", color="#6a1b9a", lw=1.2)[0],
        }

        self.live_axes = (self.ax_roll, self.ax_rate, self.ax_amp, self.ax_rpm)

        self.ax_roll.set_ylabel("roll [deg]")
        self.ax_rate.set_ylabel("rate [deg/s]")
        self.ax_amp.set_ylabel("cyclic amp")
        self.ax_rpm.set_ylabel("RPM")
        self.ax_rpm.set_xlabel("time [s]  (0 = now)")

        self.ax_roll.legend(loc="upper left", fontsize=8)

        for ax in self.live_axes:
            ax.grid(alpha=0.3)

        self.live_canvas = FigureCanvasTkAgg(fig, master=parent)
        self.live_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _build_step_plot(self, parent):

        fig = Figure(figsize=(8, 6), dpi=100)
        fig.subplots_adjust(left=0.08, right=0.98, top=0.95, bottom=0.08, hspace=0.3)

        self.step_axes = [fig.add_subplot(3, 1, i + 1) for i in range(3)]

        for ax in self.step_axes[1:]:
            ax.sharex(self.step_axes[0])

        self.step_axes[0].set_title("No step recorded yet")

        self.step_canvas = FigureCanvasTkAgg(fig, master=parent)

        toolbar = NavigationToolbar2Tk(self.step_canvas, parent, pack_toolbar=False)
        toolbar.update()
        toolbar.pack(side=tk.TOP, fill=tk.X)

        self.step_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _build_console(self, parent):

        frame = ttk.Frame(parent)
        frame.pack(fill=tk.BOTH, expand=True)

        self.console = tk.Text(frame, wrap=tk.NONE, font=("Consolas", 9), bg="#111",
                               fg="#ddd", insertbackground="white")

        scroll = ttk.Scrollbar(frame, command=self.console.yview)
        self.console.configure(yscrollcommand=scroll.set)

        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        self.console.pack(fill=tk.BOTH, expand=True)

        self.console.tag_configure("sent", foreground="#80d8ff")
        self.console.tag_configure("alarm", foreground="#ff5252", font=("Consolas", 9, "bold"))
        self.console.tag_configure("info", foreground="#b9f6ca")

        bar = ttk.Frame(parent, padding=4)
        bar.pack(fill=tk.X)

        ttk.Label(bar, text="Command").pack(side=tk.LEFT)

        self.command_var = tk.StringVar()

        entry = ttk.Entry(bar, textvariable=self.command_var, width=50)
        entry.pack(side=tk.LEFT, padx=4)
        entry.bind("<Return>", lambda e: self.send_raw())

        ttk.Button(bar, text="Send", command=self.send_raw).pack(side=tk.LEFT, padx=2)
        ttk.Button(bar, text="help", command=lambda: self.send("help")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bar, text="Clear", command=lambda: self.console.delete("1.0", tk.END)).pack(
            side=tk.LEFT, padx=2)

        self.show_data_var = tk.BooleanVar(value=False)

        ttk.Checkbutton(bar, text="Show data lines",
                        variable=self.show_data_var).pack(side=tk.LEFT, padx=10)

    def _build_status_bar(self):

        self.status = tk.Label(self, text="Not connected", anchor="w", bg="#eceff1",
                               font=("Segoe UI", 9), padx=8)
        self.status.pack(fill=tk.X, side=tk.BOTTOM)

    # -----------------------------------------------------------------
    # CONNECTION
    # -----------------------------------------------------------------

    def refresh_ports(self):

        ports = serial.tools.list_ports.comports()

        items = [f"{p.device} - {p.description}" for p in ports]

        self.port_combo["values"] = items

        teensy = [f"{p.device} - {p.description}" for p in ports
                  if p.vid == TEENSY_VID or "teensy" in (p.description or "").lower()]

        if teensy:
            self.port_var.set(teensy[0])
        elif items and not self.port_var.get():
            self.port_var.set(items[0])

        self.set_status(f"{len(items)} serial port(s) found"
                        + (", Teensy detected" if teensy else ""))

    def toggle_connection(self):

        if self.link:
            self.disconnect()
            return

        port = self.port_var.get().split(" - ")[0].strip()

        if not port:
            messagebox.showwarning("No port", "Select a serial port first.")
            return

        try:
            self.link = SerialLink(port)
        except (serial.SerialException, OSError) as e:
            messagebox.showerror("Cannot open port",
                                 f"{e}\n\nClose the Arduino Serial Monitor / Plotter and "
                                 "any other program using the port, then try again.")
            self.link = None
            return

        self.connect_button.configure(text="Disconnect")
        self.conn_label.configure(text=f"  CONNECTED {port}  ", bg="#2e7d32")

        self.log(f"Connected to {port}", "info")
        self.set_status(f"Connected to {port}")

        # Start the data stream and read the current settings
        self.after(300, lambda: self.send("gui on", log=False))
        self.after(500, lambda: self.send("params"))

    def disconnect(self, reason=None):

        if self.link:

            try:
                self.link.send("gui off")
            except (serial.SerialException, OSError):
                pass

            self.link.close()

        self.link = None

        self.connect_button.configure(text="Connect")
        self.conn_label.configure(text="  DISCONNECTED  ", bg="#777")

        self.motor_label.configure(text=" MOTOR ? ", bg="#777")
        self.ctrl_label.configure(text=" CONTROL ? ", bg="#777")

        self.step_running = False
        self.step_collecting = False

        message = f"Disconnected: {reason}" if reason else "Disconnected"

        self.log(message, "alarm" if reason else "info")
        self.set_status(message, error=bool(reason))

    def send(self, command, log=True):

        if not self.link:
            self.set_status("Not connected", error=True)
            return False

        try:
            self.link.send(command)
        except (serial.SerialException, OSError) as e:
            self.disconnect(str(e))
            return False

        if log:
            self.log(f">> {command}", "sent")

        return True

    def send_raw(self):

        command = self.command_var.get().strip()

        if command:
            self.send(command)
            self.command_var.set("")

    # -----------------------------------------------------------------
    # SERIAL INPUT
    # -----------------------------------------------------------------

    def _poll_serial(self):

        while True:

            try:
                task = self.ui_tasks.get_nowait()
            except queue.Empty:
                break

            task()

        if self.link:

            for _ in range(5000):

                try:
                    kind, payload = self.link.lines.get_nowait()
                except queue.Empty:
                    break

                if kind == "error":
                    self.disconnect(payload)
                    break

                self._handle_line(payload)

        self.after(20, self._poll_serial)

    def _handle_line(self, line):

        if not line:
            return

        if line.startswith("D,"):
            self._handle_data(line)
            return

        if self.step_collecting:

            if line.startswith("STEP_END"):
                self._finish_step()
                return

            if line.startswith("t_s"):
                return

            parts = line.split(",")

            if len(parts) == 5:

                try:
                    self.step_rows.append([float(p) for p in parts])
                    return
                except ValueError:
                    pass

        if line.startswith("STEP_BEGIN"):

            self.step_collecting = True
            self.step_meta = line
            self.step_rows = []

            self.step_status.configure(text="Receiving data ...")
            self.log(line, "info")
            return

        if line.startswith("STEP_ABORTED"):

            self.step_running = False
            self.step_collecting = False

            self.step_status.configure(text=line)
            self.log(line, "alarm")
            self.set_status(f"Step test {line.lower()}", error=True)
            return

        if line.startswith("P,"):
            self._apply_params(line)
            return

        if line.startswith("I,"):
            self._apply_imu_diag(line)
            return

        if self.step_running and not self.step_collecting and any(r in line for r in STEP_REFUSALS):

            self.step_running = False

            self.step_status.configure(text=f"Not started: {line}")
            self.set_status(f"Step test not started: {line}", error=True)

        if "***" in line:
            self.log(line, "alarm")
            self.set_status(line.strip("* "), error=True)
            return

        self.log(line)

    def _handle_data(self, line):

        parts = line.split(",")

        # D,ms,roll,rollRaw,target,amp,rpm,rate,motor,ctrl[,accelUsed]
        if len(parts) not in (10, 11):
            return

        try:
            t = float(parts[1]) / 1000.0
            roll, roll_raw, target, amp, rpm, rate = (float(p) for p in parts[2:8])
            motor, ctrl = int(parts[8]), int(parts[9])
            accel_used = int(parts[10]) if len(parts) == 11 else 1
        except ValueError:
            return

        self.accel_used = bool(accel_used)

        # Firmware restarted (time went backwards): start a fresh plot
        if self.t and t < self.t[-1] - 1.0:
            self.clear_live()

        self.t.append(t)
        self.roll.append(roll)
        self.roll_raw.append(roll_raw)
        self.target.append(target)
        self.amp.append(amp)
        self.rpm.append(rpm)
        self.rate.append(rate)

        self.last_sample = (roll, target, amp, rpm, motor, ctrl)
        self.last_data_time = time.monotonic()

        if self.rec_writer:

            if self.rec_t0 is None:
                self.rec_t0 = t

            self.rec_writer.writerow([f"{t - self.rec_t0:.3f}", roll, roll_raw, target, amp,
                                      rpm, rate, motor, ctrl, accel_used])
            self.rec_rows += 1

        if self.show_data_var.get():
            self.log(line)

    def _apply_params(self, line):

        values = line.split(",")[1:]

        if len(values) < PARAM_MIN_FIELDS:
            return

        p = dict(zip(PARAM_KEYS, values))

        if "agate" in p:
            self.vars["agate"].set(self._tidy(p["agate"]))

        if "alpha" in p:
            self.vars["alpha"].set(self._tidy(p["alpha"]))

        if p.get("arange", "").strip() in ACCEL_RANGES:
            self.arange_var.set(p["arange"].strip())

        if p.get("grange", "").strip() in GYRO_RANGES:
            self.grange_var.set(p["grange"].strip())

        if "clip" in p:
            self.clip_var.set(p["clip"].strip() == "1")

        if p.get("gyrodead", "0").strip() == "1" and not self.gyro_dead_reported:

            self.gyro_dead_reported = True

            messagebox.showwarning("Gyro problem",
                                   "The firmware reports that gyro X reads a constant value.\n\n"
                                   "The D term and the gyro part of the roll estimate will not "
                                   "work. Check the MPU6050 wiring/module.")

        for key in ("kp", "ki", "kd", "ilim", "amax", "omax", "phase0",
                    "acclpf", "anglpf", "ratelpf"):
            self.vars[key].set(self._tidy(p[key]))

        self.vars["target"].set(self._tidy(p["target"]))
        self.target_scale.set(float(p["target"]))

        if float(p["base"]) > 0:
            self.vars["base"].set(self._tidy(p["base"]))

        dlpf = int(float(p["dlpf"]))

        if 1 <= dlpf <= 6:
            self.dlpf_var.set(DLPF_CHOICES[dlpf - 1])

        self.max_throttle = float(p["maxthr"])

        sign = "+1" if float(p["sign"]) > 0 else "-1"

        self.log(f"Settings read from Teensy (control sign {sign})", "info")
        self.set_status("Settings read from Teensy")

    def _apply_imu_diag(self, line):

        values = line.split(",")[1:]

        if len(values) < len(IMU_DIAG_KEYS):
            return

        d = dict(zip(IMU_DIAG_KEYS, values))

        samples = max(int(d["samples"]), 1)

        def pct(key):
            return 100.0 * int(d[key]) / samples

        text = (f"{samples} samples since last check\n"
                f"I2C errors {d['i2c_errors']}   median fixes {d['median_fixes']}\n"
                f"gyro saturated {d['gyro_sat']} ({pct('gyro_sat'):.1f}%)   "
                f"accel saturated {d['accel_sat']} ({pct('accel_sat'):.1f}%)\n"
                f"accel gated {d['accel_gated']} ({pct('accel_gated'):.1f}%)   "
                f"gyro bias {float(d['gyro_bias']):.3f} deg/s")

        if d["gyro_dead"].strip() == "1":
            text += "\nGYRO READS A CONSTANT - CHECK THE MPU6050"

        # Saturation means the +/-250 dps / +/-2 g ranges are too small for the vibration
        warn = pct("gyro_sat") > 0.5 or pct("accel_sat") > 0.5 or d["gyro_dead"].strip() == "1"

        self.imu_label.configure(text=text, foreground="#b71c1c" if warn else "#1b5e20")

    @staticmethod
    def _tidy(text):

        value = float(text)

        return f"{value:g}"

    # -----------------------------------------------------------------
    # COMMANDS
    # -----------------------------------------------------------------

    def _number(self, name, low=None, high=None, label=None):

        label = label or name

        try:
            value = float(self.vars[name].get())
        except ValueError:
            self.set_status(f"{label}: not a number", error=True)
            return None

        if (low is not None and value < low) or (high is not None and value > high):
            self.set_status(f"{label} must be between {low:g} and {high:g}", error=True)
            return None

        return value

    def send_value(self, command, name, low=None, high=None):

        value = self._number(name, low, high)

        if value is not None:
            self.send(f"{command} {value:g}")

    def stop_motor(self):

        if self.send("stop"):
            self.set_status("STOP sent", error=True)

    def set_throttle(self):

        value = self._number("base", 48, self.max_throttle, "Base throttle")

        if value is not None:
            self.send(f"throttle {value:g}")

    def set_target(self, value=None):

        if value is None:

            value = self._number("target", -40, 40, "Target")

            if value is None:
                return

        self.vars["target"].set(f"{value:g}")
        self.target_scale.set(value)

        self.send(f"target {value:g}")

    def _target_from_scale(self):
        self.set_target(float(self.target_scale.get()))

    def apply_gains(self):

        values = {}

        for name in ("kp", "ki", "kd", "ilim", "amax"):

            value = self._number(name, 0, None)

            if value is None:
                return

            values[name] = value

        for name, value in values.items():
            self.send(f"{name} {value:g}")

        self.set_status("Gains applied")

    def apply_clipping(self):

        self.send("clip on" if self.clip_var.get() else "clip off")

    def apply_filters(self):

        values = {}

        for name in ("acclpf", "anglpf", "ratelpf"):

            value = self._number(name, 0, 450)

            if value is None:
                return

            values[name] = value

        for name, value in values.items():
            self.send(f"{name} {value:g}")

        self.set_status("Filters applied")

    def apply_dlpf(self):

        setting = self.dlpf_var.get().split()[0]

        self.send(f"dlpf {setting}")

    # -----------------------------------------------------------------
    # LIVE PLOT AND RECORDING
    # -----------------------------------------------------------------

    def _refresh_live(self):

        try:
            self._draw_live()
            self._update_indicators()
        finally:
            self.after(100, self._refresh_live)

    def _draw_live(self):

        if self.paused or not self.t:
            return

        try:
            window = max(1.0, float(self.window_var.get()))
        except ValueError:
            window = 10.0

        t = np.fromiter(self.t, dtype=float)

        now = t[-1]

        start = np.searchsorted(t, now - window)

        x = t[start:] - now

        series = {
            "roll": self.roll, "roll_raw": self.roll_raw, "target": self.target,
            "rate": self.rate, "amp": self.amp, "rpm": self.rpm,
        }

        for key, line in self.lines.items():

            data = np.fromiter(series[key], dtype=float)[start:]

            line.set_data(x, data)
            line.set_visible(self.show[key].get())

        for ax in self.live_axes:
            ax.relim(visible_only=True)
            ax.autoscale_view(scalex=False)

        self.ax_roll.set_xlim(-window, 0)

        self.live_canvas.draw_idle()

    def _update_indicators(self):

        if not self.link:
            self.readout.configure(text="")
            return

        if time.monotonic() - self.last_data_time > 1.0:

            self.readout.configure(text="no data stream (old firmware? type 'gui on')")
            return

        roll, target, amp, rpm, motor, ctrl = self.last_sample

        self.motor_label.configure(text=" MOTOR ON " if motor else " MOTOR OFF ",
                                   bg="#2e7d32" if motor else "#777")
        self.ctrl_label.configure(text=" CONTROL ON " if ctrl else " CONTROL OFF ",
                                  bg="#1565c0" if ctrl else "#777")

        rate = self.rate[-1] if self.rate else 0.0

        text = (f"roll {roll:+6.1f}   target {target:+5.1f}   rate {rate:+6.1f}   "
                f"amp {amp:+5.0f}   {rpm:5.0f} RPM")

        # A working gyro is never exactly constant for 2 s
        recent = list(self.rate)[-2 * STREAM_HZ:]

        if len(recent) == 2 * STREAM_HZ and max(recent) == min(recent):
            text += "   GYRO FLAT?"

        if not self.accel_used:
            text += "   accel gated"

        self.readout.configure(text=text)

        if self.rec_writer:
            self.record_label.configure(text=f"recording ... {self.rec_rows} rows")

    def toggle_pause(self):

        self.paused = not self.paused

        self.pause_button.configure(text="Resume" if self.paused else "Pause")

    def clear_live(self):

        for d in (self.t, self.roll, self.roll_raw, self.target, self.amp, self.rpm, self.rate):
            d.clear()

    def toggle_record(self):

        if self.rec_file:

            self.rec_file.close()

            name = Path(self.rec_file.name).name

            self.rec_file = None
            self.rec_writer = None

            self.record_button.configure(text="  Record CSV  ", bg="#2e7d32")
            self.record_label.configure(text=f"saved {name} ({self.rec_rows} rows)")
            self.set_status(f"Recording saved: {name}")
            return

        self.data_dir.mkdir(parents=True, exist_ok=True)

        default = datetime.datetime.now().strftime("live_%Y%m%d_%H%M%S.csv")

        path = filedialog.asksaveasfilename(initialdir=self.data_dir, initialfile=default,
                                            defaultextension=".csv",
                                            filetypes=[("CSV files", "*.csv")])

        if not path:
            return

        self.rec_file = open(path, "w", newline="", encoding="utf-8")
        self.rec_writer = csv.writer(self.rec_file)

        self.rec_writer.writerow(["t_s", "roll_deg", "roll_raw_deg", "target_deg", "amp",
                                  "rpm", "rate_dps", "motor_on", "control_on", "accel_used"])

        self.rec_t0 = None
        self.rec_rows = 0

        self.record_button.configure(text="  Stop recording  ", bg="#c62828")
        self.set_status(f"Recording to {path}")

    # -----------------------------------------------------------------
    # STEP TEST
    # -----------------------------------------------------------------

    def run_step(self):

        if not self.link:
            self.set_status("Not connected", error=True)
            return

        if self.step_running:
            self.set_status("A step test is already running", error=True)
            return

        amp = self._number("step_amp", -1800, 1800, "Step amplitude")
        hold = self._number("step_hold", 0.5, 15, "Hold")
        pre = self._number("step_pre", 0.2, 5, "Before step")
        post = self._number("step_post", 0.5, 15, "After step")

        if None in (amp, hold, pre, post):
            return

        if self.last_sample and not self.last_sample[4]:

            messagebox.showwarning("Motor off", "Start the motor at the base throttle first "
                                                "(Run tab), wait for it to settle, then run "
                                                "the step test.")
            return

        if not self.send(f"step {amp:g} {hold:g} {pre:g} {post:g}"):
            return

        self.step_running = True
        self.step_collecting = False
        self.step_started = time.monotonic()
        self.step_expected = pre + hold + post

        self.step_progress.configure(value=0)
        self.step_status.configure(text="Running ...")

    def _update_step_progress(self):

        try:
            if self.step_running and not self.step_collecting:

                elapsed = time.monotonic() - self.step_started

                percent = min(95.0, 100.0 * elapsed / max(self.step_expected, 0.1))

                self.step_progress.configure(value=percent)

                remaining = max(0.0, self.step_expected - elapsed)

                self.step_status.configure(text=f"Running ... {remaining:.1f} s left")

                if elapsed > self.step_expected + 30:

                    self.step_running = False
                    self.step_status.configure(text="Timed out waiting for the data")

        finally:
            self.after(100, self._update_step_progress)

    def _finish_step(self):

        self.step_running = False
        self.step_collecting = False

        self.step_progress.configure(value=100)

        rows = len(self.step_rows)

        self.step_status.configure(text=f"Done: {rows} samples")
        self.log(f"STEP_END ({rows} samples)", "info")

        self._plot_step()

        self.right_tabs.select(self.step_tab)

        if self.autosave_var.get():

            self.data_dir.mkdir(parents=True, exist_ok=True)

            path = self.data_dir / datetime.datetime.now().strftime("step_%Y%m%d_%H%M%S.csv")

            self._write_step_csv(path)

    def _plot_step(self):

        if not self.step_rows:
            return

        data = np.array(self.step_rows)

        t, amp, roll, rate = data[:, 0], data[:, 1], data[:, 2], data[:, 3]

        for ax in self.step_axes:
            ax.clear()
            ax.grid(alpha=0.3)

        self.step_axes[0].plot(t, roll, color="#1565c0", lw=1.2)
        self.step_axes[0].set_ylabel("roll [deg]")

        meta = self._step_meta_dict()

        self.step_axes[0].set_title(
            f"Step amp {meta.get('amp', '?')}  |  base {meta.get('base', '?')}  |  "
            f"phase0 {meta.get('phase0', '?')}  |  {meta.get('rpm', '?')} RPM")

        self.step_axes[1].plot(t, amp, color="#2e7d32", lw=1.2)
        self.step_axes[1].set_ylabel("amp")

        self.step_axes[2].plot(t, rate, color="#6a1b9a", lw=0.8)
        self.step_axes[2].set_ylabel("rate [deg/s]")
        self.step_axes[2].set_xlabel("time [s]")

        self.step_canvas.draw_idle()

    def _step_meta_dict(self):

        meta = {}

        for item in self.step_meta.split(",")[1:]:

            if "=" in item:
                key, value = item.split("=", 1)
                meta[key.strip()] = value.strip()

        return meta

    def _write_step_csv(self, path):

        path = Path(path)

        # Same layout as step_identify.py expects
        with open(path, "w", encoding="utf-8") as f:

            f.write(f"# {self.step_meta}\n")
            f.write("t_s,amp,roll_deg,rate_dps,rpm\n")

            for t, amp, roll, rate, rpm in self.step_rows:
                f.write(f"{t:.4f},{amp:.1f},{roll:.4f},{rate:.3f},{rpm:.0f}\n")

        self.last_step_file = path

        self.step_file_label.configure(text=f"Saved: {path}")
        self.set_status(f"Step saved: {path}")

    def save_step_as(self):

        if not self.step_rows:
            messagebox.showinfo("No data", "Run a step test first.")
            return

        self.data_dir.mkdir(parents=True, exist_ok=True)

        default = datetime.datetime.now().strftime("step_%Y%m%d_%H%M%S.csv")

        path = filedialog.asksaveasfilename(initialdir=self.data_dir, initialfile=default,
                                            defaultextension=".csv",
                                            filetypes=[("CSV files", "*.csv")])

        if path:
            self._write_step_csv(path)

    def load_step_file(self):

        path = filedialog.askopenfilename(initialdir=self.data_dir,
                                          filetypes=[("CSV / text", "*.csv *.txt"),
                                                     ("All files", "*.*")])

        if not path:
            return

        meta = ""
        rows = []

        with open(path, encoding="utf-8", errors="replace") as f:

            for line in f:

                line = line.strip().lstrip("#").strip()

                if line.startswith("STEP_BEGIN"):
                    meta = line
                    continue

                parts = line.split(",")

                if len(parts) == 5:
                    try:
                        rows.append([float(p) for p in parts])
                    except ValueError:
                        pass

        if not rows:
            messagebox.showerror("No data", "No step data rows found in that file.")
            return

        self.step_meta = meta
        self.step_rows = rows
        self.last_step_file = Path(path)

        self.step_file_label.configure(text=f"Loaded: {path}")

        self._plot_step()

        self.right_tabs.select(self.step_tab)

    def choose_data_dir(self):

        path = filedialog.askdirectory(initialdir=self.data_dir if self.data_dir.exists() else None)

        if path:
            self.data_dir = Path(path)
            self.dir_label.configure(text=str(self.data_dir))

    def analyze_step(self):

        if not self.step_rows:
            messagebox.showinfo("No data", "Run or load a step test first.")
            return

        if not STEP_ANALYZER.exists():
            messagebox.showerror("Analyzer not found",
                                 f"Put step_identify.py next to this GUI:\n{STEP_ANALYZER}")
            return

        if self.last_step_file is None or not Path(self.last_step_file).exists():

            self.data_dir.mkdir(parents=True, exist_ok=True)

            self._write_step_csv(self.data_dir /
                                 datetime.datetime.now().strftime("step_%Y%m%d_%H%M%S.csv"))

        path = str(self.last_step_file)

        self.set_status("Analyzing step (fit + controller design, ~10 s) ...")

        def work():

            try:
                result = subprocess.run([sys.executable, str(STEP_ANALYZER), "analyze", path,
                                         "--no-plot"], capture_output=True, text=True,
                                        timeout=600)
                output = result.stdout + ("\n" + result.stderr if result.stderr else "")
            except (OSError, subprocess.TimeoutExpired) as e:
                output = f"Analysis failed: {e}"

            # Tk is not thread-safe: hand the result to the GUI thread
            self.ui_tasks.put(lambda: self._show_analysis(path, output))

        threading.Thread(target=work, daemon=True).start()

    def _show_analysis(self, path, output):

        self.set_status("Analysis finished")

        window = tk.Toplevel(self)
        window.title(f"Step analysis - {Path(path).name}")
        window.geometry("1250x900")

        panes = ttk.Panedwindow(window, orient=tk.HORIZONTAL)
        panes.pack(fill=tk.BOTH, expand=True)

        text_frame = ttk.Frame(panes)
        panes.add(text_frame, weight=1)

        text = tk.Text(text_frame, wrap=tk.NONE, font=("Consolas", 9))
        scroll = ttk.Scrollbar(text_frame, command=text.yview)
        text.configure(yscrollcommand=scroll.set)

        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        text.pack(fill=tk.BOTH, expand=True)

        text.insert(tk.END, output)
        text.configure(state=tk.DISABLED)

        match = re.search(r"SUGGESTED GAINS.*?kp ([\d.]+)\s+ki ([\d.]+)\s+kd ([\d.]+)",
                          output, re.DOTALL)

        if match:

            kp, ki, kd = match.groups()

            def load_gains():

                self.vars["kp"].set(kp)
                self.vars["ki"].set(ki)
                self.vars["kd"].set(kd)

                self.set_status("Suggested gains loaded into the Tuning tab - "
                                "press 'Apply gains' to send them")

            ttk.Button(text_frame, text=f"Load suggested gains (kp {kp}, ki {ki}, kd {kd}) "
                                        "into the Tuning tab",
                       command=load_gains).pack(fill=tk.X, padx=4, pady=4)

        if "needs SciPy" in output:
            messagebox.showerror("SciPy missing", "The analysis needs SciPy:\n\npip install scipy",
                                 parent=window)

        png = Path(path).with_name(Path(path).stem + "_analysis.png")

        if png.exists():

            image_frame = ttk.Frame(panes)
            panes.add(image_frame, weight=1)

            canvas = tk.Canvas(image_frame, bg="white")
            ybar = ttk.Scrollbar(image_frame, command=canvas.yview)
            canvas.configure(yscrollcommand=ybar.set)

            ybar.pack(side=tk.RIGHT, fill=tk.Y)
            canvas.pack(fill=tk.BOTH, expand=True)

            try:
                image = tk.PhotoImage(file=str(png)).subsample(2, 2)
            except tk.TclError:
                image = None

            if image is not None:
                canvas.create_image(0, 0, anchor="nw", image=image)
                canvas.configure(scrollregion=(0, 0, image.width(), image.height()))
                canvas.image = image

    # -----------------------------------------------------------------
    # MISC
    # -----------------------------------------------------------------

    def log(self, text, tag=None):

        self.console.insert(tk.END, text + "\n", tag)

        # Keep the console bounded
        lines = int(self.console.index("end-1c").split(".")[0])

        if lines > 3000:
            self.console.delete("1.0", f"{lines - 3000}.0")

        self.console.see(tk.END)

    def set_status(self, text, error=False):

        self.status.configure(text=text, fg="#b71c1c" if error else "#222")

    def on_close(self):

        if self.rec_file:
            self.rec_file.close()

        if self.link:

            try:
                self.link.send("stop")
                self.link.send("gui off")
            except (serial.SerialException, OSError):
                pass

            self.link.close()

        self.destroy()


def main():

    app = RotorGui()
    app.mainloop()


if __name__ == "__main__":
    main()
