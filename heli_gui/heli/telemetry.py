"""Telemetry store: the firmware sends 'H,<names>' once and then 'T,<values>' at 50 Hz."""

import collections
import csv
import datetime
from pathlib import Path

STATE_NAMES = ["BOOT", "CALIBRATING", "FAULT", "NO_RC", "READY", "ARMED_RC", "ARMED_GUI", "FAILSAFE"]

# LED colour (as drawn in the GUI) and meaning of every firmware state
STATE_INFO = {
    "BOOT":        ("#f0f0f0", "white solid", "Starting up, self-test running"),
    "CALIBRATING": ("#3b82f6", "blue fast blink", "Gyro calibration - keep the helicopter still"),
    "FAULT":       ("#ef4444", "red slow blink", "IMU or encoder failed the self-test - arming blocked"),
    "NO_RC":       ("#eab308", "yellow slow blink", "Disarmed, no RC signal (bench tests from the GUI still work)"),
    "READY":       ("#22c55e", "green double blip", "Disarmed, everything OK"),
    "ARMED_RC":    ("#ef4444", "red solid", "ARMED from the transmitter - motors live"),
    "ARMED_GUI":   ("#d946ef", "magenta solid", "ARMED for a bench motor test from the GUI"),
    "FAILSAFE":    ("#ef4444", "red fast blink + beeps", "Link lost / overspeed - motors cut, disarm to clear"),
}

HISTORY = 1500          # samples kept (30 s at 50 Hz)
DERIVED = ["rpm_abs"]   # computed here, not sent by the firmware


class Telemetry:
    def __init__(self):
        self.fields = []
        self.latest = {}
        self.count = 0
        self.history = {}
        self.record_file = None
        self.record_writer = None
        self.record_rows = 0
        self.record_path = None

    def set_header(self, names):
        self.fields = names
        self.history = {n: collections.deque(maxlen=HISTORY) for n in names + DERIVED}
        self.history["t"] = collections.deque(maxlen=HISTORY)

    def add(self, values):
        if not self.fields or len(values) != len(self.fields):
            return False
        row = {}
        for name, text in zip(self.fields, values):
            try:
                row[name] = float(text)
            except ValueError:
                row[name] = float("nan")
        row["rpm_abs"] = abs(row.get("rpm", 0.0))
        self.latest = row
        self.count += 1
        for name in self.fields + DERIVED:
            self.history[name].append(row[name])
        self.history["t"].append(row.get("ms", 0.0) / 1000.0)
        if self.record_writer:
            self.record_writer.writerow(values)
            self.record_rows += 1
        return True

    def get(self, name, default=0.0):
        return self.latest.get(name, default)

    def state_name(self):
        idx = int(self.latest.get("state", 0))
        return STATE_NAMES[idx] if 0 <= idx < len(STATE_NAMES) else "?"

    def series(self, name):
        return list(self.history.get("t", [])), list(self.history.get(name, []))

    # ---------- PC-side CSV recording
    def start_recording(self, folder):
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.record_path = folder / f"heli_{stamp}.csv"
        self.record_file = open(self.record_path, "w", newline="")
        self.record_writer = csv.writer(self.record_file)
        self.record_writer.writerow(self.fields)
        self.record_rows = 0
        return self.record_path

    def stop_recording(self):
        if self.record_file:
            self.record_file.close()
        self.record_file = None
        self.record_writer = None
        return self.record_path, self.record_rows
