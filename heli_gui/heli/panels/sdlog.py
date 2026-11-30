"""SD card + logging: card info, speed test, file list + download over USB, onboard log, PC recording."""

import os
import tkinter as tk
from pathlib import Path
from tkinter import ttk

from .base import Panel

PC_DATA_DIR = Path.home() / "Documents" / "heli_data"
SD_DOWNLOAD_DIR = Path.home() / "Downloads"          # C:\Users\<you>\Downloads


class SdPanel(Panel):
    title = "SD & Logging"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        self.dl_queue = []          # file names still to download
        self.dl_busy = False

        card = ttk.LabelFrame(self, text="SD card (Teensy built-in slot)", padding=6)
        card.pack(fill="x")
        self.info = ttk.Label(card, text="-", font=("Consolas", 10))
        self.info.grid(row=0, column=0, columnspan=4, sticky="w")
        ttk.Button(card, text="Card info", command=lambda: self.send("sd info")).grid(row=1, column=0, pady=4, sticky="w")
        ttk.Button(card, text="Speed test (2 MB)", command=lambda: self.send("sd test")).grid(row=1, column=1, padx=4)
        ttk.Button(card, text="List files", command=self.list_files).grid(row=1, column=2)
        self.result = ttk.Label(card, text="", font=("Consolas", 9))
        self.result.grid(row=2, column=0, columnspan=4, sticky="w")

        log = ttk.LabelFrame(self, text="Onboard log (all telemetry fields, rate = param logHz)", padding=6)
        log.pack(fill="x", pady=(8, 0))
        ttk.Button(log, text="Start SD log", command=lambda: self.send("log start")).pack(side="left")
        ttk.Button(log, text="Stop SD log", command=lambda: self.send("log stop")).pack(side="left", padx=6)
        self.auto_var = tk.IntVar(value=1)
        ttk.Checkbutton(log, text="Auto-log every flight (arm -> disarm)", variable=self.auto_var,
                        command=self.set_auto).pack(side="left", padx=10)
        self.log_label = ttk.Label(log, text="")
        self.log_label.pack(side="left", padx=10)

        pc = ttk.LabelFrame(self, text=f"PC recording (50 Hz telemetry -> {PC_DATA_DIR})", padding=6)
        pc.pack(fill="x", pady=(8, 0))
        self.rec_btn = ttk.Button(pc, text="Start PC recording", command=self.toggle_record)
        self.rec_btn.pack(side="left")
        self.rec_label = ttk.Label(pc, text="")
        self.rec_label.pack(side="left", padx=10)

        files = ttk.LabelFrame(self, text="Files on the card", padding=6)
        files.pack(fill="both", expand=True, pady=(8, 0))
        bar = ttk.Frame(files)
        bar.pack(fill="x", pady=(0, 4))
        ttk.Button(bar, text="Download selected", command=self.download_selected).pack(side="left")
        ttk.Button(bar, text="Download all", command=self.download_all).pack(side="left", padx=4)
        ttk.Button(bar, text="Open folder", command=self.open_folder).pack(side="left")
        self.dl_label = ttk.Label(bar, text="")
        self.dl_label.pack(side="left", padx=10)
        self.dl_bar = ttk.Progressbar(bar, length=200, maximum=100)
        self.dl_bar.pack(side="right")

        self.files = ttk.Treeview(files, columns=("size",), show="tree headings", height=10, selectmode="extended")
        self.files.heading("#0", text="Name")
        self.files.heading("size", text="Size")
        self.files.column("size", width=120, anchor="e")
        self.files.pack(fill="both", expand=True)
        ttk.Label(files, text=f"Downloads go to {SD_DOWNLOAD_DIR} (never overwritten). Disarm first; "
                              "a 10 min flight log (~20 MB) takes a few seconds.",
                  font=("Segoe UI", 8)).pack(anchor="w")

    # ---------- files
    def list_files(self):
        for iid in self.files.get_children():
            self.files.delete(iid)
        self.send("sd ls")

    def download_selected(self):
        names = [self.files.item(i, "text") for i in self.files.selection()]
        if not names:
            self.app.log("Select one or more files first (Ctrl/Shift-click)")
            return
        self._queue(names)

    def download_all(self):
        names = [self.files.item(i, "text") for i in self.files.get_children()]
        names = [n for n in names if n.upper().endswith(".CSV")]
        if not names:
            self.app.log("No CSV files listed - press 'List files' first")
            return
        self._queue(names)

    def _queue(self, names):
        if not self.app.link:
            self.app.log("Not connected", "err")
            return
        self.dl_queue.extend(n for n in names if n not in self.dl_queue)
        if not self.dl_busy:
            self._next_download()

    def _next_download(self):
        if not self.dl_queue or not self.app.link:
            self.dl_busy = False
            self.dl_queue.clear()
            return
        self.dl_busy = True
        name = self.dl_queue.pop(0)
        self.dl_label.configure(text=f"requesting {name} ...")
        self.dl_bar["value"] = 0
        self.app.link.download(name, SD_DOWNLOAD_DIR)

    def open_folder(self):
        SD_DOWNLOAD_DIR.mkdir(parents=True, exist_ok=True)
        try:
            os.startfile(SD_DOWNLOAD_DIR)
        except Exception as exc:
            self.app.log(f"open folder: {exc}", "err")

    # ---------- logging
    def set_auto(self):
        self.send(f"set logAuto {self.auto_var.get()}")
        self.send("save")

    def toggle_record(self):
        if self.tel.record_writer:
            path, rows = self.tel.stop_recording()
            self.rec_btn.configure(text="Start PC recording")
            self.rec_label.configure(text=f"saved {rows} rows to {path}")
            self.app.log(f"Recording saved: {path} ({rows} rows)")
        else:
            if not self.tel.fields:
                self.app.log("No telemetry yet - connect first")
                return
            path = self.tel.start_recording(PC_DATA_DIR)
            self.rec_btn.configure(text="Stop PC recording")
            self.rec_label.configure(text=f"recording to {path.name}")

    def on_connect(self, connected):
        if connected:
            self.after(1200, lambda: self.send("sd info"))
        else:
            self.dl_queue.clear()
            self.dl_busy = False

    def on_line(self, kind, fields, raw):
        if kind == "SD" and len(fields) >= 3:
            if fields[0] == "1":
                self.info.configure(text=f"Card OK: {float(fields[1]):.2f} GB, {float(fields[2]):.2f} GB used")
            else:
                self.info.configure(text="No card / not readable (FAT32 or exFAT needed)")
        elif kind == "R" and fields and fields[0] in ("SD", "SD_RW"):
            self.result.configure(text=f"{fields[0]}: {fields[1]}  {','.join(fields[2:])}")
        elif kind == "F" and len(fields) >= 2:
            size = int(fields[1])
            text = f"{size / 1024:.1f} KB" if size < 1 << 20 else f"{size / (1 << 20):.2f} MB"
            self.files.insert("", "end", text=fields[0], values=(text,))
        elif kind == "E" and fields and fields[0] == "LOG":
            self.log_label.configure(text=",".join(fields[1:]))
        elif kind == "P" and len(fields) >= 2 and fields[0] == "logAuto":
            self.auto_var.set(1 if float(fields[1]) > 0.5 else 0)
        elif kind == "GP" and len(fields) >= 3:
            done, size = int(fields[1]), max(int(fields[2]), 1)
            self.dl_bar["value"] = min(100.0, 100.0 * done / size)
            left = len(self.dl_queue)
            self.dl_label.configure(text=f"{fields[0]}  {done / 1e6:.2f} / {size / 1e6:.2f} MB"
                                         + (f"  (+{left} queued)" if left else ""))
        elif kind == "GDONE" and len(fields) >= 3:
            self.dl_bar["value"] = 100
            path = Path(fields[0])
            self.dl_label.configure(text=f"saved {path.name} ({int(fields[1])} lines)")
            self.app.log(f"Downloaded {path} ({int(fields[2]) / 1e6:.2f} MB)", "ok")
            self._next_download()
        elif kind == "GERR":
            self.dl_label.configure(text="error: " + ",".join(fields))
            self._next_download()

    def refresh(self):
        if self.tel.record_writer:
            self.rec_label.configure(text=f"recording {self.tel.record_path.name}: {self.tel.record_rows} rows")
