"""Parameters: built automatically from the firmware's 'P,...' lines."""

import datetime
import json
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from .base import Panel

BACKUP_DIR = Path.home() / "Documents" / "heli_data" / "param_backups"


class ParamsPanel(Panel):
    title = "Parameters"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        bar = ttk.Frame(self)
        bar.pack(fill="x")
        ttk.Button(bar, text="Reload from board", command=self.reload).pack(side="left")
        ttk.Button(bar, text="Apply changed", command=self.apply).pack(side="left", padx=4)
        ttk.Button(bar, text="Save to EEPROM", command=self.save).pack(side="left")
        ttk.Button(bar, text="Load defaults", command=self.defaults).pack(side="left", padx=4)
        ttk.Button(bar, text="Backup to file...", command=self.export_file).pack(side="left", padx=(16, 0))
        ttk.Button(bar, text="Restore from file...", command=self.import_file).pack(side="left", padx=4)
        self.status = ttk.Label(bar, text="")
        self.status.pack(side="left", padx=10)

        outer = ttk.Frame(self)
        outer.pack(fill="both", expand=True, pady=(6, 0))
        self.canvas = tk.Canvas(outer, highlightthickness=0)
        scroll = ttk.Scrollbar(outer, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas)
        self.inner.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=scroll.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

        self.params = {}          # name -> dict(value, min, max, group, help)
        self.order = []
        self.vars = {}
        self.loading = False

    def reload(self):
        self.loading = True
        self.order = []
        self.send("params")

    def on_connect(self, connected):
        if connected:
            self.after(600, self.reload)

    def on_line(self, kind, fields, raw):
        if kind == "P" and len(fields) >= 5:
            name = fields[0]
            try:
                info = dict(value=float(fields[1]), min=float(fields[2]), max=float(fields[3]),
                            group=fields[4], help=",".join(fields[5:]))
            except ValueError:
                return
            new = name not in self.params
            self.params[name] = info
            if self.loading and name not in self.order:
                self.order.append(name)
            if name in self.vars and not new:
                self.vars[name].set(f"{info['value']:g}")
                self.status.configure(text=f"{name} = {info['value']:g}")
        elif kind == "P_END":
            self.loading = False
            self._build()
            self.status.configure(text=f"{len(self.params)} parameters loaded")

    def _build(self):
        for w in self.inner.winfo_children():
            w.destroy()
        self.vars = {}
        groups = {}
        for name in self.order or list(self.params):
            groups.setdefault(self.params[name]["group"], []).append(name)
        col = 0
        for group, names in groups.items():
            box = ttk.LabelFrame(self.inner, text=group, padding=6)
            box.grid(row=0, column=col, sticky="nw", padx=4)
            for r, name in enumerate(names):
                info = self.params[name]
                ttk.Label(box, text=name, font=("Consolas", 9)).grid(row=r, column=0, sticky="w")
                var = tk.StringVar(value=f"{info['value']:g}")
                ttk.Entry(box, textvariable=var, width=9).grid(row=r, column=1, padx=4, pady=1)
                ttk.Label(box, text=f"{info['help']}  [{info['min']:g}..{info['max']:g}]",
                          font=("Segoe UI", 8), foreground="#4b5563").grid(row=r, column=2, sticky="w")
                self.vars[name] = var
            col += 1

    def apply(self):
        changed = 0
        for name, var in self.vars.items():
            try:
                value = float(var.get())
            except ValueError:
                self.status.configure(text=f"{name}: not a number")
                return
            info = self.params[name]
            if abs(value - info["value"]) > 1e-9:
                if not info["min"] <= value <= info["max"]:
                    self.status.configure(text=f"{name} must be {info['min']:g}..{info['max']:g}")
                    return
                self.send(f"set {name} {value:g}")
                changed += 1
        self.status.configure(text=f"{changed} sent - 'Save to EEPROM' to keep after power-off")

    def save(self):
        self.apply()
        self.send("save")

    def export_file(self):
        if not self.params:
            self.status.configure(text="connect and load parameters first")
            return
        BACKUP_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        path = filedialog.asksaveasfilename(initialdir=BACKUP_DIR, initialfile=f"heli_params_{stamp}.json",
                                            defaultextension=".json", filetypes=[("Parameters", "*.json")])
        if not path:
            return
        data = {name: info["value"] for name, info in self.params.items()}
        Path(path).write_text(json.dumps(data, indent=2))
        self.status.configure(text=f"{len(data)} parameters saved to {Path(path).name}")

    def import_file(self):
        path = filedialog.askopenfilename(initialdir=BACKUP_DIR, filetypes=[("Parameters", "*.json")])
        if not path:
            return
        try:
            data = json.loads(Path(path).read_text())
        except (OSError, ValueError) as exc:
            messagebox.showerror("Restore", f"Cannot read the file: {exc}")
            return
        known = {k: v for k, v in data.items() if k in self.params}
        skipped = sorted(set(data) - set(known))
        if not messagebox.askyesno("Restore", f"Send {len(known)} parameters to the board and save them to EEPROM?"
                                   + (f"\n\nNot in this firmware (skipped): {', '.join(skipped)}" if skipped else "")):
            return
        for name, value in known.items():
            self.send(f"set {name} {float(value):g}")
        self.send("save")
        self.reload()
        self.status.configure(text=f"{len(known)} restored and saved")

    def defaults(self):
        if messagebox.askyesno("Defaults", "Load firmware defaults? (not saved until 'Save to EEPROM')"):
            self.loading = True
            self.order = []
            self.send("defaults")
