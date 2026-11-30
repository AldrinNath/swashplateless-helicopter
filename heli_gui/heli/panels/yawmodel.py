"""Yaw model: theoretical prediction -> automated bench test -> identified model -> firmware params."""

import math
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from ..hover_model import HoverInputs
from ..yaw_model import YawInputs, fit_log, predict
from .base import Panel
from .sdlog import PC_DATA_DIR

INPUTS = [
    # (key, label, unit, where)   where: "h" = HoverInputs, "y" = YawInputs
    ("battery_v", "Battery voltage", "V (charged pack)", "h"),
    ("mass_g", "Flying mass", "g", "h"),
    ("k_t", "Main K_T", "N/rpm^2", "h"),
    ("blade_mass_g", "Mass of ONE blade", "g (weigh it!)", "h"),
    ("blade_len_mm", "Blade length hinge->tip", "mm", "y"),
    ("hinge_r_mm", "Hinge radius", "mm", "y"),
    ("tail_ct", "Tail prop C_T", "0.09-0.11 2-blade", "h"),
    ("tail_kv", "Tail motor KV", "rpm/V", "h"),
    ("tail_group_g", "Mass at the tail end", "g", "y"),
    ("body_rg_mm", "Body radius of gyration", "mm", "y"),
    ("tau_ms", "Tail motor lag", "ms", "y"),
    ("ref_rpm", "Tuning RPM", "rpm", "y"),
    ("gov_ramp", "govRamp", "rpm/s", "y"),
    ("lpf_hz", "yawLpfHz", "Hz", "y"),
]

# automated bench sequence: (seconds, action, value)
SEQUENCE = (
    [(2.0, "rpm", 2000)] +
    [(6.0, "rpm", r) for r in (2000, 2500, 3000, 3500)] +          # static FF plateaus
    [(3.0, "rpm", r) for r in (2600, 3300, 2600, 3300, 2600, 3300)] +   # spin-up / spin-down steps
    [(3.0, "rpm", 3000), (3.0, "hdg", 30), (3.0, "hdg", -30), (3.0, "hdg", 30), (3.0, "hdg", -30)] +
    [(2.0, "rpm", 0)]
)


class YawModelPanel(Panel):
    title = "Yaw model"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        self.params = {}
        self.model = None
        self.fit = None
        self.seq = None            # (step index, heading reference)

        left = ttk.Frame(self)
        left.pack(side="left", fill="y")

        box = ttk.LabelFrame(left, text="1. Model inputs", padding=6)
        box.pack(fill="x")
        h, y = HoverInputs(battery_v=12.6), YawInputs()
        self.vars = {}
        for r, (key, label, unit, where) in enumerate(INPUTS):
            src = h if where == "h" else y
            ttk.Label(box, text=label).grid(row=r, column=0, sticky="w")
            var = tk.StringVar(value=f"{getattr(src, key):g}")
            e = ttk.Entry(box, textvariable=var, width=9)
            e.grid(row=r, column=1, padx=3, pady=1)
            e.bind("<Return>", lambda ev: self.compute())
            ttk.Label(box, text=unit, font=("Segoe UI", 8), foreground="#4b5563").grid(row=r, column=2, sticky="w")
            self.vars[key] = (var, where)
        ttk.Button(box, text="Predict", command=self.compute).grid(row=len(INPUTS), column=0, pady=(4, 0), sticky="w")
        ttk.Button(box, text="Send model params", command=lambda: self.send_params(self.model.params if self.model else None,
                                                                                   "model")).grid(row=len(INPUTS), column=1, columnspan=2, sticky="w")

        test = ttk.LabelFrame(left, text="2. Bench test (tethered, heading hold, GUI-armed)", padding=6)
        test.pack(fill="x", pady=(6, 0))
        ttk.Label(test, text="RPM plateaus 2000-3500, RPM steps 2600<->3300,\n+-30 deg heading steps. ~80 s, recorded on the PC.",
                  font=("Segoe UI", 8), justify="left").pack(anchor="w")
        tb = ttk.Frame(test)
        tb.pack(anchor="w", pady=(4, 0))
        self.run_btn = ttk.Button(tb, text="Run yaw ID test", command=self.start_sequence)
        self.run_btn.pack(side="left")
        ttk.Button(tb, text="Abort", command=lambda: self.stop_sequence("aborted")).pack(side="left", padx=4)
        self.seq_label = ttk.Label(test, text="", font=("Consolas", 9))
        self.seq_label.pack(anchor="w")

        fitb = ttk.LabelFrame(left, text="3. Identify from a log (SD or PC CSV)", padding=6)
        fitb.pack(fill="x", pady=(6, 0))
        fb = ttk.Frame(fitb)
        fb.pack(anchor="w")
        ttk.Button(fb, text="Load log + fit", command=self.load_and_fit).pack(side="left")
        ttk.Button(fb, text="Send fitted FF", command=self.send_fitted).pack(side="left", padx=4)
        self.fit_label = ttk.Label(fitb, text="", font=("Consolas", 8), justify="left")
        self.fit_label.pack(anchor="w")

        mid = ttk.Frame(self)
        mid.pack(side="left", fill="y", padx=8)
        self.tree = ttk.Treeview(mid, columns=("value", "unit"), show="tree headings", height=20)
        self.tree.heading("#0", text="Prediction")
        self.tree.heading("value", text="Value")
        self.tree.heading("unit", text="Unit")
        self.tree.column("#0", width=230)
        self.tree.column("value", width=120, anchor="e")
        self.tree.column("unit", width=150)
        self.tree.pack(fill="x")
        self.table = ttk.Treeview(mid, columns=("rpm", "tail", "kick", "b", "scale", "pm"), show="headings", height=7)
        for c, t, w in (("rpm", "Main rpm", 70), ("tail", "Tail FF", 60), ("kick", "+kick", 50),
                        ("b", "deg/s2/step", 80), ("scale", "gain x", 55), ("pm", "PM fixed", 65)):
            self.table.heading(c, text=t)
            self.table.column(c, width=w, anchor="e")
        self.table.pack(fill="x", pady=(6, 0))
        self.notes = ttk.Label(mid, text="", wraplength=480, justify="left", font=("Segoe UI", 8), foreground="#b45309")
        self.notes.pack(anchor="w", pady=(4, 0))

        self.fig = Figure(figsize=(6, 6), dpi=90)
        self.ax1 = self.fig.add_subplot(211)
        self.ax2 = self.fig.add_subplot(212)
        self.fig.tight_layout()
        self.canvas = FigureCanvasTkAgg(self.fig, master=self)
        self.canvas.get_tk_widget().pack(side="left", fill="both", expand=True)

        self.compute()

    # ---------- model
    def _inputs(self):
        h, y = HoverInputs(), YawInputs()
        for key, (var, where) in self.vars.items():
            try:
                val = float(var.get())
            except ValueError:
                raise ValueError(f"{key}: not a number")
            setattr(h if where == "h" else y, key, val)
        y.hover = h
        return y

    def compute(self):
        try:
            inp = self._inputs()
            self.model = predict(inp)
        except Exception as exc:
            self.app.log(f"yaw model: {exc}", "err")
            return
        self.tree.delete(*self.tree.get_children())
        sections = {}
        for sec, label, value, unit in self.model.rows:
            if sec not in sections:
                sections[sec] = self.tree.insert("", "end", text=sec, open=True)
            self.tree.insert(sections[sec], "end", text=label, values=(value, unit))
        self.table.delete(*self.table.get_children())
        for t in self.model.table:
            self.table.insert("", "end", values=(t["rpm"], f"{t['tail_cmd']:.0f}", f"{t['tail_up']:.0f}",
                                                 f"{t['b']:.1f}", f"{t['kp_scale']:.2f}", f"{t['pm']:.0f}"))
        self.notes.configure(text="\n".join(self.model.notes))
        self.plot()

    # ---------- plots
    def plot(self):
        self.ax1.clear()
        self.ax2.clear()
        p = self.model.params if self.model else None
        rpms = [1000 + 50 * i for i in range(71)]
        if p:
            self.ax1.plot(rpms, [p["yawFF0"] + p["yawFFk"] * r for r in rpms], "--", color="#6b7280", label="model")
        f = self.fit
        if f:
            s = f["series"]
            idx, lag = s["idx"], s["lag"]
            step = max(1, len(idx) // 3000)
            self.ax1.plot(s["rpm"][idx + lag][::step], s["tail"][idx][::step], ".", ms=2, alpha=0.35,
                          color="#2563eb", label="measured tail")
            self.ax1.plot(rpms, [f["static_FF0"] + f["static_FFk"] * r for r in rpms], color="#2563eb", label="fit (static)")
            t = s["t"][idx]
            self.ax2.plot(t, s["tail"][idx], color="#111827", lw=0.8, label="tail cmd (measured)")
            self.ax2.plot(t, s["pred_static"], color="#f59e0b", lw=0.8, label=f"static FF  R2={f['r2_static']:.2f}")
            self.ax2.plot(t, s["pred"], color="#16a34a", lw=0.8, label=f"dynamic model  R2={f['r2']:.2f}")
            self.ax2.set_xlabel("time (s)")
            self.ax2.set_ylabel("tail DShot")
            self.ax2.legend(fontsize=7, loc="upper left")
        else:
            self.ax2.text(0.5, 0.5, "run the bench test or load a log", ha="center", va="center", transform=self.ax2.transAxes)
        self.ax1.set_xlabel("main rpm")
        self.ax1.set_ylabel("tail DShot")
        self.ax1.set_title("Tail command needed vs main rotor speed", fontsize=9)
        self.ax1.grid(alpha=0.3)
        self.ax1.legend(fontsize=7, loc="upper left")
        self.ax2.grid(alpha=0.3)
        self.fig.tight_layout()
        self.canvas.draw_idle()

    # ---------- identification
    def load_and_fit(self, path=None):
        if path is None:
            path = filedialog.askopenfilename(title="Flight / bench log", initialdir=str(Path.home() / "Downloads"),
                                              filetypes=[("CSV", "*.csv *.CSV"), ("All", "*.*")])
            if not path:
                return
        try:
            ref = float(self.vars["ref_rpm"][0].get() or 3000)
            self.fit = fit_log(path, tail_max=self.params.get("tailMax", 2047), ref_rpm=ref)
        except Exception as exc:
            self.fit = None
            self.fit_label.configure(text=f"fit failed: {exc}")
            self.plot()
            return
        f = self.fit
        m = self.model.values if self.model else {}
        mp = self.model.params if self.model else {}
        lines = [
            f"{Path(path).name}: {f['samples']} samples, {f['duration']:.0f} s",
            f"               measured     model",
            f"yawFFk       {f['yawFFk']:9.4f}  {mp.get('yawFFk', float('nan')):9.4f}",
            f"yawFF0       {f['yawFF0']:9.0f}  {mp.get('yawFF0', float('nan')):9.0f}",
            f"yawFFacc     {f['yawFFacc']:9.0f}  {mp.get('yawFFacc', float('nan')):9.0f}  rpm*s",
            f"authority    {f['authority']:9.1f}  {m.get('b_ref', float('nan')):9.1f}  deg/s2/step",
            f"tail lag     {f['lag_ms']:9.0f}  {float(self.vars['tau_ms'][0].get()):9.0f}  ms",
            f"drift        {f['drift_per_min']:+9.1f}  DShot/min (battery sag)",
            f"R2 static {f['r2_static']:.3f} -> dynamic {f['r2']:.3f}",
        ]
        if not (0 < f["yawFFacc"] < 10000):
            lines.append("FFacc not identifiable: the log needs RPM steps")
        self.fit_label.configure(text="\n".join(lines))
        self.plot()

    def send_fitted(self):
        if not self.fit:
            self.app.log("Load a log first", "err")
            return
        f = self.fit
        p = dict(yawFFk=f["yawFFk"], yawFF0=f["yawFF0"])
        if 0 < f["yawFFacc"] < 10000:
            p["yawFFacc"] = f["yawFFacc"]
        self.send_params(p, "fitted")

    def send_params(self, p, what):
        if not p:
            return
        p = dict(p)
        p.setdefault("yawFFMode", 1)
        text = "\n".join(f"  {k} = {v:.4g}" for k, v in p.items())
        if not messagebox.askyesno("Send yaw parameters",
                                   f"Set these {what} values on the Teensy (not saved until you press Save)?\n\n{text}\n\n"
                                   "Re-check on the tether before flying."):
            return
        for k, v in p.items():
            self.send(f"set {k} {v:.5g}")
        self.app.log(f"Yaw {what} params sent - Parameters tab -> Save to keep them", "ok")

    # ---------- automated bench sequence
    def start_sequence(self):
        if self.seq is not None:
            return
        if self.tel.state_name() != "ARMED_GUI":
            messagebox.showinfo("Yaw ID test", "ARM from the GUI first (Yaw or Flight tab), helicopter tethered.")
            return
        if self.params.get("govOn", 1) < 0.5 or self.params.get("yawMode", 0) < 2:
            if not messagebox.askyesno("Yaw ID test", "Needs govOn = 1 and yawMode = 2 (heading hold).\nSet them now?"):
                return
            self.send("set govOn 1")
            self.send("set yawMode 2")
        top = max(v for _, a, v in SEQUENCE if a == "rpm")
        if not messagebox.askokcancel("Yaw ID test",
                                      f"The main rotor will run up to {top} rpm for ~80 s with RPM steps.\n"
                                      "Helicopter TETHERED, everyone clear. Esc / STOP aborts. Start?"):
            return
        if not self.tel.record_writer:
            self.tel.start_recording(PC_DATA_DIR)
        self.seq = [0, self.tel.get("yaw", 0.0)]
        self.send(f"yawsp {self.seq[1]:.1f}")
        self._run_step()

    def _run_step(self):
        if self.seq is None:
            return
        i = self.seq[0]
        if i >= len(SEQUENCE):
            self.stop_sequence("done", fit=True)
            return
        if self.tel.state_name() != "ARMED_GUI":
            self.stop_sequence(f"stopped: state {self.tel.state_name()}")
            return
        dur, action, value = SEQUENCE[i]
        if action == "rpm":
            self.send(f"mt rpm {value}")
        else:
            target = ((self.seq[1] + value + 180) % 360) - 180
            self.send(f"yawsp {target:.1f}")
        self.seq_label.configure(text=f"step {i + 1}/{len(SEQUENCE)}: {action} {value}")
        self.seq[0] += 1
        self.after(int(dur * 1000), self._run_step)

    def stop_sequence(self, why, fit=False):
        if self.seq is None:
            return
        self.seq = None
        self.send("mt rpm 0")
        path = None
        if self.tel.record_writer:
            path, rows = self.tel.stop_recording()
        self.seq_label.configure(text=why + (f" -> {Path(path).name}" if path else ""))
        if fit and path:
            self.load_and_fit(str(path))

    # ---------- firmware lines
    def on_line(self, kind, fields, raw):
        if kind != "P" or len(fields) < 2:
            return
        try:
            self.params[fields[0]] = float(fields[1])
        except ValueError:
            return
        if fields[0] == "govRamp":
            self.vars["gov_ramp"][0].set(f"{float(fields[1]):g}")
        elif fields[0] == "yawLpfHz":
            self.vars["lpf_hz"][0].set(f"{float(fields[1]):g}")

    def on_connect(self, connected):
        if not connected and self.seq is not None:
            self.seq = None
            self.seq_label.configure(text="link lost")

    def refresh(self):
        if self.seq is not None and self.tel.state_name() not in ("ARMED_GUI",):
            self.stop_sequence(f"stopped: state {self.tel.state_name()}")
