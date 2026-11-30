"""Hover calculator + thrust test (fit K_T from scale readings at measured RPM)."""

import dataclasses
import tkinter as tk
from tkinter import ttk

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from .. import hover_model as hm
from .base import Panel

FIELDS = [
    ("mass_g", "All-up mass (g)"),
    ("rotor_d_mm", "Main rotor diameter (mm)"),
    ("download_pct", "Download / losses (%)"),
    ("alt_m", "Altitude (m)"),
    ("temp_c", "Air temperature (C)"),
    ("fm", "Figure of merit"),
    ("k_t", "K_T (N/rpm^2 @1.20)"),
    ("main_kv", "Main motor KV"),
    ("battery_v", "Supply voltage (V)"),
    ("drive_eff", "Motor+ESC efficiency"),
    ("rpm_limit", "RPM limit"),
    ("tail_arm_mm", "Tail arm (mm)"),
    ("tail_d_in", "Tail prop diameter (in)"),
    ("tail_ct", "Tail prop C_T"),
    ("tail_kv", "Tail motor KV"),
    ("tail_fm", "Tail figure of merit"),
    ("yaw_margin", "Tail thrust reserve (x)"),
    ("blade_mass_g", "Blade mass (g)"),
    ("blade_cg_mm", "Blade CG radius (mm)"),
]


class HoverPanel(Panel):
    title = "Hover calculator"

    def __init__(self, parent, app):
        super().__init__(parent, app)
        defaults = hm.HoverInputs()

        left = ttk.LabelFrame(self, text="Inputs", padding=6)
        left.pack(side="left", fill="y")
        self.vars = {}
        for i, (key, label) in enumerate(FIELDS):
            ttk.Label(left, text=label).grid(row=i, column=0, sticky="w", pady=1)
            var = tk.StringVar(value=f"{getattr(defaults, key):g}")
            e = ttk.Entry(left, textvariable=var, width=11)
            e.grid(row=i, column=1, padx=4)
            e.bind("<Return>", lambda ev: self.calculate())
            self.vars[key] = var
        ttk.Button(left, text="Calculate", command=self.calculate).grid(row=len(FIELDS), column=0, columnspan=2, pady=6)
        ttk.Button(left, text="Model K_T", command=lambda: (self.vars["k_t"].set(f"{hm.K_T_MODEL:g}"), self.calculate())).grid(
            row=len(FIELDS) + 1, column=0, columnspan=2)
        ttk.Label(left, text="Tail C_T: 5in 2-blade 0.09-0.11,\n3-blade 0.14-0.16", font=("Segoe UI", 8)).grid(
            row=len(FIELDS) + 2, column=0, columnspan=2, sticky="w")

        mid = ttk.Frame(self)
        mid.pack(side="left", fill="both", expand=True, padx=8)
        self.out = ttk.Treeview(mid, columns=("value", "unit"), show="tree headings", height=18)
        self.out.heading("#0", text="Quantity")
        self.out.heading("value", text="Value")
        self.out.heading("unit", text="Unit / note")
        self.out.column("#0", width=270)
        self.out.column("value", width=150, anchor="e")
        self.out.column("unit", width=170)
        self.out.pack(fill="both", expand=True)
        self.warn = ttk.Label(mid, text="", foreground="#b45309", wraplength=600, justify="left")
        self.warn.pack(fill="x", pady=(4, 0))

        right = ttk.LabelFrame(self, text="Thrust test", padding=6)
        right.pack(side="left", fill="y")
        ttk.Label(right, justify="left", font=("Segoe UI", 8), wraplength=300, text=(
            "Helicopter on a stand at least one rotor diameter above the bench, stand on a kitchen "
            "scale, tare with the motor stopped. At each throttle step wait for steady RPM, "
            "press 'Grab RPM' and type the scale reading DROP in grams.")).pack(anchor="w")
        row = ttk.Frame(right)
        row.pack(fill="x", pady=4)
        self.rpm_var = tk.StringVar()
        self.g_var = tk.StringVar()
        ttk.Label(row, text="RPM").pack(side="left")
        ttk.Entry(row, textvariable=self.rpm_var, width=7).pack(side="left", padx=2)
        ttk.Button(row, text="Grab RPM", command=self.grab_rpm).pack(side="left")
        ttk.Label(row, text="  g").pack(side="left")
        ttk.Entry(row, textvariable=self.g_var, width=6).pack(side="left", padx=2)
        ttk.Button(row, text="Add", command=self.add_point).pack(side="left")
        self.points = ttk.Treeview(right, columns=("rpm", "g"), show="headings", height=7)
        self.points.heading("rpm", text="RPM")
        self.points.heading("g", text="Thrust (g)")
        self.points.column("rpm", width=90, anchor="e")
        self.points.column("g", width=90, anchor="e")
        self.points.pack(fill="x")
        bar = ttk.Frame(right)
        bar.pack(fill="x", pady=4)
        ttk.Button(bar, text="Remove selected", command=self.remove_point).pack(side="left")
        ttk.Button(bar, text="Fit & use K_T", command=self.fit).pack(side="left", padx=4)
        self.fit_label = ttk.Label(right, text="", font=("Consolas", 9))
        self.fit_label.pack(anchor="w")

        self.fig = Figure(figsize=(3.4, 2.6), dpi=90)
        self.ax = self.fig.add_subplot(111)
        self.fig.subplots_adjust(left=0.2, bottom=0.18, right=0.97, top=0.92)
        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

        self.fitted_k = None
        self.calculate()

    def inputs(self):
        values = {}
        for key, var in self.vars.items():
            values[key] = float(var.get())
        return hm.HoverInputs(**values)

    def calculate(self):
        try:
            inp = self.inputs()
            res = hm.hover(inp)
        except (ValueError, ZeroDivisionError) as exc:
            self.warn.configure(text=f"Input error: {exc}")
            return
        for iid in self.out.get_children():
            self.out.delete(iid)
        sections = {}
        for section, label, value, unit in res.rows:
            if section not in sections:
                sections[section] = self.out.insert("", "end", text=section, open=True)
            self.out.insert(sections[section], "end", text=label, values=(value, unit))
        self.warn.configure(text="\n".join("! " + w for w in res.warnings))
        self.result = res
        self._plot(inp, res)

    def _plot(self, inp, res):
        ax = self.ax
        ax.clear()
        rpms = [i * 50 for i in range(0, 121)]
        rho = res.values["rho"]
        k = inp.k_t * rho / hm.RHO_REF
        ax.plot(rpms, [k * r ** 2 / hm.G * 1000 for r in rpms], label="K_T curve")
        ax.axhline(res.values["thrust"] / hm.G * 1000, color="#dc2626", ls="--", lw=1, label="needed")
        pts = [self.points.item(i, "values") for i in self.points.get_children()]
        if pts:
            ax.plot([float(p[0]) for p in pts], [float(p[1]) for p in pts], "o", color="#16a34a", label="measured")
        ax.axvline(res.values["rpm"], color="#6b7280", lw=1)
        ax.set_xlabel("main rpm", fontsize=8)
        ax.set_ylabel("thrust (g)", fontsize=8)
        ax.tick_params(labelsize=7)
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=7)
        ax.set_xlim(0, 6000)
        self.canvas.draw_idle()

    def grab_rpm(self):
        t, rpm = self.tel.series("rpm")
        if not rpm:
            return
        recent = rpm[-50:]                 # last second
        self.rpm_var.set(f"{abs(sum(recent) / len(recent)):.0f}")

    def add_point(self):
        try:
            r = float(self.rpm_var.get())
            g = float(self.g_var.get())
        except ValueError:
            return
        self.points.insert("", "end", values=(f"{r:.0f}", f"{g:.0f}"))
        self.g_var.set("")
        self.calculate()

    def remove_point(self):
        for iid in self.points.selection():
            self.points.delete(iid)
        self.calculate()

    def fit(self):
        pts = [(float(a), float(b)) for a, b in (self.points.item(i, "values") for i in self.points.get_children())]
        k, r2 = hm.fit_thrust(pts)
        if k is None:
            self.fit_label.configure(text="need 2+ points")
            return
        # store at the reference density so altitude/temperature still apply
        rho = hm.air_density(float(self.vars["alt_m"].get()), float(self.vars["temp_c"].get()))
        k_ref = k * hm.RHO_REF / rho
        self.vars["k_t"].set(f"{k_ref:.4g}")
        self.fit_label.configure(text=f"K_T {k:.3e} N/rpm^2  R^2 {r2:.3f}\n(model {hm.K_T_MODEL:.3e})")
        self.calculate()
