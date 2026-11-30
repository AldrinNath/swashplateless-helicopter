"""Figures for the efficiency report (SVG, vector). All numbers come from model.py."""

import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Circle, Patch, Rectangle  # noqa: E402

import model as M  # noqa: E402

plt.rcParams.update({
    "font.family": ["Segoe UI", "DejaVu Sans"],
    "font.size": 8.0,
    "axes.titlesize": 8.5,
    "axes.titleweight": "semibold",
    "axes.labelsize": 8.0,
    "legend.fontsize": 7.0,
    "xtick.labelsize": 7.2,
    "ytick.labelsize": 7.2,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.edgecolor": "#4a5568",
    "axes.grid": True,
    "grid.color": "#e2e8f0",
    "grid.linewidth": 0.6,
    "legend.frameon": False,
    "svg.fonttype": "path",
    "mathtext.fontset": "cm",
})

COL = dict(heli="#2b6cb0", coax="#2f855a", quad="#dd6b20", quad5="#b7791f", hex="#805ad5", plate="#4a5568",
           meas="#c53030", grey="#718096")
SEG = [("P_ind", "Induced (moving the air)", "#4c78a8"),
       ("P_prof", "Profile (blade drag)", "#72b7b2"),
       ("P_drive_loss", "Motor + ESC losses", "#e9c46a"),
       ("P_tail", "Tail rotor", "#e45756"),
       ("P_ripple", "Cyclic ripple (I²R)", "#b279a2"),
       ("P_av", "Avionics", "#a0aec0")]
W_FULL = 6.85


def _save(fig, path):
    fig.savefig(path, format="svg", bbox_inches="tight", pad_inches=0.03)
    plt.close(fig)


# ---------------------------------------------------------------------------- 1: power loading vs disk loading
def fig_pl_dl(R, path):
    fig, ax = plt.subplots(figsize=(W_FULL, 3.05))
    dl = np.logspace(math.log10(18), math.log10(220), 300)

    def gpw(d, fm_eta):
        p_e = (M.DOWNLOAD * M.W) ** 1.5 / (fm_eta * np.sqrt(2 * M.RHO * M.W / d))
        return M.MASS * 1000 / p_e

    for fm_eta, ls, c, lab in ((1.0, ":", "#a0aec0", "ideal rotor, ideal motor (FM = η = 1)"),
                               (0.60 * 0.80, "-", "#4a5568", "FM 0.60 × η 0.80 (large rotor, 40xx motor)"),
                               (0.53 * 0.77, "--", "#4a5568", "FM 0.53 × η 0.77 (small props, 22xx motors)")):
        ax.plot(dl, gpw(dl, fm_eta), ls, color=c, lw=1.1, label=lab)
    pts = [("coax_same", "Coaxial bicopter", COL["coax"], "s", (-8, 2), "right"),
           ("heli", "Helicopter (rotor + tail)", COL["heli"], "o", (-8, 2), "right"),
           ("quad_area", "Quad 4 × 8.5″ (same disk area)", COL["quad"], "^", (-8, -4), "right"),
           ("quad_foot", "Quad 4 × 7.0″ (same footprint)", COL["quad"], "v", (2, -11), "left"),
           ("heli_foot_c", "Helicopter, same footprint", COL["heli"], "P", (6, 12), "left"),
           ("quad5", "Quad 4 × 5″", COL["quad5"], "D", (6, -9), "left")]
    for key, lab, c, mk, off, ha in pts:
        x, y = R[key]["DL"], R[key]["gpw"]
        ax.plot(x, y, mk, color=c, ms=5.5, zorder=4)
        ax.annotate(lab, (x, y), xytext=off, textcoords="offset points", fontsize=6.8, color=c, va="center", ha=ha)
    ax.set_xscale("log")
    ax.set_xticks([20, 30, 40, 60, 80, 100, 150, 200])
    ax.get_xaxis().set_major_formatter(matplotlib.ticker.ScalarFormatter())
    ax.set_xlim(18, 220)
    ax.set_ylim(0, 24)
    ax.set_xlabel("Disk loading  W / A  (N/m²)   → smaller rotor area for the same weight")
    ax.set_ylabel("Power loading (grams lifted per watt)")
    ax.legend(loc="upper right", fontsize=6.8)
    _save(fig, path)


# ---------------------------------------------------------------------------- 2: packing in the same footprint
def fig_packing(path):
    fig, axs = plt.subplots(1, 4, figsize=(W_FULL * 0.82, 1.85))
    rf = M.D_FOOT / 2

    def base(ax, title):
        ax.add_patch(Circle((0, 0), rf, fill=False, ls=(0, (3, 2)), lw=0.8, ec="#4a5568"))
        ax.set_xlim(-rf * 1.06, rf * 1.06)
        ax.set_ylim(-rf * 1.06, rf * 1.06)
        ax.set_aspect("equal")
        ax.axis("off")
        ax.set_title(title, fontsize=7.0, fontweight="semibold", pad=2)

    def disk(ax, x, y, r, c):
        ax.add_patch(Circle((x, y), r, fc=c, alpha=0.28, ec=c, lw=0.9))
        ax.plot(x, y, ".", color=c, ms=2)

    ax = axs[0]
    base(ax, "Coaxial bicopter\n100 % of the circle")
    disk(ax, 0, 0, rf * 0.995, COL["coax"])
    ax.text(0, 0, "two rotors,\none above\nthe other", ha="center", va="center", fontsize=6.2, color="#22543d")

    ax = axs[1]
    base(ax, f"Quad (X)\n{M.PACK['quad (X)'] * 100:.1f} %")
    r = M.R_QUAD_FOOT
    for k in range(4):
        a = math.pi / 4 + k * math.pi / 2
        disk(ax, (rf - r) * math.cos(a), (rf - r) * math.sin(a), r, COL["quad"])

    ax = axs[2]
    base(ax, f"Hexacopter\n{M.PACK['hex'] * 100:.1f} %")
    r = M.R_HEX_FOOT
    for k in range(6):
        a = k * math.pi / 3
        disk(ax, 2 * r * math.cos(a), 2 * r * math.sin(a), r, COL["hex"])

    def heli(ax, lam, rt_frac, title):
        base(ax, title)
        rm = M.D_FOOT / (1 + lam)
        cx = -(lam - 1) * rm / 2
        disk(ax, cx, 0, rm, COL["heli"])
        rt = rt_frac * rm
        lt = lam * rm - rt
        ax.plot([cx, cx + lt], [0, 0], color="#2d3748", lw=1.1)
        ax.add_patch(Rectangle((cx + lt - rt, 0.015 * rf), 2 * rt, 0.05 * rf, fc=COL["heli"], ec=COL["heli"]))

    heli(axs[3], M.LAMBDA_COMPACT, 0.20, f"Helicopter (tail rotor)\n{M.PACK['helicopter, compact tail'] * 100:.0f} %")
    fig.subplots_adjust(wspace=0.05)
    _save(fig, path)


# ---------------------------------------------------------------------------- 3: power breakdown
LAB = {
    "heli": "Helicopter (rotor + tail)",
    "coax_same": "Coaxial bicopter",
    "quad_area": "Quad 4 × 8.5″",
    "hex_area": "Hex 6 × 6.9″",
    "coax_foot": "Coaxial bicopter",
    "heli_foot_c": "Helicopter (rotor + tail)",
    "quad_foot": "Quad 4 × 7.0″",
    "hex_foot": "Hex 6 × 5.7″",
}


def fig_breakdown(R, path):
    groups = [("(a) Same projected disk area: 0.146 m², disk loading 41 N/m²",
               ["coax_same", "heli", "quad_area", "hex_area"]),
              ("(b) Same overall size: everything inside a 431 mm circle",
               ["coax_foot", "heli_foot_c", "quad_foot", "hex_foot"])]
    fig, axs = plt.subplots(2, 1, figsize=(W_FULL, 3.3), sharex=True, gridspec_kw=dict(hspace=0.45))
    for ax, (title, keys) in zip(axs, groups):
        y = np.arange(len(keys))[::-1]
        for yi, k in zip(y, keys):
            left = 0.0
            for field, _, col in SEG:
                v = R[k][field]
                if v > 0.05:
                    ax.barh(yi, v, left=left, color=col, height=0.64, edgecolor="white", lw=0.6)
                    left += v
            ax.text(left + 1.2, yi, f"{R[k]['P_e']:.1f} W   {R[k]['gpw']:.1f} g/W   {R[k]['endurance_min']:.1f} min",
                    va="center", fontsize=6.9, color="#1a202c")
        ax.set_yticks(y)
        ax.set_yticklabels([LAB[k] for k in keys], fontsize=7.2)
        ax.set_title(title, loc="left", fontsize=8)
        ax.grid(axis="y", visible=False)
        ax.set_xlim(0, 120)
    axs[1].set_xlabel("Battery power in hover (W) for 610 g; minutes = hover time on 17.8 Wh")
    handles = [Patch(color=c, label=lab) for f, lab, c in SEG if f != "P_ripple"]
    axs[0].legend(handles=handles, loc="lower right", ncol=3, fontsize=6.6, bbox_to_anchor=(1.0, 1.13))
    _save(fig, path)


# ---------------------------------------------------------------------------- 4: Reynolds number and speed response
def fig_scale(R, path):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(W_FULL, 2.75), gridspec_kw=dict(wspace=0.32))
    d = np.linspace(90, 460, 200)
    ratio_h = M.P0_H / M.P_IDEAL_H
    for n, ls, lab in ((M.N_RE, "-", r"$C_{d0} \propto Re^{-0.5}$ (laminar-like)"),
                       (M.N_RE_LO, "--", r"$C_{d0} \propto Re^{-0.2}$ (turbulent-like)")):
        fm = 1 / (M.KAPPA + ratio_h * (d / 431.0) ** (-n))
        a1.plot(d, fm, ls, color=COL["heli"], lw=1.2, label=lab)
    for dd, lab in ((127, "5″"), (178.6, "7″"), (215.5, "8.5″"), (431, "431 mm")):
        a1.axvline(dd, color="#cbd5e0", lw=0.8, zorder=0)
        a1.text(dd, 0.663, lab, ha="center", va="bottom", fontsize=6.6, color="#4a5568")
    a1.set_xlabel("Rotor diameter (mm) at the same disk loading and tip speed")
    a1.set_ylabel("Figure of merit FM")
    a1.set_ylim(0.40, 0.66)
    a1.set_title("(a) Smaller rotors are less efficient (low Re)", loc="left", pad=12)
    a1.legend(loc="lower right", fontsize=6.6)

    tau_h = M.rotor_time_constant()
    rr = np.linspace(0.045, 0.17, 60)
    gp, tau = [], []
    for r in rr:
        c = M.config("q", 4, r)
        gp.append(c["gpw"])
        tau.append(tau_h * (r / M.R_H) ** 2 * math.sqrt(M.T_REQ / (M.T_REQ / 4)))
    tau = np.array(tau) * 1000
    a2.plot(tau, gp, "-", color=COL["quad"], lw=1.4, label="610 g quad, prop size varied")
    for r_in in (5, 7, 8.5, 10, 12):
        r = r_in * 0.0254 / 2
        c = M.config("q", 4, r)
        t = tau_h * (r / M.R_H) ** 2 * 2 * 1000
        a2.plot(t, c["gpw"], "o", color=COL["quad"], ms=3.5)
        a2.annotate(f"{r_in:g}″", (t, c["gpw"]), xytext=(3, -8), textcoords="offset points", fontsize=6.4,
                    color=COL["quad"])
    for key, lab, c in (("coax_same", "coaxial bicopter", COL["coax"]), ("heli", "helicopter", COL["heli"])):
        a2.axhline(R[key]["gpw"], color=c, lw=1.1, ls="-")
        a2.text(10.8, R[key]["gpw"] + 0.12, f"{lab} (blade-pitch control)", fontsize=6.5, color=c, va="bottom")
    a2.axvline(tau_h * 1000, color="#a0aec0", ls=":", lw=1)
    a2.text(tau_h * 1000 * 1.04, 6.2, "single 431 mm\nrotor", fontsize=6.3, color="#4a5568")
    a2.set_xscale("log")
    a2.set_xticks([10, 20, 50, 100, 200])
    a2.get_xaxis().set_major_formatter(matplotlib.ticker.ScalarFormatter())
    a2.set_xlim(10, 260)
    a2.set_ylim(5.5, 12.5)
    a2.set_xlabel("Rotor-speed time constant τ (ms), slower →")
    a2.set_ylabel("Power loading (g/W)")
    a2.set_title("(b) Multirotors trade efficiency for response", loc="left", pad=12)
    _save(fig, path)


# ---------------------------------------------------------------------------- 6: swashplate vs swashplateless
def fig_swash(R, path):
    fig, ax = plt.subplots(figsize=(W_FULL, 3.15))
    u = np.linspace(0, 650, 300)
    ctrl = M.A_CTRL_RMS

    def pless(uu, rs=M.R_SIGMA, share=1.0, base=None):
        base = R["heli"]["P_e"] if base is None else base
        return base + share * M.ripple_coeff(r_sigma=rs) * (uu ** 2 + ctrl ** 2)

    ax.fill_between(u, pless(u, M.R_SIGMA_HI), pless(u, M.R_SIGMA_LO), color=COL["heli"], alpha=0.13, lw=0)
    ax.plot(u, pless(u), color=COL["heli"], lw=1.6, label="Swashplateless helicopter (band: R$_\\Sigma$ 0.15–0.30 Ω)")
    ax.fill_between(u, R["sp_plate_lo"]["P_e"], R["sp_plate_hi"]["P_e"], color=COL["plate"], alpha=0.12, lw=0)
    ax.axhline(R["sp_plate"]["P_e"], color=COL["plate"], lw=1.4,
               label="Swashplate helicopter: +30 g (20–40 g) and 1 W of servos, trim costs nothing")
    cb = R["coax_same"]["P_e"]
    ax.plot(u, pless(u, share=0.5, base=cb), color=COL["coax"], lw=1.4,
            label="Swashplateless coaxial (trim shared by both rotors)")
    ax.axhline(R["quad_area"]["P_e"], color=COL["quad"], lw=1.0, ls="--", label="Quad 4 × 8.5″ (same disk area)")
    ax.axhline(R["quad_foot"]["P_e"], color=COL["quad"], lw=1.0, ls=":", label="Quad 4 × 7.0″ (same footprint)")
    ax.axvspan(520, 650, color="#fed7d7", alpha=0.55, lw=0)
    ax.text(585, 182, "cyclic limit\nnearly used up", ha="center", va="top", fontsize=6.6, color="#9b2c2c")
    ax.set_xlim(0, 650)
    ax.set_ylim(45, 190)
    ax.set_xlabel("Steady cyclic trim needed for the CG offset, û (ESC command units, 6S)   —   grows linearly with the CG offset")
    ax.set_ylabel("Battery power in hover (W)")
    top = ax.secondary_xaxis("top", functions=(lambda x: x / M.CYC_LIMIT * 100, lambda p: p * M.CYC_LIMIT / 100))
    top.set_xlabel("% of the cyclic amplitude limit (650 units)", fontsize=7.2)
    top.tick_params(labelsize=7)
    ax.legend(loc="upper left", fontsize=6.7)
    _save(fig, path)


# ---------------------------------------------------------------------------- 7: persistent hover mission
def fig_mission(ms, path):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(W_FULL, 2.45), gridspec_kw=dict(wspace=0.65))
    short = {"coax_sp_less_bal": "Coaxial, swashplateless", "sp_plate": "Helicopter, swashplate",
             "sp_less_bal": "Helicopter, swashplateless", "quad_area": "Quad 8.5″ (same area)",
             "quad_foot": "Quad 7.0″ (same size)", "flown": "Prototype as flown"}
    cols = {"coax_sp_less_bal": COL["coax"], "sp_plate": COL["plate"], "sp_less_bal": COL["heli"],
            "quad_area": COL["quad"], "quad_foot": COL["quad5"], "flown": COL["meas"]}
    y = np.arange(len(ms))[::-1]
    for yi, m in zip(y, ms):
        a1.barh(yi, m["t_e"], color=cols[m["key"]], height=0.6)
        a1.text(m["t_e"] + 0.3, yi, f"{m['t_e']:.1f} min", va="center", fontsize=6.8)
        a2.barh(yi, m["sorties_day"], color=cols[m["key"]], height=0.6)
        a2.text(m["sorties_day"] + 1.5, yi, f"{m['sorties_day']:.0f}", va="center", fontsize=6.8)
    for a in (a1, a2):
        a.set_yticks(y)
        a.set_yticklabels([short[m["key"]] for m in ms], fontsize=7)
        a.grid(axis="y", visible=False)
    a1.set_xlim(0, 24)
    a2.set_xlim(0, 135)
    a1.set_xlabel(f"Hover time on the same {M.E_USABLE_WH:.1f} Wh (min)")
    a2.set_xlabel("Take-off/landing cycles per day for 24/7 presence")
    a1.set_title("(a) Endurance", loc="left")
    a2.set_title("(b) Battery swaps per day", loc="left")
    _save(fig, path)


# ---------------------------------------------------------------------------- 8: cost per flight hour
def fig_cost(path):
    fig, ax = plt.subplots(figsize=(W_FULL, 2.6))
    life = np.logspace(0, 3, 200)
    ref = np.array([M.cost_per_hour("sp_less_bal", L) for L in life])
    for key, lab, c, ls in (("sp_less_bal", "Helicopter, swashplateless (reference)", COL["heli"], "-"),
                            ("sp_plate", "Helicopter, swashplate", COL["plate"], "-"),
                            ("coax_sp_less_bal", "Coaxial bicopter, swashplateless", COL["coax"], "-"),
                            ("quad_area", "Quad 8.5″ (same disk area)", COL["quad"], "--"),
                            ("quad_foot", "Quad 7.0″ (same size)", COL["quad5"], ":")):
        ax.plot(life, np.array([M.cost_per_hour(key, L) for L in life]) / ref, ls, color=c, lw=1.5, label=lab)
    x = M.cost_crossover("coax_sp_less_bal", "sp_less_bal")
    ax.axvline(x, color="#a0aec0", lw=0.8, ls=":")
    ax.text(x * 1.07, 1.30, f"coaxial cheapest\nbeyond ~{x:.0f} h", fontsize=6.6, color="#4a5568")
    ax.axvspan(1, 20, color="#ebf8ff", alpha=0.8, lw=0)
    ax.text(1.15, 0.83, "short life / expendable", fontsize=6.6, color="#2c5282")
    ax.set_xscale("log")
    ax.set_xlim(1, 1000)
    ax.set_ylim(0.8, 1.42)
    ax.set_xlabel("Service life of the airframe (flight hours)")
    ax.set_ylabel("Cost per flight hour\nrelative to the swashplateless heli")
    ax.get_xaxis().set_major_formatter(matplotlib.ticker.ScalarFormatter())
    ax.legend(loc="lower left", fontsize=6.7, ncol=3, bbox_to_anchor=(0.0, 1.01))
    _save(fig, path)


# ---------------------------------------------------------------------------- 9: reliability
def fig_reliability(path):
    fig, ax = plt.subplots(figsize=(W_FULL, 1.9))
    items = [("sp_less_bal", "Helicopter, swashplateless", COL["heli"]),
             ("coax_sp_less_bal", "Coaxial bicopter, swashplateless", COL["coax"]),
             ("quad_area", "Quadcopter", COL["quad"]),
             ("sp_plate", "Helicopter, swashplate", COL["plate"])]
    y = np.arange(len(items))[::-1]
    for yi, (key, lab, c) in zip(y, items):
        v = M.rel_units(key)
        ax.barh(yi, v, color=c, height=0.58)
        if key == "sp_plate":
            lo, hi = M.rel_units(key, M.SERVO_K_LO), M.rel_units(key, M.SERVO_K_HI)
            ax.errorbar(v, yi, xerr=[[v - lo], [hi - v]], fmt="none", ecolor="#1a202c", capsize=3, lw=0.9)
        ax.text(v + 0.25 if key != "sp_plate" else M.rel_units(key, M.SERVO_K_HI) + 0.3, yi,
                f"{v:.1f}  ({v / M.rel_units('quad_area'):.2f} × quad)", va="center", fontsize=6.8)
    ax.set_yticks(y)
    ax.set_yticklabels([lab for _, lab, _ in items], fontsize=7)
    ax.grid(axis="y", visible=False)
    ax.set_xlim(0, 19)
    ax.set_xlabel("Failure rate of the flight-critical propulsion/control parts (units of one motor's rate)")
    _save(fig, path)


def make_all(R, outdir):
    outdir = Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    fig_pl_dl(R, outdir / "fig1_pl_dl.svg")
    fig_packing(outdir / "fig2_packing.svg")
    fig_breakdown(R, outdir / "fig3_breakdown.svg")
    fig_scale(R, outdir / "fig4_scale.svg")
    fig_swash(R, outdir / "fig5_swash.svg")
    fig_mission(M.missions(), outdir / "fig6_mission.svg")
    fig_cost(outdir / "fig7_cost.svg")
    fig_reliability(outdir / "fig8_reliability.svg")


if __name__ == "__main__":
    make_all(M.BASE, Path(__file__).resolve().parent / "build")
    print("figures written")
