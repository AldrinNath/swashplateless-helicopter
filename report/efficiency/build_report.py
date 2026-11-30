"""Builds report/rotorcraft_hover_efficiency.pdf: model -> figures -> equations -> HTML -> PDF (Edge headless).

Run from anywhere:  python build_report.py
Every number in the text comes from model.py, so changing an input there and re-running keeps it consistent.
"""

import math
import subprocess
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import figures  # noqa: E402
import model as M  # noqa: E402

HERE = Path(__file__).resolve().parent
BUILD = HERE / "build"
EQDIR = BUILD / "eq"
HTML = BUILD / "report.html"
PDF = HERE.parent / "rotorcraft_hover_efficiency.pdf"
EDGE = Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")

R = M.BASE


# ----------------------------------------------------------------------------- helpers
def f(x, d=1):
    return f"{x:.{d}f}"


def rel(a, b):
    return (a / b - 1) * 100


def sgn(x, d=0):
    return f"{x:+.{d}f}".replace("-", "\u2212")


def rng(vals, d=0):
    lo, hi = min(vals), max(vals)
    return f"{sgn(lo, d)} \u2026 {sgn(hi, d)} %"


_eqn = [0]
N = {}          # equation numbers by name, for cross-references


def eq(name, tex, label=True, size=12.3):
    EQDIR.mkdir(parents=True, exist_ok=True)
    plt.rcParams["mathtext.fontset"] = "cm"
    fig = plt.figure(figsize=(0.01, 0.01))
    fig.text(0, 0, f"${tex}$", fontsize=size)
    out = EQDIR / f"{name}.svg"
    fig.savefig(out, format="svg", bbox_inches="tight", pad_inches=0.02, transparent=True)
    plt.close(fig)
    num = ""
    if label:
        _eqn[0] += 1
        N[name] = _eqn[0]
        num = f'<span class="num">({_eqn[0]})</span>'
    return f'<div class="eq"><img src="eq/{name}.svg" alt="equation">{num}</div>'


def table(head, rows, cls="", widths=None):
    h = "".join(f"<th>{c}</th>" for c in head)
    cols = ""
    if widths:
        cols = "<colgroup>" + "".join(f'<col style="width:{w}">' for w in widths) + "</colgroup>"
    body = "".join("<tr>" + "".join(f"<td>{c}</td>" for c in r) + "</tr>" for r in rows)
    return f'<table class="{cls}">{cols}<thead><tr>{h}</tr></thead><tbody>{body}</tbody></table>'


def fig(n, src, caption, width="100%"):
    return (f'<figure><img src="{src}" style="width:{width}">'
            f'<figcaption><b>Figure {n}.</b> {caption}</figcaption></figure>')


# ----------------------------------------------------------------------------- numbers used in the text
H, CS, QA, HA = R["heli"], R["coax_same"], R["quad_area"], R["hex_area"]
QF, HXF, HFC, Q5 = R["quad_foot"], R["hex_foot"], R["heli_foot_c"], R["quad5"]
SPB, SPX, SPP, CSB = R["sp_less_bal"], R["sp_less_ex"], R["sp_plate"], R["coax_sp_less_bal"]
S = R["sens"]
TAU = M.rotor_time_constant()
TAIL_PCT = 100 * H["P_tail"] / (H["P_shaft"] / M.ETA_MAIN)
DV = M.EX_TRIM / M.DSHOT_SPAN * M.V_BATT_FLIGHT
DI = DV / M.R_SIGMA
DQ = M.KT_MAIN * DI
EX_PCT = M.EX_TRIM / M.CYC_LIMIT * 100
MS = M.missions()
MSD = {m["key"]: m for m in MS}
X_COAX_HELI = M.cost_crossover("coax_sp_less_bal", "sp_less_bal")
X_COAX_QF = M.cost_crossover("coax_sp_less_bal", "quad_foot")

heli_vs_quad = [rel(H["P_e"], QA["P_e"]), rel(S["heli"]["eta_equal"], S["quad_area"]["eta_equal"]),
                rel(S["heli"]["n02"], S["quad_area"]["n02"]), rel(S["heli"]["both"], S["quad_area"]["both"])]
coax_vs_quad = [rel(CS["P_e"], QA["P_e"]), rel(S["coax_same"]["eta_equal"], S["quad_area"]["eta_equal"]),
                rel(S["coax_same"]["n02"], S["quad_area"]["n02"]), rel(S["coax_same"]["both"], S["quad_area"]["both"]),
                rel(S["coax_same"]["kcoax_lo"], QA["P_e"]), rel(S["coax_same"]["kcoax_hi"], QA["P_e"])]
coax_vs_qf = [rel(CS["P_e"], QF["P_e"]), rel(S["coax_same"]["eta_equal"], S["quad_foot"]["eta_equal"]),
              rel(S["coax_same"]["n02"], S["quad_foot"]["n02"]), rel(S["coax_same"]["both"], S["quad_foot"]["both"]),
              rel(S["coax_same"]["kcoax_lo"], QF["P_e"]), rel(S["coax_same"]["kcoax_hi"], QF["P_e"])]
BLADE_PCT = 100 * 0.030 / M.MASS          # two extra blades (~30 g) as a share of the all-up mass


# ----------------------------------------------------------------------------- CSS
CSS = """
@page { size: A4; margin: 15mm 16mm 16mm 16mm;
  @bottom-center { content: counter(page) " / " counter(pages); font: 7.5pt "Segoe UI", sans-serif; color: #718096; } }
* { -webkit-print-color-adjust: exact; print-color-adjust: exact; }
html { font-size: 10pt; }
body { font-family: Cambria, Georgia, serif; font-size: 10pt; line-height: 1.40; color: #1a202c; margin: 0; }
h1 { font-family: "Segoe UI Semibold", "Segoe UI", sans-serif; font-weight: 600; font-size: 19pt; line-height: 1.15;
     color: #1a365d; margin: 0 0 4pt 0; }
.sub { font-family: "Segoe UI", sans-serif; font-size: 10.5pt; color: #2c5282; margin: 0 0 6pt 0; line-height: 1.3; }
.meta { font-family: "Segoe UI", sans-serif; font-size: 8pt; color: #718096; margin-bottom: 10pt;
        border-bottom: 1px solid #cbd5e0; padding-bottom: 6pt; }
h2 { font-family: "Segoe UI Semibold", "Segoe UI", sans-serif; font-weight: 600; font-size: 12.5pt; color: #1a365d;
     margin: 15pt 0 5pt 0; padding-bottom: 2pt; border-bottom: 1px solid #cbd5e0; break-after: avoid; }
h3 { font-family: "Segoe UI Semibold", "Segoe UI", sans-serif; font-weight: 600; font-size: 10.3pt; color: #2a4365;
     margin: 10pt 0 3pt 0; break-after: avoid; }
p { margin: 0 0 6pt 0; text-align: justify; hyphens: auto; }
ul, ol { margin: 2pt 0 6pt 0; padding-left: 16pt; }
li { margin: 1.5pt 0; }
.summary { background: #f0f5fb; border-left: 3pt solid #2b6cb0; padding: 7pt 11pt 4pt 11pt; margin: 4pt 0 8pt 0; }
.summary h3 { margin-top: 2pt; }
.summary ol { padding-left: 14pt; }
.summary li { margin: 3pt 0; }
.note { background: #fffaf0; border-left: 3pt solid #dd6b20; padding: 6pt 10pt; margin: 6pt 0; font-size: 9.4pt; }
.eq { position: relative; text-align: center; margin: 5pt 0 7pt 0; break-inside: avoid; }
.eq img { vertical-align: middle; }
.eq .num { position: absolute; right: 0; top: 50%; transform: translateY(-50%); font-size: 9.5pt; color: #2d3748; }
figure { margin: 8pt 0 9pt 0; break-inside: avoid; text-align: center; }
figure img { display: block; margin: 0 auto 3pt auto; }
figcaption { font-size: 8.6pt; line-height: 1.32; color: #2d3748; text-align: left; }
table { border-collapse: collapse; width: 100%; font-size: 8.4pt; line-height: 1.25; margin: 4pt 0 3pt 0;
        break-inside: avoid; font-family: "Segoe UI", sans-serif; }
thead th { border-top: 1.2pt solid #2d3748; border-bottom: 0.8pt solid #2d3748; padding: 3pt 4pt; text-align: left;
           font-weight: 600; color: #1a202c; background: #f7fafc; vertical-align: bottom; }
tbody td { padding: 2.2pt 4pt; border-bottom: 0.5pt solid #e2e8f0; vertical-align: top; }
tbody tr:last-child td { border-bottom: 1.2pt solid #2d3748; }
table.num td:not(:first-child), table.num th:not(:first-child) { text-align: right; }
.tcap { font-size: 8.6pt; color: #2d3748; margin: 6pt 0 2pt 0; break-after: avoid; }
.tnote { font-size: 8pt; color: #4a5568; margin: 0 0 8pt 0; }
.good { color: #276749; font-weight: 600; }
.bad { color: #9b2c2c; font-weight: 600; }
.mid { color: #975a16; font-weight: 600; }
.pb { break-before: page; }
.refs li { font-size: 8.8pt; margin: 2pt 0; }
.small { font-size: 8.8pt; }
sub, sup { font-size: 70%; line-height: 0; }
"""


# ----------------------------------------------------------------------------- content
def build_html():
    E = {}
    E["mom"] = eq("mom", r"\dot{m}=\rho A v_i,\qquad T=\dot{m}\,w,\qquad P=\frac{1}{2}\,\dot{m}\,w^{2}\quad\Rightarrow\quad w=2\,v_i")
    E["ideal"] = eq("ideal", r"v_i=\sqrt{\frac{T}{2\rho A}},\qquad P_{\mathrm{ideal}}=T\,v_i=\frac{T^{3/2}}{\sqrt{2\rho A}}")
    E["real"] = eq("real", r"P_{\mathrm{shaft}}=\kappa\,P_{\mathrm{ideal}}+\frac{1}{8}\,\rho A\,V_{\mathrm{tip}}^{3}\,\sigma\,C_{d0},\qquad \mathrm{FM}=\frac{P_{\mathrm{ideal}}}{P_{\mathrm{shaft}}}")
    E["elec"] = eq("elec", r"P_e=\frac{P_{\mathrm{shaft}}}{\eta_d}+P_{\mathrm{tail}}+P_{\mathrm{cyc}}+P_{\mathrm{av}}")
    E["pl"] = eq("pl", r"\frac{T}{P_{\mathrm{shaft}}}=\mathrm{FM}\,\sqrt{\frac{2\rho}{DL}},\qquad DL=\frac{T}{A}")
    E["nrot"] = eq("nrot", r"P_{\mathrm{ideal},N}=N\,\frac{(T/N)^{3/2}}{\sqrt{2\rho A/N}}=\frac{T^{3/2}}{\sqrt{2\rho A}}")
    E["re"] = eq("re", r"Re=\frac{0.75\,V_{\mathrm{tip}}\,c}{\nu}\propto R,\qquad C_{d0}\propto Re^{-n}\quad\Rightarrow\quad P_{0,N}=N^{\,n/2}\,P_{0,1}")
    E["blade"] = eq("blade", r"S_b=\sigma A:\qquad V_{\mathrm{tip}}^{2}=\frac{T}{\rho\,S_b\,(C_T/\sigma)},\qquad P_{\mathrm{ideal}}=\frac{T^{3/2}\,\sqrt{\sigma}}{\sqrt{2\rho\,S_b}}")
    E["pack"] = eq("pack", r"d=\frac{D_f}{1+\sqrt{2}},\qquad \frac{A_{\mathrm{quad}}}{A_{\mathrm{circle}}}=\frac{4}{(1+\sqrt{2})^{2}}=0.686,\qquad \frac{P_{\mathrm{quad}}}{P_{\mathrm{single}}}\approx\sqrt{\frac{1}{0.686}}=1.21")
    E["tau"] = eq("tau", r"\tau=\frac{J}{K_t^{2}/R_{\Sigma}+2\,Q/\Omega}\qquad\propto\qquad\frac{R^{2}}{\sqrt{T}}\quad\mathrm{(similar\ rotors\ and\ motors)}")
    E["tail"] = eq("tail", r"T_t=\frac{Q}{l_t}=\frac{P_{\mathrm{shaft}}}{\Omega\,l_t},\qquad \frac{P_t}{P_{\mathrm{shaft}}}=\frac{1}{\mathrm{FM}_t\,(\Omega\,l_t)^{3/2}}\,\sqrt{\frac{P_{\mathrm{shaft}}}{2\rho A_t}}")
    E["coax1"] = eq("coax1", r"T_l=\dot{m}_l\,w-\dot{m}_u\,(2v_u),\qquad P_l=\frac{1}{2}\dot{m}_l\,w^{2}-\frac{1}{2}\dot{m}_u\,(2v_u)^{2}=T_l\,(v_u+v_l)")
    E["coax2"] = eq("coax2", r"\kappa_{\mathrm{int}}=\frac{P_u+P_l}{2\,P_{\mathrm{iso}}}=1.281\quad\Rightarrow\quad P_{\mathrm{coax}}=\frac{1.281}{\sqrt{2}}\,P_{\mathrm{single}}=0.906\,P_{\mathrm{single}}")
    E["coax3"] = eq("coax3", r"\Omega_{\mathrm{coax}}=\frac{\Omega}{\sqrt{2}},\qquad \frac{P_{0,\mathrm{coax}}}{P_{0}}=2\left(\frac{1}{\sqrt{2}}\right)^{3}\frac{C_{d0}(Re/\sqrt{2})}{C_{d0}(Re)}=0.71\cdot2^{\,n/2}")
    E["trim"] = eq("trim", r"M=W\,x_{cg},\qquad \Delta\theta=\frac{16}{a}\,\frac{C_T}{\sigma}\,\frac{x_{cg}}{R}")
    E["ripple"] = eq("ripple", r"\Delta V=\frac{\hat{u}}{1999}\,V_b,\qquad \Delta I\approx\frac{\Delta V}{R_{\Sigma}},\qquad P_{\mathrm{cyc}}=\frac{1}{2}\,R_{\Sigma}\,\Delta I^{2}=\frac{\Delta V^{2}}{2R_{\Sigma}}=\frac{\Delta Q^{2}}{2K_m^{2}}")
    E["prop"] = eq("prop", r"P_{\mathrm{cyc}}\;\propto\;\hat{u}^{2}\;\propto\;x_{cg}^{2}")
    E["mass"] = eq("mass", r"\frac{\Delta P}{P}\approx\frac{3}{2}\,\frac{\Delta m}{m}")
    E["end"] = eq("end", r"t_e=\frac{E_{\mathrm{usable}}}{P_e},\qquad n_{\mathrm{day}}=\frac{24\,\mathrm{h}}{t_e}")
    E["cost"] = eq("cost", r"C_h(L)=\frac{C_{\mathrm{acq}}}{L}+\frac{60}{t_e}\,(c_{\mathrm{batt}}+c_{\mathrm{swap}})+c_{\mathrm{maint}}+P_e\,c_{\mathrm{kWh}}")
    E["rel"] = eq("rel", r"\lambda_{\mathrm{sys}}=\sum_i\,\lambda_i,\qquad R_{\mathrm{mission}}(t)=e^{-\lambda_{\mathrm{sys}}\,t}")

    out = []
    a = out.append

    # ------------------------------------------------------------------ title + summary
    a(f"""
<h1>Which rotorcraft hovers most efficiently?</h1>
<div class="sub">Helicopter, coaxial bicopter and multirotor compared with first-order physics &mdash;
and when a swashplate or a swashplateless rotor is the better choice</div>
<div class="meta">Technical note &middot; 20 November 2026 &middot;
Reference vehicle: {M.MASS * 1000:.0f} g all-up mass, {M.R_H * 2000:.0f} mm rotor, hover at {M.RPM_H:.0f} rpm &middot;
Every number is computed by <i>model.py</i> (inputs in Appendix A)</div>

<div class="summary">
<h3>Question</h3>
<p>For missions that are mostly hover (little agility), is a helicopter-type vehicle more efficient than a multirotor
("drone") of comparable size? And when should the cyclic pitch come from a swashplate, and when from a swashplateless
(torque-modulated) rotor?</p>
<h3>Answer in six points</h3>
<ol>
<li><b>Hover power is set by the area of air the vehicle pushes</b> &mdash; its rotor disk area, which plays the role of
a wing's span: <i>P</i> = <i>T</i><sup>3/2</sup>/(FM&radic;(2&rho;<i>A</i>)). Halving the disk loading
<i>T</i>/<i>A</i> cuts the power by &radic;2 (Eq. {N['pl']}).</li>
<li><b>Same disk area</b> ({M.A_H:.3f} m&sup2;): the ideal power is identical for one or many rotors. With real losses
the single-rotor helicopter and a 4&nbsp;&times;&nbsp;8.5&Prime; quadcopter tie ({f(H['P_e'])} W vs {f(QA['P_e'])} W;
{rng(heli_vs_quad)} over the sensitivity cases): the tail rotor ({TAIL_PCT:.0f} %) uses up the advantage of one large
rotor. The <b>coaxial bicopter</b>, with the same blades on both rotors and no tail rotor, needs
{abs(max(coax_vs_quad)):.0f}&ndash;{abs(min(coax_vs_quad)):.0f} % less power than the quad ({f(CS['P_e'])} W).</li>
<li><b>Same overall size</b> (431 mm circle): a quadcopter's propellers fill only 69 % of the circle, a coaxial
bicopter 100 %. The bicopter needs <b>{abs(max(coax_vs_qf)):.0f}&ndash;{abs(min(coax_vs_qf)):.0f} % less power</b>
({f(CS['P_e'])} W vs {f(QF['P_e'])} W): about {100 * (QF['P_e'] / CS['P_e'] - 1):.0f} % longer hover on the same battery.</li>
<li><b>Multirotors cannot just use bigger rotors.</b> They steer by changing rotor speed, and the speed-response time grows
as <i>R</i>&sup2;/&radic;<i>T</i> (Eq. {N['tau']}). Helicopters and bicopters steer with blade pitch, so they can keep one large,
slow, efficient rotor. Hover-dominated tasks therefore favour helicopter-type layouts, and agile tasks favour multirotors.</li>
<li><b>Swashplate vs swashplateless.</b> A swashplate trims an offset centre of gravity (CG) at no power cost. The
swashplateless rotor trims with a once-per-revolution current ripple, whose loss grows with the <i>square</i> of the CG
offset. Balanced, the two are equal within a few percent ({f(SPB['P_e'])} W vs {f(SPP['P_e'])} W; the swashplate carries
~30 g of servos). A CG offset that takes {EX_PCT:.0f} % of the cyclic authority costs the swashplateless rotor about
{f(SPX['P_ripple'], 0)} W extra.</li>
<li><b>Missions.</b> Persistent hover (network nodes, local-positioning beacons, radio relays): coaxial bicopter, swashplateless
when the payload CG is fixed. Expendable or short-life vehicles: swashplateless (fewest parts, cheapest of the large-rotor
layouts, no servos). Payload CG that changes in flight: swashplate. Agile flight or surviving a motor failure: multirotor.</li>
</ol>
<p class="small"><i>Scope:</i> steady hover, same all-up mass for every layout, first-order physics with the stated
corrections. Where the physics does <b>not</b> support a "helicopters are better" statement (point 2, single rotor vs
quad at equal disk area), this note says so.</p>
</div>
""")

    # ------------------------------------------------------------------ 1
    a(f"""
<h2>1&nbsp;&nbsp;What "wing area" means for a hovering rotorcraft</h2>
<p>A wing makes lift by deflecting the air it meets, and its induced drag falls as the span grows, because a longer span
deflects more air more gently. A hovering rotor works the same way: it accelerates a column of air downward, and the size
of that column &mdash; the <b>disk area</b> <i>A</i> swept by the blades &mdash; plays the role of the span. The blade
planform area <i>S</i><sub>b</sub> = &sigma;<i>A</i> (&sigma; = solidity, blade area per disk area) plays the role of
the wing area: it limits how much lift the blades can carry at a given tip speed.</p>
<p>"Same size" can therefore mean three different things, and all three are compared here, always at the same weight
({M.MASS * 1000:.0f} g) and in steady hover:</p>
<ol>
<li>the same <b>projected disk area</b> &mdash; the same amount of air handled (Section 3);</li>
<li>the same <b>blade area</b> &mdash; the literal "wing area" (Section 3.3);</li>
<li>the same <b>overall size</b> &mdash; the vehicle must fit the same circle (Section 4).</li>
</ol>
<p class="tcap"><b>Table 1.</b> Base-case values of the reference vehicle (all inputs are listed in Appendix A).</p>
""")
    a(table(["Quantity", "Symbol", "Value", "Source"], [
        ["All-up mass, weight", "<i>m</i>, <i>W</i>", f"{M.MASS:.3f} kg, {M.W:.2f} N", "reference vehicle"],
        ["Rotor thrust in hover (5 % download on fuselage and boom)", "<i>T</i>", f"{M.T_REQ:.2f} N", "assumed 5 %"],
        ["Rotor radius, disk area, disk loading", "<i>R</i>, <i>A</i>, <i>DL</i>",
         f"{M.R_H:.4f} m, {M.A_H:.4f} m&sup2;, {M.W / M.A_H:.1f} N/m&sup2;", "reference vehicle"],
        ["Hover speed, tip speed", "&Omega;, <i>V</i><sub>tip</sub>", f"{M.RPM_H:.0f} rpm ({M.OMEGA_H:.0f} rad/s), {M.VT_H:.1f} m/s",
         "reference vehicle"],
        ["Solidity, mean chord (2 blades)", "&sigma;, <i>c</i>", f"{M.SIGMA:.3f}, {M.CHORD_H * 1000:.0f} mm", "assumed"],
        ["Blade loading (mean lift coefficient 6<i>C</i><sub>T</sub>/&sigma;)", "<i>C</i><sub>T</sub>/&sigma;",
         f"{M.CT_SIGMA:.3f} ({6 * M.CT_SIGMA:.2f})", "from hover at 3100 rpm"],
        ["Induced power factor", "&kappa;", f"{M.KAPPA:.2f}", "typical [1]"],
        ["Figure of merit of the 431 mm rotor", "FM", f"{M.FM_H:.2f} &rarr; <i>C</i><sub>d0</sub> = {M.CD0_H:.4f} at Re = {M.RE_H / 1e4:.1f}&times;10<sup>4</sup>",
         "assumed; typical of small rotors [9]"],
        ["Motor + ESC efficiency: 40xx class / 22xx class / tail", "&eta;<sub>d</sub>",
         f"{M.ETA_MAIN:.2f} / {M.ETA_SMALL:.2f} / {M.ETA_TAIL:.2f}", "assumed"],
        ["Air density, kinematic viscosity", "&rho;, &nu;", f"{M.RHO:.2f} kg/m&sup3;, 1.5&times;10<sup>&minus;5</sup> m&sup2;/s", "standard"],
        ["Avionics", "<i>P</i><sub>av</sub>", f"{M.P_AVIONICS:.0f} W", "assumed"],
    ], widths=["44%", "13%", "26%", "17%"]))

    # ------------------------------------------------------------------ 2
    a(f"""
<h2>2&nbsp;&nbsp;Hover power from momentum theory</h2>
<p>Treat the rotor as an actuator disk that accelerates air from rest to the far-wake velocity <i>w</i>. Conservation of
mass, momentum and energy through the disk give</p>
{E['mom']}
<p>so the induced velocity at the disk and the ideal power are</p>
{E['ideal']}
<p>A real rotor needs more. Non-uniform inflow and tip losses raise the induced part by &kappa; &asymp; 1.15, and blade
drag adds the profile power (blade-element theory with a mean drag coefficient <i>C</i><sub>d0</sub>):</p>
{E['real']}
<p>The battery then supplies</p>
{E['elec']}
<p>where &eta;<sub>d</sub> is the motor + ESC efficiency, <i>P</i><sub>tail</sub> the tail rotor (single-rotor helicopters
only, Section 6), <i>P</i><sub>cyc</sub> the cyclic loss of a swashplateless rotor (Section 7) and <i>P</i><sub>av</sub>
the avionics. Dividing thrust by power gives the <b>power loading</b>:</p>
{E['pl']}
<p>Equation ({N['pl']}) is the core of the argument: at a given figure of merit, hover efficiency grows with the square root
of the disk area per unit thrust. For the 431 mm reference rotor: <i>v</i><sub>i</sub> = {math.sqrt(M.T_REQ / (2 * M.RHO * M.A_H)):.2f} m/s,
<i>P</i><sub>ideal</sub> = {f(M.P_IDEAL_H)} W, &kappa;<i>P</i><sub>ideal</sub> = {f(M.KAPPA * M.P_IDEAL_H)} W, profile
power {f(M.P0_H)} W, <i>P</i><sub>shaft</sub> = {f(H['P_shaft'])} W (FM {H['FM']:.2f}). With &eta;<sub>d</sub> = {M.ETA_MAIN:.2f},
a {f(H['P_tail'])} W tail rotor and {M.P_AVIONICS:.0f} W of avionics, the battery supplies <b>{f(H['P_e'])} W</b>, i.e.
{f(H['gpw'], 2)} g of aircraft per watt.</p>
""")
    a(fig(1, "fig1_pl_dl.svg",
          "Power loading against disk loading. Lines: Eq. (5) including the motor efficiency, for three values of "
          "FM&middot;&eta;<sub>d</sub> (main rotor only). Points: the configurations computed in Sections 3&ndash;4, "
          "which also include the tail rotor and avionics. Moving right means less rotor area for the same weight."))

    # ------------------------------------------------------------------ 3
    a(f"""
<h2>3&nbsp;&nbsp;Same disk area: one large rotor or several small ones</h2>
<h3>3.1&nbsp;&nbsp;The ideal power does not depend on the number of rotors</h3>
<p><i>N</i> non-overlapping rotors, each carrying <i>T</i>/<i>N</i> on an area <i>A</i>/<i>N</i>, need</p>
{E['nrot']}
<p>To first order, therefore, a quadcopter with the same total disk area as a helicopter needs exactly the same power.
Every real difference comes from second-order effects.</p>
<h3>3.2&nbsp;&nbsp;What does differ</h3>
<ul>
<li><b>Reynolds number.</b> Geometrically similar rotors (same &sigma; and blade loading <i>C</i><sub>T</sub>/&sigma;) at the
same disk loading run at the same tip speed ({M.VT_H:.0f} m/s here), but their chord shrinks with the radius. The blade
Reynolds number therefore falls in proportion, and at Re &asymp; 10<sup>4</sup>&ndash;10<sup>5</sup> airfoil drag rises
steeply:
{E['re']}
Four rotors of half the radius have 15&ndash;41 % more profile power (n = 0.2&ndash;0.5; Fig. 4a).</li>
<li><b>Motor size.</b> One 40xx-class motor at ~55 W is more efficient than four 22xx-class motors at ~15 W each (assumed
{M.ETA_MAIN:.2f} vs {M.ETA_SMALL:.2f}).</li>
<li><b>Tail rotor.</b> A single-rotor helicopter must cancel its rotor torque. Here that costs {f(H['P_tail'])} W, {TAIL_PCT:.1f} %
of the main motor's input (Section 6.1).</li>
<li><b>Coaxial rotors.</b> The bicopter uses the same two-bladed rotor twice, one above the other (Section 6.2). Each rotor
carries half the thrust, so it turns 1/&radic;2 slower ({CS['rpm']:.0f} rpm) at the same blade loading.</li>
<li><b>Download</b> (fuselage, boom or arms in the wake) is taken as 5 % for every layout.</li>
</ul>
<p class="tcap"><b>Table 2.</b> Same projected disk area ({M.A_H:.3f} m&sup2;, disk loading {M.W / M.A_H:.0f} N/m&sup2;), {M.MASS * 1000:.0f} g.
Battery power includes motor losses, tail rotor and avionics.</p>
""")
    rows = []
    for c, name, rot in ((CS, "Coaxial bicopter (same blades on both rotors)", "2 &times; 431 mm"),
                         (H, "Helicopter (rotor + tail)", "431 mm + 5&Prime; tail"),
                         (QA, "Quadcopter", "4 &times; 8.5&Prime;"),
                         (HA, "Hexacopter", "6 &times; 6.9&Prime;")):
        rows.append([name, rot, f"{c['rpm']:.0f}", f"{c['Re'] / 1e3:.0f}k", f"{c['FM']:.2f}", f(c["P_shaft"]),
                     f(c["P_e"]), f(c["gpw"], 2), sgn(rel(c["P_e"], QA["P_e"])) + " %"])
    a(table(["Layout", "Rotors", "rpm", "Re", "FM", "Shaft W", "Battery W", "g/W", "vs quad"], rows, cls="num",
            widths=["31%", "15%", "7%", "7%", "6%", "8%", "9%", "7%", "10%"]))
    a(f"""<p class="tnote">Sensitivity (all drive efficiencies equal 0.785; <i>n</i> = 0.2; both; coaxial factor 0.906&ndash;1.0):
helicopter vs quad {rng(heli_vs_quad)}; coaxial bicopter vs quad {rng(coax_vs_quad)}.</p>
<p><b>Result.</b> At equal disk area (Table 2, Fig. 2a) the single-rotor helicopter and the quadcopter tie within the
accuracy of the model: the helicopter's larger, higher-Reynolds-number rotor and larger motor save about as much as its
tail rotor costs. The coaxial bicopter keeps the large-rotor advantages without the tail rotor, and because it carries the
same blades twice it can turn slower, which lowers the blade drag power (Eq. {N['coax3']}). Its two extra blades
(about 30 g, {BLADE_PCT:.0f} % of the all-up mass, not included here) would add about {1.5 * BLADE_PCT:.0f} % power by
Eq. ({N['mass']}); the bicopter would still need the least power.</p>
""")
    a(fig(2, "fig3_breakdown.svg",
          "Where the hover power goes, for (a) the same projected disk area and (b) the same overall size. Each bar is "
          "split into induced power, blade profile power, motor and ESC losses, tail rotor and avionics. The right-hand "
          f"labels give battery power, power loading and hover time on the same {M.E_USABLE_WH:.1f} Wh."))
    a(f"""
<h3>3.3&nbsp;&nbsp;If "wing area" means blade area</h3>
<p>Hold the blade area <i>S</i><sub>b</sub> = &sigma;<i>A</i> and the blade loading fixed instead. The blades must see the
same dynamic pressure to make the same lift, so the tip speed is fixed and the profile power hardly changes, but the
induced power grows with the solidity:</p>
{E['blade']}
<p>Spreading a given blade area over the largest disk &mdash; long, slender blades &mdash; is the rotor equivalent of a
high-aspect-ratio wing. Helicopter blades have &sigma; &asymp; 0.05&ndash;0.08; multirotor propellers &sigma; &asymp;
0.10&ndash;0.18. For the same blade area, the reference rotor (&sigma; = {M.SIGMA:.3f}) needs &radic;({M.SIGMA:.3f}/0.12) =
{math.sqrt(M.SIGMA / 0.12):.2f} of the induced power of a typical propeller set (&sigma; = 0.12), i.e. about
{100 * (1 - math.sqrt(M.SIGMA / 0.12)):.0f} % less, slightly reduced by the lower Reynolds number of narrower chords. In the
literal "same wing area" sense, the helicopter rotor is the more efficient lifting surface.</p>
""")

    # ------------------------------------------------------------------ 4
    a(f"""
<h2>4&nbsp;&nbsp;Same overall size: how much disk fits in the footprint</h2>
<p>A multirotor's propellers cannot overlap. For an X-quad whose propellers of diameter <i>d</i> just touch, the motors sit
on a square of side <i>d</i>, and the vehicle fits a circle of diameter <i>D</i><sub>f</sub> = (1 + &radic;2)<i>d</i>:</p>
{E['pack']}
<p>Six rotors fill {M.PACK['hex']:.3f} of the circle and eight {M.PACK['octo']:.3f}, so the quad is already the best planar
multirotor. A coaxial bicopter fills the whole circle with both rotors (Fig. 3). A single-rotor helicopter loses area to
its tail: with the tail-rotor tip at &lambda;<i>R</i> from the shaft, <i>R</i> = <i>D</i><sub>f</sub>/(1 + &lambda;), so
it keeps (2/(1 + &lambda;))&sup2; of the circle &mdash; {M.PACK['helicopter, compact tail']:.2f} for a full-size-style
tail (&lambda; &asymp; {M.LAMBDA_COMPACT}), less with a longer tail boom.</p>
""")
    a(fig(3, "fig2_packing.svg",
          "Rotor disk area that fits inside the same circle (dashed, 431 mm). The coaxial bicopter's two rotors are "
          "stacked in one disk; a helicopter's tail boom and tail rotor take part of the circle.", width="82%"))
    rows = []
    for c, name, rot in ((CS, "Coaxial bicopter", "2 &times; 431 mm"),
                         (HFC, "Helicopter (rotor + tail)", f"{HFC['R'] * 2000:.0f} mm + tail"),
                         (QF, "Quadcopter", f"4 &times; {QF['R'] * 2 / 0.0254:.1f}&Prime;"),
                         (HXF, "Hexacopter", f"6 &times; {HXF['R'] * 2 / 0.0254:.1f}&Prime;")):
        rows.append([name, rot, f"{c['A_proj']:.4f}", f"{c['DL']:.0f}", f(c["P_e"]), f(c["gpw"], 2),
                     f(c["endurance_min"]), sgn(rel(c["P_e"], QF["P_e"])) + " %"])
    a('<p class="tcap"><b>Table 3.</b> Same overall size: every vehicle fits a 431 mm circle; 610 g.</p>')
    a(table(["Layout", "Rotors", "Disk area m&sup2;", "DL N/m&sup2;", "Battery W", "g/W", "Hover min", "vs quad"], rows,
            cls="num", widths=["28%", "17%", "11%", "9%", "10%", "8%", "9%", "8%"]))
    a(f"""<p class="tnote">Sensitivity (equal drive efficiencies; <i>n</i> = 0.2; both; coaxial factor 0.906&ndash;1.0): coaxial vs
quad {rng(coax_vs_qf)}. Hover time on {M.E_USABLE_WH:.1f} Wh usable.</p>
<p><b>Result.</b> When the size is fixed (Table 3, Fig. 2b), packing dominates. The coaxial bicopter needs
{abs(rel(CS['P_e'], QF['P_e'])):.0f} % less power than the same-size quad and hovers {CS['endurance_min'] - QF['endurance_min']:.1f} min
longer on the same battery ({f(CS['endurance_min'])} vs {f(QF['endurance_min'])} min). A helicopter with a compact tail
beats the quad by {abs(rel(HFC['P_e'], QF['P_e'])):.0f} %; the longer its tail boom, the smaller the rotor it can carry
in the same size.</p>
""")

    # ------------------------------------------------------------------ 5
    a(f"""
<h2>5&nbsp;&nbsp;Why multirotors keep their rotors small</h2>
<p>If larger rotors are more efficient, why do multirotors not use them? Because a multirotor tilts by speeding some
rotors up and slowing others, while a helicopter tilts by changing blade pitch. The speed of a voltage-driven rotor
follows its command with the time constant</p>
{E['tau']}
<p>The first term in the denominator is the motor's back-EMF damping, the second the aerodynamic damping; <i>J</i> is the
inertia of rotor, hub and motor bell. For geometrically similar rotors whose motors have the same fraction of copper
loss, both terms scale alike and &tau; grows as <i>R</i>&sup2;/&radic;<i>T</i>: halving the rotor radius at the same
thrust makes the thrust response four times faster. For the 431 mm reference rotor, <i>J</i> &asymp;
{M.J_ROTOR * 1e4:.1f}&times;10<sup>&minus;4</sup> kg&nbsp;m&sup2;, <i>K</i><sub>t</sub> = {M.KT_MAIN:.4f} N&nbsp;m/A
(330 KV), <i>R</i><sub>&Sigma;</sub> &asymp; {M.R_SIGMA:.2f} &Omega; and <i>Q</i> = {H['Q_each']:.3f} N&nbsp;m give
&tau; &asymp; {TAU * 1000:.0f} ms. Scaled to a 610 g quadcopter, 8.5&Prime; props give about
{TAU * 1000 * 0.25 * 2:.0f} ms and 5&Prime; props about {TAU * 1000 * (0.0635 / M.R_H) ** 2 * 2:.0f} ms.</p>
<p>A multirotor designer must therefore trade efficiency (large rotors, Fig. 1) against control (small rotors), as
Fig. 4b shows. At this size an 8.5&Prime; quad is still controllable, but one 431 mm rotor per arm would not be, and the
rotor-speed dynamics become a central control problem for large quadrotors [8]. A helicopter breaks this trade-off: its
attitude control acts through blade pitch &mdash; servos and a swashplate, or (swashplateless) a once-per-revolution
torque pulse that takes effect within a few revolutions &mdash; while the rotor speed changes only slowly, for height
control. The rotor can therefore be as large as the vehicle allows. The price is less thrust margin and slower height
response than a small-prop multirotor, which is why multirotors remain the better tool for <b>agile</b> tasks.</p>
""")
    a(fig(4, "fig4_scale.svg",
          "(a) Figure of merit against rotor diameter at the same disk loading and tip speed: the blade Reynolds number "
          "falls with the chord. (b) A 610 g quadcopter with larger props gains power loading but responds more slowly "
          f"(&tau; &prop; <i>R</i>&sup2;/&radic;<i>T</i>, anchored at the 431 mm rotor's estimated {TAU * 1000:.0f} ms). The "
          "helicopter and the bicopter control attitude through blade pitch, so their efficiency does not depend on this "
          "response time."))

    # ------------------------------------------------------------------ 6
    a(f"""
<h2>6&nbsp;&nbsp;Tail rotor versus coaxial bicopter</h2>
<h3>6.1&nbsp;&nbsp;What the tail rotor costs</h3>
<p>The tail rotor must react the main-rotor torque <i>Q</i> = <i>P</i><sub>shaft</sub>/&Omega; at the arm <i>l</i><sub>t</sub>:</p>
{E['tail']}
<p>The reference tail (5&Prime; propeller at 313 mm, FM<sub>t</sub> = {M.FM_TAIL}, &eta; = {M.ETA_TAIL}) needs
<i>T</i><sub>t</sub> = {H['T_tail']:.2f} N and {f(H['P_tail'])} W from the battery, {TAIL_PCT:.1f} % of the main motor's
input &mdash; in line with the figure of roughly 10 % usually quoted for full-size helicopters in hover. This power
produces no lift; it is pure overhead of the single-rotor layout.</p>
<h3>6.2&nbsp;&nbsp;Coaxial rotors</h3>
<p>Two counter-rotating rotors cancel each other's torque, and yaw is controlled by the torque difference, so neither a
tail rotor nor a boom is needed. The lower rotor works partly in the wake of the upper one. Following Leishman's model
[1] (lower rotor in the fully contracted wake of the upper, equal thrusts), mass, momentum and energy for the lower rotor
give</p>
{E['coax1']}
<p>and solving with <i>T</i><sub>u</sub> = <i>T</i><sub>l</sub> = <i>T</i>/2 gives</p>
{E['coax2']}
<p>i.e. {100 * (1 - M.KCOAX_EQ):.1f} % less induced power than a single rotor of the same diameter (torque-balanced
operation, with the upper rotor carrying {M.TU_TB * 100:.0f} % of the thrust, gives the same {M.KCOAX_TB:.3f}). With
closely spaced rotors the wakes merge and the pair behaves like one rotor (factor 1.0); the base case uses
{M.KCOAX_NOM} and the range 0.906&ndash;1.0. Experimental surveys of coaxial rotors [3, 4] report hover performance of
the same order as a single rotor of equal total blade area.</p>
<p>The bicopter considered here uses the same two-bladed rotor on both shafts. Each rotor carries half the thrust, so at
the same blade loading it turns 1/&radic;2 slower, and the blade drag power of the pair is</p>
{E['coax3']}
<p>of a single rotor: {CS['P_prof']:.1f} W instead of {H['P_prof']:.1f} W here. Swashplateless coaxial vehicles have flown:
a 227 g micro air vehicle [6] and, in 2025, a coaxial tailsitter with swashplateless rotors [10].</p>
""")

    # ------------------------------------------------------------------ 7
    a(f"""
<h2>7&nbsp;&nbsp;Swashplate versus swashplateless</h2>
<h3>7.1&nbsp;&nbsp;Two ways to make cyclic pitch</h3>
<p>A <b>swashplate</b> driven by servos changes each blade's pitch once per revolution through pitch links. The
<b>swashplateless</b> rotor [5&ndash;7] instead modulates the motor torque once per revolution; the blades, mounted on
hinges skewed by &delta;<sub>3</sub> = 45&deg;, lag and lead under the resulting hub-speed ripple, and the skew turns
lag into pitch. No servos, plate or links are needed.</p>
<h3>7.2&nbsp;&nbsp;Trimming an offset centre of gravity</h3>
<p>If the CG sits a distance <i>x</i><sub>cg</sub> from the shaft, the rotor must carry the moment <i>M</i> =
<i>W x</i><sub>cg</sub> continuously. For a rotor whose thrust line shifts sideways (no flapping hinge), the steady
cyclic pitch needed is</p>
{E['trim']}
<p>about {math.degrees(M.cyclic_per_cg()) / 100:.2f}&deg; per centimetre of CG offset for the reference rotor
(<i>a</i> = {M.LIFT_SLOPE}). Every rotor needs this cyclic. With a swashplate it is a steady servo position, which costs
essentially no power. With the swashplateless rotor it is a steady once-per-revolution torque ripple, and that does cost
power.</p>
<h3>7.3&nbsp;&nbsp;The electrical cost of swashplateless trim</h3>
<p>A cyclic command amplitude <i>&ucirc;</i> (ESC command units, full scale 1999) changes the motor voltage by
&Delta;<i>V</i> each revolution. At the once-per-revolution frequency ({M.RPM_H / 60:.0f} Hz) the winding inductance and
the back-EMF of the small hub-speed ripple are minor (they change the current by less than about 15 %), so the current
swings by &Delta;<i>I</i> &asymp; &Delta;<i>V</i>/<i>R</i><sub>&Sigma;</sub> and the extra resistive loss is</p>
{E['ripple']}
<p>where <i>R</i><sub>&Sigma;</sub> is the resistance of winding, ESC, wiring and battery, and <i>K</i><sub>m</sub> =
<i>K</i><sub>t</sub>/&radic;<i>R</i><sub>&Sigma;</sub> is the motor constant. Because <i>&ucirc;</i> grows linearly with the
CG offset,</p>
{E['prop']}
<p>Example: a steady trim of {M.EX_TRIM:.0f} units ({EX_PCT:.0f} % of a 650-unit cyclic limit) on a 6S battery gives
&Delta;<i>V</i> = {DV:.1f} V and &Delta;<i>I</i> &asymp; {DI:.0f} A: a torque ripple of {DQ:.2f} N&nbsp;m, {DQ / H['Q_each']:.0f}
times the mean hover torque. Together with control activity this costs <b><i>P</i><sub>cyc</sub> &asymp;
{f(SPX['P_ripple'], 0)} W</b> ({f(R['sp_less_ex_lo']['P_ripple'], 0)}&ndash;{f(R['sp_less_ex_hi']['P_ripple'], 0)} W for
<i>R</i><sub>&Sigma;</sub> = {M.R_SIGMA_HI:.2f}&ndash;{M.R_SIGMA_LO:.2f} &Omega;), while the rotor needs only
{f(H['P_shaft'], 0)} W at the shaft.</p>
<h3>7.4&nbsp;&nbsp;The swashplate is not free either</h3>
<p>A fixed-pitch swashplate version of the reference helicopter needs two cyclic servos, the plate and its links: about
{M.DM_SWASH * 1000:.0f} g more than a hinged hub ({M.DM_SWASH_LO * 1000:.0f}&ndash;{M.DM_SWASH_HI * 1000:.0f} g), plus about
{M.P_SERVO:.0f} W of servo power. Since hover power scales as <i>W</i><sup>3/2</sup>,</p>
{E['mass']}
<p>the servos cost about {150 * M.DM_SWASH / M.MASS:.0f} % of hover power plus the servo power.</p>
<h3>7.5&nbsp;&nbsp;Result</h3>
<p>With the CG balanced only the control activity remains (assumed rms &asymp; {M.A_CTRL_RMS:.0f} units, about
{f(SPB['P_ripple'], 0)} W): the swashplateless helicopter needs {f(SPB['P_e'])} W
({f(R['sp_less_bal_lo']['P_e'])}&ndash;{f(R['sp_less_bal_hi']['P_e'])} W for rms 100&ndash;190) and the swashplate helicopter
{f(SPP['P_e'])} W ({f(R['sp_plate_lo']['P_e'])}&ndash;{f(R['sp_plate_hi']['P_e'])} W). <b>Balanced, the two tie.</b> Every
centimetre of CG offset then costs the swashplateless rotor quadratically more (Fig. 5), while the swashplate rotor does
not care. In a swashplateless coaxial vehicle both rotors can share the trim, which halves the loss if the two motors
are as large as the single one (with each motor sized for half the power, <i>K</i><sub>m</sub>&sup2; roughly halves too
and the benefit disappears).</p>
<p><b>Design levers for swashplateless efficiency,</b> in order of effect: balance the CG (battery position) and keep the
payload on the shaft axis; use a motor with a high motor constant <i>K</i><sub>m</sub>; keep the hub and motor-bell
inertia low, because the blades are driven by the hub's acceleration, so less inertia needs less torque ripple.</p>
""")
    a(fig(5, "fig5_swash.svg",
          "Battery power in hover against the steady cyclic trim that a CG offset requires. The swashplateless rotor pays "
          f"<i>P</i><sub>cyc</sub> &prop; <i>&ucirc;</i>&sup2; (Eq. {N['ripple']}, plus control activity of rms {M.A_CTRL_RMS:.0f}); the "
          "swashplate rotor pays a constant mass and servo penalty; the swashplateless coaxial bicopter shares the trim "
          "between its two rotors."))

    # ------------------------------------------------------------------ 8
    a(f"""
<h2>8&nbsp;&nbsp;Which configuration for which mission</h2>
<h3>8.1&nbsp;&nbsp;Persistent hover: network nodes, local positioning, radio relays</h3>
<p>Examples: a hovering radio relay or mesh-network node; several vehicles acting as local-positioning beacons
(pseudolites or UWB anchors at surveyed points) that give GPS-like positioning where satellite GPS is unavailable
&mdash; indoors, under canopy, in disaster areas; a camera or antenna mast. These missions are hours of near-stationary
hover with a fixed payload. Agility hardly matters, and every watt is flight time:</p>
{E['end']}
<p class="tcap"><b>Table 4.</b> Keeping one station occupied 24/7 with the same {M.E_USABLE_WH:.1f} Wh pack (6S 1000 mAh,
80 % usable) and a {M.SWAP_MIN:.0f} min turnaround.</p>
""")
    rows = [[m["label"], f(m["P_e"]), f(m["t_e"]), f"{m['sorties_day']:.0f}", f"{m['sorties_month']:,.0f}",
             f"{m['airframes']}"] for m in MS]
    a(table(["Configuration", "Hover W", "Endurance min", "Sorties / day", "Sorties / month", "Airframes"], rows,
            cls="num", widths=["42%", "10%", "13%", "12%", "13%", "10%"]))
    a(f"""<p>The coaxial bicopter needs {MSD['coax_sp_less_bal']['sorties_day']:.0f} sorties a day against
{MSD['quad_foot']['sorties_day']:.0f} for a quad of the same size:
{100 * (1 - MSD['coax_sp_less_bal']['sorties_day'] / MSD['quad_foot']['sorties_day']):.0f} % fewer battery cycles, swaps and
take-offs and landings &mdash; the flight phases where most incidents happen. On a tether, the power that must be carried
up the cable falls in the same proportion, so the conductors and the tether can be lighter, which allows a higher or
longer-lasting station.</p>
""")
    a(fig(6, "fig6_mission.svg",
          f"Persistent station keeping. (a) Hover time on the same {M.E_USABLE_WH:.1f} Wh. (b) Take-off and landing "
          "cycles per day to keep one station occupied around the clock."))
    a(f"""
<h3>8.2&nbsp;&nbsp;Short-life and expendable vehicles</h3>
<p>Examples: one-way deployment of a sensor or beacon into a hazard zone; disaster-site mapping where recovery is
uncertain; swarms; prototypes and training airframes. When the expected life is a few flight hours, the airframe cost
and parts count dominate the cost per flight hour:</p>
{E['cost']}
<p>With the illustrative prices of Table A2, the swashplateless helicopter and the quadcopters are the cheapest per hour,
within a few percent of each other, below about 100 flight hours; the swashplate helicopter is never the cheapest (more
parts, more wear); and beyond about {X_COAX_HELI:.0f} h of hover duty the coaxial bicopter's lower energy use and battery
wear pay back its second motor ({X_COAX_QF:.0f} h against the same-size quad). Over a short life, the swashplateless
rotor's CG-dependent efficiency penalty is also paid only a few times, so simplicity wins.</p>
""")
    a(fig(7, "fig7_cost.svg",
          "Cost per flight hour relative to the swashplateless helicopter, against the airframe's service life "
          f"(Eq. {N['cost']}, illustrative inputs in Table A2). Short-lived airframes favour the fewest parts; long hover "
          "duty favours the lowest power."))
    a(f"""
<h3>8.3&nbsp;&nbsp;Reliability</h3>
<p>A parts-count prediction [11] adds the failure rates of the flight-critical parts:</p>
{E['rel']}
<p>Taking a motor and an ESC channel as one unit each, a cyclic servo as {M.SERVO_K:.0f} units (gears, potentiometer;
range {M.SERVO_K_LO:.0f}&ndash;{M.SERVO_K_HI:.0f}), the swashplate links as 1 unit, a passive hinge pair as 0.5 and a coaxial
shaft bearing as 0.5 gives Fig. 8. The swashplateless helicopter has the fewest flight-critical parts (two motors, two
ESCs, one hinge pair): about half the failure rate of a quadcopter, which depends on four motors and four ESC channels.
Every layout compared here loses the aircraft if one motor or ESC fails; only a hexacopter or octocopter can be designed
to survive that, which makes it the choice where a failure is unacceptable (over people, valuable payload).</p>
""")
    a(fig(8, "fig8_reliability.svg",
          "Relative failure rate of the flight-critical propulsion and control parts (parts-count method, illustrative "
          "weights; the bar for the swashplate helicopter spans servo weights of 1&ndash;5)."))
    a("""
<h3>8.4&nbsp;&nbsp;Decision matrix</h3>
<p class="tcap"><b>Table 5.</b> Recommended configuration by mission.</p>
""")
    a(table(["Mission", "Best choice", "Why (efficiency, cost, reliability)", "Avoid"], [
        ["Persistent hover with a fixed payload: network node, local-positioning beacon, relay, mast",
         "<span class='good'>Coaxial bicopter</span>, swashplateless",
         f"{abs(rel(CS['P_e'], QF['P_e'])):.0f} % less power than a same-size quad; fewest swaps and take-offs; two motors, no servos",
         "Small-prop multirotors"],
        ["Persistent hover with a payload or CG that changes in flight (gimbal, drops)",
         "<span class='good'>Swashplate</span> helicopter or coaxial",
         "Trim costs no power wherever the CG goes", "Swashplateless (loss &prop; offset&sup2;)"],
        ["Expendable or short-life deployment, prototypes, swarms",
         "<span class='good'>Swashplateless helicopter</span> (or quad)",
         "Fewest parts and lowest cost of the large-rotor layouts; no servos to fail; efficiency penalty paid over few hours",
         "Swashplate helicopter (most parts)"],
        ["Agile flight: racing, close inspection, gusty tracking", "<span class='good'>Multirotor</span>, small props",
         "High thrust margin and fast differential thrust", "Swashplateless (cyclic tied to torque ripple, dead zone)"],
        ["Must survive a motor failure", "<span class='good'>Hexa- / octocopter</span>",
         "The only layout with propulsion redundancy", "Any single main rotor"],
        ["Tightest footprint (indoors, confined)", "<span class='good'>Coaxial bicopter</span>",
         "Full disk area inside the footprint, 1.46&times; a quad's", "Helicopter with a tail boom"],
        ["Tethered mast", "<span class='good'>Coaxial</span> (or helicopter)",
         "Less power to send up the tether, so a lighter tether and a higher station", "&mdash;"],
    ], widths=["30%", "20%", "33%", "17%"]))
    a('<p class="tcap"><b>Table 6.</b> Configuration scorecard (from Sections 3&ndash;8).</p>')
    G, Mi, B = "<span class='good'>best</span>", "<span class='mid'>fair</span>", "<span class='bad'>poor</span>"
    g2 = "<span class='good'>good</span>"
    a(table(["", "Hover efficiency, same size", "Same disk area", "Airframe cost", "Parts / wear", "CG tolerance",
             "Agility", "Motor-failure tolerance"], [
        ["Helicopter, swashplate", g2, Mi, B, B, G, g2, B],
        ["Helicopter, swashplateless", g2 + " (if balanced)", Mi, G, G, B, Mi, B],
        ["Coaxial bicopter, swashplateless", G, G, Mi, g2, Mi + " (shared)", Mi, B],
        ["Quadcopter", Mi, Mi, G, g2, G, G, B],
        ["Hexacopter", Mi, Mi, Mi, Mi, G, G, G],
    ], widths=["22%", "13%", "10%", "10%", "10%", "11%", "9%", "15%"]))

    # ------------------------------------------------------------------ 9
    a(f"""
<h2>9&nbsp;&nbsp;Limitations and the measurements that would settle the question</h2>
<p><b>Model limits.</b> First-order momentum theory with an induced power factor and a uniform blade drag coefficient;
the figure of merit and the motor efficiencies are assumed (their effect is shown by the sensitivity cases). Every layout
is compared at the same all-up mass; a real difference in empty mass changes hover power by 1.5 % per 1 % of mass
(Eq. {N['mass']}). Ground effect, wind and forward flight are not included. Costs and failure-rate weights are
illustrative.</p>
<p><b>Questions a reviewer is likely to ask.</b></p>
<ul>
<li><i>"Momentum theory says the number of rotors does not matter."</i> Correct, at equal disk area (Eq. {N['nrot']}). The
note agrees: the single-rotor helicopter only ties with a quad at equal disk area. The advantages come from packing more
disk into the same size (Section 4), from removing the tail rotor (coaxial, Section 6) and from controlling attitude
without rotor-speed changes (Section 5).</li>
<li><i>"The tail rotor wastes power."</i> It does: {TAIL_PCT:.0f} % here. This is why the coaxial bicopter, not the
single-rotor helicopter, is recommended for persistent hover.</li>
<li><i>"The coaxial bicopter only wins because it has more blades."</i> Partly: twice the blade area lets it turn slower
(Eq. {N['coax3']}). Without the tail rotor and with the coaxial wake interaction it still beats the same-area quad when its
two extra blades are counted, and it keeps the full disk inside the footprint.</li>
<li><i>"Swashplateless rotors are a curiosity."</i> They have flown as micro air vehicles and coaxial vehicles
[6, 10]; their real advantage is parts count and cost, with an efficiency penalty that depends on the CG (Section 7).</li>
</ul>
<p><b>Measurements that would make the case airtight.</b></p>
<ol>
<li>Thrust stand at hover speed: battery power with the cyclic off, then with a forced trim amplitude of 150, 300 and
450 units. This verifies <i>P</i><sub>cyc</sub> &prop; <i>&ucirc;</i>&sup2; (Eq. {N['ripple']}) directly.</li>
<li>Motor line-to-line resistance with a 4-wire measurement, to pin down <i>R</i><sub>&Sigma;</sub>.</li>
<li>Battery voltage and current logged in flight: watts and grams per watt for every second of every flight.</li>
<li>Move the battery in 10 mm steps and log the trim amplitude: trim per millimetre of CG, the balance point, and the
flight energy at balance.</li>
<li>A 610 g quadcopter with 8.5&Prime; props flown on the same battery: a direct comparison.</li>
<li>A coaxial swashplateless prototype with the same blades on both rotors.</li>
</ol>
""")

    # ------------------------------------------------------------------ appendix
    a("""<h2>Appendix A&nbsp;&nbsp;Inputs and assumptions</h2>
<p class="tcap"><b>Table A1.</b> Physics inputs (change them in <i>model.py</i> and re-run <i>build_report.py</i>).</p>""")
    a(table(["Input", "Value", "Basis"], [
        ["Download (rotor thrust / weight)", f"{M.DOWNLOAD:.2f}", "fuselage, boom or arms in the wake; same for all"],
        ["Solidity &sigma; (all rotors, 2 blades)", f"{M.SIGMA}", "15&Prime;-class carbon blades, ~25 mm mean chord"],
        ["Blade loading <i>C</i><sub>T</sub>/&sigma; (all rotors)", f"{M.CT_SIGMA:.3f}", "610 g hovering at 3100 rpm"],
        ["Induced power factor &kappa;", f"{M.KAPPA}", "typical hover value [1]"],
        ["FM of the 431 mm rotor &rarr; <i>C</i><sub>d0</sub>", f"{M.FM_H:.2f} &rarr; {M.CD0_H:.4f}", "assumed; calibrates the profile drag"],
        ["Profile drag scaling <i>C</i><sub>d0</sub> &prop; Re<sup>&minus;n</sup>", f"n = {M.N_RE} (sensitivity {M.N_RE_LO})", "low-Re airfoil behaviour"],
        ["Coaxial induced factor vs single rotor", f"{M.KCOAX_NOM} (range {M.KCOAX_EQ:.3f}&ndash;1.0)", "Section 6.2"],
        ["Coaxial rotor blades", "same as the helicopter, 2 per rotor", "rotors turn 1/&radic;2 slower"],
        ["Drive efficiency: main / multirotor / tail", f"{M.ETA_MAIN:.2f} / {M.ETA_SMALL:.2f} / {M.ETA_TAIL:.2f}", "motor size class; sensitivity: all 0.785"],
        ["Tail: arm, propeller, FM", f"{M.TAIL_ARM * 1000:.0f} mm, 5&Prime;, {M.FM_TAIL:.2f}", "reference layout"],
        ["Battery for the cyclic-loss example", f"6S, {M.V_BATT_FLIGHT} V", "assumed"],
        ["Ripple resistance <i>R</i><sub>&Sigma;</sub>", f"{M.R_SIGMA:.2f} &Omega; ({M.R_SIGMA_LO:.2f}&ndash;{M.R_SIGMA_HI:.2f})", "winding + ESC + wiring + battery, estimated"],
        ["Example steady trim (Section 7.3)", f"{M.EX_TRIM:.0f} units ({EX_PCT:.0f} % of 650)", "illustration"],
        ["Control activity with a balanced CG", f"rms {M.A_CTRL_RMS:.0f} (100&ndash;190)", "assumed"],
        ["Swashplate hardware (net) and servo power", f"{M.DM_SWASH * 1000:.0f} g ({M.DM_SWASH_LO * 1000:.0f}&ndash;{M.DM_SWASH_HI * 1000:.0f}), {M.P_SERVO} W", "2 micro servos, plate, links, minus hinges"],
        ["Rotor inertia <i>J</i> (431 mm rotor)", f"{M.J_ROTOR * 1e4:.1f}&times;10<sup>&minus;4</sup> kg m&sup2;", "blades, hub and motor bell, estimated"],
        ["Usable battery energy, turnaround", f"{M.E_USABLE_WH} Wh, {M.SWAP_MIN:.0f} min", "6S 1000 mAh at 80 %"],
    ], widths=["38%", "27%", "35%"]))
    a('<p class="tcap"><b>Table A2.</b> Illustrative cost inputs (USD, hobby-grade parts; flight controller, sensors and '
      'battery are common to all layouts and left out).</p>')
    names = {"sp_less_bal": "Helicopter, swashplateless", "sp_plate": "Helicopter, swashplate (fixed pitch)",
             "coax_sp_less_bal": "Coaxial bicopter, swashplateless", "quad_area": "Quadcopter 4 &times; 8.5&Prime;",
             "quad_foot": "Quadcopter 4 &times; 7.0&Prime;"}
    a(table(["Configuration", "Acquisition", "Wear parts per h", "Bill of materials"],
            [[names[k], f"{c['acq']}", f"{c['maint']:.2f}", c["bom"]] for k, c in M.COST.items()],
            widths=["24%", "11%", "11%", "54%"]))
    a(f"""<p class="tnote">Battery wear {M.C_BATT_CYCLE:.3f} USD per cycle (40 USD pack, 300 cycles); handling
{M.C_SWAP:.2f} USD per sortie; electricity {M.C_KWH:.2f} USD/kWh.</p>""")

    a("""<h2>References</h2>
<ol class="refs">
<li>J. G. Leishman, <i>Principles of Helicopter Aerodynamics</i>, 2nd ed., Cambridge University Press, 2006.</li>
<li>W. Johnson, <i>Rotorcraft Aeromechanics</i>, Cambridge University Press, 2013.</li>
<li>C. P. Coleman, "A Survey of Theoretical and Experimental Coaxial Rotor Aerodynamic Research," NASA TP-3675, 1997.</li>
<li>R. D. Harrington, "Full-Scale-Tunnel Investigation of the Static-Thrust Performance of a Coaxial Helicopter Rotor," NACA TN-2318, 1951.</li>
<li>J. Paulos and M. Yim, "An Underactuated Propeller for Attitude Control in Micro Air Vehicles," IEEE/RSJ IROS, 2013.</li>
<li>J. Paulos and M. Yim, "Flight Performance of a Swashplateless Micro Air Vehicle," IEEE ICRA, 2015.</li>
<li>J. Paulos and M. Yim, "Cyclic Blade Pitch Control Without a Swashplate for Small Helicopters," <i>Journal of Guidance, Control, and Dynamics</i>, 2018.</li>
<li>P. Pounds, R. Mahony and P. Corke, "Modelling and Control of a Large Quadrotor Robot," <i>Control Engineering Practice</i>, vol. 18, 2010.</li>
<li>F. Bohorquez, P. Samuel, J. Sirohi, D. Pines, L. Rudd and R. Perel, "Design, Analysis and Hover Performance of a Rotary Wing Micro Air Vehicle," <i>Journal of the American Helicopter Society</i>, vol. 48, no. 2, 2003.</li>
<li>J. Liang, H. Guo and X. Lyu, "Design and Control of a Coaxial Dual-rotor Reconfigurable Tailsitter UAV Based on Swashplateless Mechanism," arXiv:2511.04251, 2025.</li>
<li>MIL-HDBK-217F, <i>Reliability Prediction of Electronic Equipment</i>, US Department of Defense, 1991.</li>
</ol>""")

    body = "\n".join(out)
    return (f'<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Rotorcraft hover efficiency</title>'
            f"<style>{CSS}</style></head><body>{body}</body></html>")


def main():
    BUILD.mkdir(parents=True, exist_ok=True)
    for old in BUILD.glob("*.svg"):
        old.unlink()
    figures.make_all(R, BUILD)
    HTML.write_text(build_html(), encoding="utf-8")
    if PDF.exists():
        PDF.unlink()
    cmd = [str(EDGE), "--headless=new", "--disable-gpu", "--no-pdf-header-footer", "--no-first-run",
           f"--print-to-pdf={PDF}", HTML.as_uri()]
    subprocess.run(cmd, check=False, timeout=120, capture_output=True)
    print("PDF:", PDF, PDF.exists() and PDF.stat().st_size)


if __name__ == "__main__":
    main()
