"""First-order hover physics for the efficiency report (helicopter vs coaxial vs multirotor,
swashplate vs swashplateless). Every number in the report comes from here.

Run:  python model.py        prints all results
"""

import math

# ----------------------------------------------------------------------------- constants
RHO = 1.20          # air density (kg/m^3), same value as the hover calculator
G = 9.81
NU = 1.5e-5         # kinematic viscosity of air (m^2/s)

# ----------------------------------------------------------------------------- our helicopter
MASS = 0.610                    # all-up mass (kg)
W = MASS * G                    # weight (N)
DOWNLOAD = 1.05                 # rotor thrust / weight in hover (fuselage, boom, arms in the wake)
T_REQ = W * DOWNLOAD
R_H = 0.431 / 2                 # main rotor radius (m)
A_H = math.pi * R_H ** 2
RPM_H = 3100.0                  # measured hover speed (LOG158 / LOG159)
OMEGA_H = RPM_H * 2 * math.pi / 60
VT_H = OMEGA_H * R_H
NB = 2                          # blades per rotor
SIGMA = 0.074                   # solidity: 2 blades, ~25 mm mean chord (Tarot 15" carbon blades on the hinged hub)
CT_H = T_REQ / (RHO * A_H * VT_H ** 2)
CT_SIGMA = CT_H / SIGMA         # blade loading, kept the same for every rotor compared
LIFT_SLOPE = 5.7                # 2-D lift slope a (1/rad) for the cyclic estimate
KAPPA = 1.15                    # induced power factor (non-uniform inflow, tip losses)
FM_H = 0.60                     # figure of merit assumed for our rotor (calibrates the profile drag)
N_RE = 0.5                      # profile drag ~ Re^-n (0.5 laminar-like, low Re); 0.2 = sensitivity case
N_RE_LO = 0.2

TAIL_ARM = 0.313                # tail rotor shaft from the main shaft (m)
TAIL_R = 0.127 / 2              # 5" tail propeller
FM_TAIL = 0.50
ETA_TAIL = 0.65                 # small 2300 KV motor + ESC at a few watts
ETA_MAIN = 0.80                 # 40xx-class motor + ESC near its sweet spot
ETA_SMALL = 0.77                # 22xx-class motors (multirotor) at ~15 W each
P_AVIONICS = 2.0                # flight controller, receiver, sensors (W)

# electrical cyclic (swashplateless) model
V_BATT_FLIGHT = 22.2            # 6S nominal: logged flights hover at ~0.47 duty at 3100 rpm (330 KV needs ~10.4 V)
V_BATT_BENCH = 14.0             # 4S under load, the 6 A bench measurement
R_SIGMA = 0.22                  # motor winding + ESC + wiring + battery seen by the 1/rev current ripple (ohm)
R_SIGMA_LO, R_SIGMA_HI = 0.15, 0.30
DSHOT_SPAN = 1999.0
KV_MAIN = 330.0
KT_MAIN = 60 / (2 * math.pi * KV_MAIN)          # N m / A
CYC_LIMIT = 650.0               # cycMax: cyclic amplitude limit (DShot units)
A_TRIM_FLOWN = 467.0            # mean applied cyclic amplitude, LOG159 (clipped at 650)
A_RMS_FLOWN = 479.0             # rms applied amplitude, LOG159
A_TRIM_VECTOR = 389.0           # steady trim vector, first 30 s of LOG159
A_CTRL_RMS = 150.0              # control activity alone (balanced CG): per-axis std ~110-130 in LOG159 (first 30 s)
EX_TRIM = 400.0                 # example steady trim for an offset CG in the report (DShot units, ~62 % of the limit)
J_ROTOR = 5.5e-4               # rotor + hub + motor bell inertia about the shaft (kg m^2), estimate

# mass of the cyclic hardware a swashplate version would need (fixed pitch: 2 cyclic servos)
DM_SWASH = 0.030                # net extra mass vs the hinged hub (kg): 2 x 10-12 g servos + plate + links - hinges
DM_SWASH_LO, DM_SWASH_HI = 0.020, 0.040

# measurements
MEAS_BENCH_W = 6.0 * 14.0       # 6 A rms at 14 V (4S), bench, ~hover speed
MEAS_FLIGHT_WH = 10.0           # pilot-reported energy for a 3 min 30 s flight
MEAS_FLIGHT_MIN = 3.5
MEAS_FLIGHT_W = MEAS_FLIGHT_WH / (MEAS_FLIGHT_MIN / 60)

# mission
E_USABLE_WH = 17.8              # same pack for all: 6S 1000 mAh (22.2 Wh), 80 % usable
SWAP_MIN = 10.0                 # land, swap battery, check, take off and climb (min)


# ----------------------------------------------------------------------------- calibration
P_IDEAL_H = T_REQ ** 1.5 / math.sqrt(2 * RHO * A_H)
P0_H = P_IDEAL_H / FM_H - KAPPA * P_IDEAL_H
CD0_H = P0_H / (RHO * A_H * VT_H ** 3 * SIGMA / 8)
CHORD_H = SIGMA * math.pi * R_H / NB
RE_H = 0.75 * VT_H * CHORD_H / NU


def cd0(re, n=N_RE):
    return CD0_H * (re / RE_H) ** (-n)


def p_ideal(thrust, area):
    return thrust ** 1.5 / math.sqrt(2 * RHO * area)


# ----------------------------------------------------------------------------- coaxial momentum theory
def coax_momentum(torque_balanced=False):
    """Leishman's simple model: lower rotor in the fully contracted wake of the upper one.
    Units rho = A = 1, total thrust 1. Returns (kappa_int, P_coax / P_single_same_area, T_upper share)."""
    def lower(tu):
        vu = math.sqrt(tu / 2)
        tl = 1 - tu
        # tl * s = 1/(2 s) - 2 vu^3   ->  tl s^2 + 2 vu^3 s - 1/2 = 0
        s = (-2 * vu ** 3 + math.sqrt(4 * vu ** 6 + 2 * tl)) / (2 * tl)
        return vu, tl, s

    if torque_balanced:
        lo, hi = 0.3, 0.7                        # bisection on P_upper = P_lower
        for _ in range(100):
            tu = 0.5 * (lo + hi)
            vu, tl, s = lower(tu)
            if tu * vu - tl * s > 0:
                hi = tu
            else:
                lo = tu
    else:
        tu = 0.5
    vu, tl, s = lower(tu)
    p = tu * vu + tl * s
    p_iso = 2 * 0.5 ** 1.5 / math.sqrt(2)      # two isolated rotors, each 1/2 thrust on area 1
    p_single = 1 / math.sqrt(2)
    return p / p_iso, p / p_single, tu


KINT_EQ, KCOAX_EQ, _ = coax_momentum(False)
KINT_TB, KCOAX_TB, TU_TB = coax_momentum(True)
KCOAX_NOM = 0.95                 # between fully contracted wake (0.906) and coplanar (1.0)


# ----------------------------------------------------------------------------- rotor sets
def rotor_set(n_rot, radius, thrust=T_REQ, coax=False, kcoax=KCOAX_NOM, sigma=SIGMA, n_re=N_RE):
    """n_rot non-overlapping rotors of one radius (or a coaxial pair if coax). Shaft power and details."""
    a = math.pi * radius ** 2
    if coax:
        t_each, a_proj, n_disk = thrust / 2, a, 2
    else:
        t_each, a_proj, n_disk = thrust / n_rot, n_rot * a, n_rot
    v = math.sqrt(t_each / (RHO * a * sigma * CT_SIGMA))     # tip speed at the common blade loading
    om = v / radius
    chord = sigma * math.pi * radius / NB
    re = 0.75 * v * chord / NU
    c0 = cd0(re, n_re)
    p_prof = n_disk * RHO * a * v ** 3 * sigma * c0 / 8
    p_id = p_ideal(thrust, a_proj)
    p_ind = KAPPA * p_id * (kcoax if coax else 1.0)
    p_shaft = p_ind + p_prof
    q_each = p_shaft / n_disk / om
    return dict(n=n_disk, R=radius, A_proj=a_proj, DL=W / a_proj, v_tip=v, rpm=om * 60 / (2 * math.pi), omega=om,
                chord=chord, Re=re, cd0=c0, P_id=p_id, P_ind=p_ind, P_prof=p_prof, P_shaft=p_shaft,
                FM=p_id / p_shaft, Q_each=q_each)


def tail(q_main, arm=TAIL_ARM, r_t=TAIL_R):
    tt = q_main / arm
    pt = p_ideal(tt, math.pi * r_t ** 2) / FM_TAIL
    return tt, pt, pt / ETA_TAIL


def ripple_coeff(v_batt=V_BATT_FLIGHT, r_sigma=R_SIGMA):
    """Mean I^2 R loss per (DShot amplitude)^2 of a 1/rev command ripple: 0.5 (V/1999)^2 / R."""
    return 0.5 * (v_batt / DSHOT_SPAN) ** 2 / r_sigma


def ripple_loss(a_rms, v_batt=V_BATT_FLIGHT, r_sigma=R_SIGMA, share=1.0):
    return share * ripple_coeff(v_batt, r_sigma) * a_rms ** 2


P_SERVO = 1.0                   # two cyclic servos holding and moving in hover (W)


def config(name, n_rot, radius, *, coax=False, kcoax=KCOAX_NOM, sigma=SIGMA, n_re=N_RE, eta=None, has_tail=False,
           tail_scale=1.0, mass=MASS, a_rip=0.0, rip_share=1.0, r_sigma=R_SIGMA, extra=0.0, label=None):
    thrust = mass * G * DOWNLOAD
    rs = rotor_set(n_rot, radius, thrust, coax, kcoax, sigma, n_re)
    eta = eta if eta is not None else (ETA_MAIN if (n_rot == 1 or coax) else ETA_SMALL)
    p_main_e = rs["P_shaft"] / eta
    pt_e = 0.0
    tt = 0.0
    if has_tail:
        tt, _, pt_e = tail(rs["Q_each"], TAIL_ARM * tail_scale, TAIL_R * tail_scale)
    p_rip = ripple_loss(a_rip, r_sigma=r_sigma, share=rip_share) if a_rip else 0.0
    total = p_main_e + pt_e + p_rip + P_AVIONICS + extra
    return dict(rs, name=name, label=label or name, mass=mass, eta=eta, P_drive_loss=p_main_e - rs["P_shaft"],
                P_tail=pt_e, T_tail=tt, P_ripple=p_rip, P_av=P_AVIONICS + extra, P_e=total, gpw=mass * 1000 / total,
                endurance_min=E_USABLE_WH / total * 60)


# ----------------------------------------------------------------------------- footprint geometry
SQ2 = math.sqrt(2)
D_FOOT = 0.431                                  # enclosing circle = our main rotor diameter
R_QUAD_FOOT = D_FOOT / (2 * (1 + SQ2))          # X-quad props that fit the circle
R_HEX_FOOT = D_FOOT / 6
R_OCT_FOOT = D_FOOT / (2 * (1 + 1 / math.sin(math.pi / 8)))
LAMBDA_OURS = (TAIL_ARM + TAIL_R) / R_H         # tail rotor tip distance / main rotor radius
LAMBDA_COMPACT = 1.35                           # full-size practice: tail shaft ~1.15 R, tail radius ~0.2 R
PACK = {
    "single / coaxial": 1.0,
    "quad (X)": 4 * (R_QUAD_FOOT / (D_FOOT / 2)) ** 2,
    "hex": 6 * (R_HEX_FOOT / (D_FOOT / 2)) ** 2,
    "octo": 8 * (R_OCT_FOOT / (D_FOOT / 2)) ** 2,
    "helicopter, our tail": (2 / (1 + LAMBDA_OURS)) ** 2,
    "helicopter, compact tail": (2 / (1 + LAMBDA_COMPACT)) ** 2,
}


# ----------------------------------------------------------------------------- swashplateless trim
def cyclic_per_cg(radius=R_H):
    """Cyclic pitch (rad) per metre of CG offset for a rotor whose thrust shifts sideways (no flapping)."""
    return 16 * CT_SIGMA / (LIFT_SLOPE * radius)


def rotor_time_constant(j=J_ROTOR, omega=OMEGA_H, q=None, kt=KT_MAIN, r=R_SIGMA):
    """Speed time constant of a voltage-driven rotor: J / (Kt^2/R + 2Q/Omega)."""
    q = q if q is not None else BASE["heli"]["P_shaft"] / omega
    return j / (kt ** 2 / r + 2 * q / omega)


# ----------------------------------------------------------------------------- all results
def build():
    res = {}
    # same projected disk area
    res["heli"] = config("Helicopter (single rotor + tail)", 1, R_H, has_tail=True, label="Helicopter")
    res["coax_same"] = config("Coaxial bicopter, same blades on both rotors", 1, R_H, coax=True,
                              label="Coaxial (2x blade area)")
    res["coax_half"] = config("Coaxial bicopter, half-chord blades (same blade area)", 1, R_H, coax=True,
                              sigma=SIGMA / 2, label="Coaxial (same blade area)")
    res["quad_area"] = config("Quadcopter, 4 x 8.5 in (same disk area)", 4, R_H / 2, label="Quad 8.5\"")
    res["hex_area"] = config("Hexacopter, 6 x 6.9 in (same disk area)", 6, R_H / math.sqrt(6), label="Hex 6.9\"")
    # same footprint (enclosing circle 431 mm)
    res["coax_foot"] = res["coax_same"]
    res["quad_foot"] = config("Quadcopter, 4 x 7.0 in (same footprint)", 4, R_QUAD_FOOT, label="Quad 7.0\"")
    res["hex_foot"] = config("Hexacopter, 6 x 5.7 in (same footprint)", 6, R_HEX_FOOT, label="Hex 5.7\"")
    r_ours = D_FOOT / (1 + LAMBDA_OURS)
    res["heli_foot"] = config("Helicopter, our tail layout (same footprint)", 1, r_ours, has_tail=True,
                              tail_scale=r_ours / R_H, label="Heli, our tail")
    r_comp = D_FOOT / (1 + LAMBDA_COMPACT)
    res["heli_foot_c"] = config("Helicopter, compact tail (same footprint)", 1, r_comp, has_tail=True,
                                tail_scale=r_comp / R_H, label="Heli, compact tail")
    res["quad5"] = config("Quadcopter, 4 x 5 in (racing-size props)", 4, 0.0635, label="Quad 5\"")
    # swashplate vs swashplateless (our airframe)
    res["sp_less_bal"] = config("Swashplateless helicopter, CG balanced", 1, R_H, has_tail=True,
                                a_rip=A_CTRL_RMS, label="Swashplateless, balanced")
    res["sp_less_flown"] = config("Swashplateless helicopter, trim as flown (LOG159)", 1, R_H, has_tail=True,
                                  a_rip=A_RMS_FLOWN, label="Swashplateless, as flown")
    res["sp_plate"] = config("Swashplate helicopter (2 servos + plate, +30 g)", 1, R_H, has_tail=True,
                             mass=MASS + DM_SWASH, extra=P_SERVO, label="Swashplate")
    res["sp_plate_lo"] = config("swashplate, light", 1, R_H, has_tail=True, mass=MASS + DM_SWASH_LO, extra=P_SERVO)
    res["sp_plate_hi"] = config("swashplate, heavy", 1, R_H, has_tail=True, mass=MASS + DM_SWASH_HI, extra=P_SERVO)
    res["sp_less_bal_lo"] = config("balanced, quiet control", 1, R_H, has_tail=True, a_rip=100.0)
    res["sp_less_bal_hi"] = config("balanced, busy control", 1, R_H, has_tail=True, a_rip=190.0)
    res["sp_less_flown_lo"] = config("as flown, R high", 1, R_H, has_tail=True, a_rip=A_RMS_FLOWN, r_sigma=R_SIGMA_HI)
    res["sp_less_flown_hi"] = config("as flown, R low", 1, R_H, has_tail=True, a_rip=A_RMS_FLOWN, r_sigma=R_SIGMA_LO)
    # generic example of an offset CG: steady trim EX_TRIM plus control activity
    a_ex = math.hypot(EX_TRIM, A_CTRL_RMS)
    res["sp_less_ex"] = config("Swashplateless helicopter, example CG offset", 1, R_H, has_tail=True, a_rip=a_ex)
    res["sp_less_ex_lo"] = config("example, R high", 1, R_H, has_tail=True, a_rip=a_ex, r_sigma=R_SIGMA_HI)
    res["sp_less_ex_hi"] = config("example, R low", 1, R_H, has_tail=True, a_rip=a_ex, r_sigma=R_SIGMA_LO)
    # bench check: 4S, trim ~350 units (pitch bench, earlier report) plus control activity
    a_bench = math.hypot(350.0, A_CTRL_RMS)
    res["bench_model"] = res["heli"]["P_e"] + ripple_loss(a_bench, v_batt=V_BATT_BENCH)
    res["a_bench"] = a_bench
    res["coax_sp_less_bal"] = config("Swashplateless coaxial, CG balanced", 1, R_H, coax=True,
                                     a_rip=A_CTRL_RMS, rip_share=0.5, label="Swashplateless coaxial")
    # sensitivity: all drive efficiencies equal, turbulent-like Re exponent
    sens = {}
    for key, kw in (("heli", dict(n_rot=1, radius=R_H, has_tail=True)),
                    ("coax_same", dict(n_rot=1, radius=R_H, coax=True)),
                    ("coax_half", dict(n_rot=1, radius=R_H, coax=True, sigma=SIGMA / 2)),
                    ("quad_area", dict(n_rot=4, radius=R_H / 2)),
                    ("quad_foot", dict(n_rot=4, radius=R_QUAD_FOOT))):
        sens[key] = dict(
            eta_equal=config(key, eta=0.785, **kw)["P_e"],
            n02=config(key, n_re=N_RE_LO, **kw)["P_e"],
            both=config(key, eta=0.785, n_re=N_RE_LO, **kw)["P_e"],
            kcoax_lo=config(key, kcoax=KCOAX_EQ, **kw)["P_e"] if kw.get("coax") else None,
            kcoax_hi=config(key, kcoax=1.0, **kw)["P_e"] if kw.get("coax") else None,
        )
    res["sens"] = sens
    return res


BASE = build()


# ----------------------------------------------------------------------------- missions
MISSION_KEYS = [
    ("coax_sp_less_bal", "Coaxial bicopter, swashplateless, CG balanced"),
    ("sp_plate", "Helicopter, swashplate"),
    ("sp_less_bal", "Helicopter, swashplateless, CG balanced"),
    ("quad_area", "Quadcopter 4 × 8.5″ (same disk area)"),
    ("quad_foot", "Quadcopter 4 × 7.0″ (same footprint)"),
]


def mission(p_e):
    t_e = E_USABLE_WH / p_e * 60
    sorties = 24 * 60 / t_e
    return dict(P_e=p_e, t_e=t_e, sorties_day=sorties, airframes=1 + math.ceil(SWAP_MIN / t_e),
                sorties_month=30 * sorties)


def missions():
    out = []
    for key, label in MISSION_KEYS:
        p = MEAS_FLIGHT_W if key == "flown" else BASE[key]["P_e"]
        out.append(dict(mission(p), key=key, label=label))
    return out


# ----------------------------------------------------------------------------- cost (illustrative inputs)
# acquisition: propulsion, rotor, cyclic actuation and frame (USD, hobby-grade parts); the flight controller,
# sensors and battery are common to all layouts and left out. maint: wear parts per flight hour.
COST = {
    "sp_less_bal": dict(acq=121, maint=0.10, bom="main motor 35, main ESC 20, tail motor 10, tail ESC 8, "
                        "hinged hub 12, blades 15, tail prop 1, frame and boom 20"),
    "sp_plate": dict(acq=159, maint=0.30, bom="main motor 35, main ESC 20, tail motor 10, tail ESC 8, rigid hub 5, "
                     "2 servos 30, swashplate and links 15, blades 15, tail prop 1, frame and boom 20"),
    "coax_sp_less_bal": dict(acq=165, maint=0.25, bom="2 motors 50, 2 ESCs 36, 2 hinged hubs 24, 2 blade sets 30, "
                             "coaxial mast and bearings 25"),
    "quad_area": dict(acq=119, maint=0.15, bom="4 motors 48, 4-in-1 ESC 40, props 6, frame 25"),
    "quad_foot": dict(acq=115, maint=0.15, bom="4 motors 44, 4-in-1 ESC 40, props 6, frame 25"),
}
C_BATT_CYCLE = 40.0 / 300       # pack price / cycle life (USD per cycle)
C_SWAP = 0.50                   # handling per sortie: operator time or charging-station wear (USD)
C_KWH = 0.20


def cost_per_hour(key, life_h):
    p = BASE[key]["P_e"]
    t_e = E_USABLE_WH / p * 60
    c = COST[key]
    return c["acq"] / life_h + 60 / t_e * (C_BATT_CYCLE + C_SWAP) + c["maint"] + p / 1000 * C_KWH


def cost_crossover(a, b):
    """Service life (h) above which configuration a is cheaper per hour than b (None if never)."""
    ra = cost_per_hour(a, 1e12)
    rb = cost_per_hour(b, 1e12)
    da = COST[a]["acq"] - COST[b]["acq"]
    if ra >= rb:
        return None
    return da / (rb - ra)


# ----------------------------------------------------------------------------- reliability (parts count)
SERVO_K, SERVO_K_LO, SERVO_K_HI = 3.0, 1.0, 5.0     # servo failure rate in units of a motor's


def rel_units(key, k=SERVO_K):
    return {
        "sp_less_bal": 4 + 0.5,                       # main + tail motor and ESC, one hinge pair
        "coax_sp_less_bal": 4 + 2 * 0.5 + 0.5,        # 2 motors + 2 ESCs, two hinge pairs, coaxial shaft bearing
        "quad_area": 8.0,                             # 4 motors + 4 ESC channels, all single points of failure
        "sp_plate": 4 + 2 * k + 1.0,                  # + 2 cyclic servos + swashplate links
    }[key]


def summary():
    r = BASE
    out = []
    out.append(f"T_req {T_REQ:.3f} N, A {A_H:.4f} m2, DL(weight) {W / A_H:.1f} N/m2, v_tip {VT_H:.1f} m/s, "
               f"C_T {CT_H:.5f}, C_T/sigma {CT_SIGMA:.3f}, mean CL {6 * CT_SIGMA:.2f}")
    out.append(f"P_ideal {P_IDEAL_H:.2f} W, kappa P_i {KAPPA * P_IDEAL_H:.2f}, P0 {P0_H:.2f} W, Cd0 {CD0_H:.4f} at Re {RE_H:.0f}, "
               f"chord {CHORD_H * 1000:.1f} mm, v_i {math.sqrt(T_REQ / (2 * RHO * A_H)):.2f} m/s")
    out.append(f"coax equal thrust: kappa_int {KINT_EQ:.4f}, P/P_single {KCOAX_EQ:.4f}; torque balanced: kappa_int "
               f"{KINT_TB:.4f}, P/P_single {KCOAX_TB:.4f}, upper share {TU_TB:.3f}")
    for k in ("heli", "coax_same", "coax_half", "quad_area", "hex_area", "coax_foot", "quad_foot", "hex_foot",
              "heli_foot", "heli_foot_c", "quad5", "sp_less_bal", "sp_less_flown", "sp_plate", "coax_sp_less_bal"):
        c = r[k]
        out.append(f"{k:16s} R {c['R'] * 1000:6.1f} mm A {c['A_proj']:.4f} DL {c['DL']:6.1f} rpm {c['rpm']:6.0f} "
                   f"Re {c['Re']:7.0f} Cd0 {c['cd0']:.4f} FM {c['FM']:.3f} | ind {c['P_ind']:5.1f} prof {c['P_prof']:5.1f} "
                   f"drive {c['P_drive_loss']:5.1f} tail {c['P_tail']:4.1f} rip {c['P_ripple']:5.1f} -> {c['P_e']:6.1f} W "
                   f"{c['gpw']:5.2f} g/W  {c['endurance_min']:5.1f} min")
    out.append("pack fractions: " + ", ".join(f"{k} {v:.3f}" for k, v in PACK.items()))
    out.append(f"lambda ours {LAMBDA_OURS:.3f}; quad foot R {R_QUAD_FOOT * 1000:.1f} mm ({R_QUAD_FOOT * 2 / 0.0254:.2f} in), "
               f"hex {R_HEX_FOOT * 1000:.1f} mm ({R_HEX_FOOT * 2 / 0.0254:.2f} in)")
    out.append(f"tail: T_t {r['heli']['T_tail']:.3f} N, P_tail_e {r['heli']['P_tail']:.2f} W "
               f"({100 * r['heli']['P_tail'] / (r['heli']['P_shaft'] / ETA_MAIN):.1f} % of main electrical)")
    out.append(f"ripple coeff 6S {ripple_coeff():.3e} W/unit^2; flown {ripple_loss(A_RMS_FLOWN):.1f} W "
               f"[{ripple_loss(A_RMS_FLOWN, r_sigma=R_SIGMA_HI):.1f}..{ripple_loss(A_RMS_FLOWN, r_sigma=R_SIGMA_LO):.1f}]; "
               f"dV {A_TRIM_FLOWN / DSHOT_SPAN * V_BATT_FLIGHT:.2f} V dI {A_TRIM_FLOWN / DSHOT_SPAN * V_BATT_FLIGHT / R_SIGMA:.1f} A "
               f"dQ {KT_MAIN * A_TRIM_FLOWN / DSHOT_SPAN * V_BATT_FLIGHT / R_SIGMA:.3f} N m vs hover Q {r['heli']['Q_each']:.3f}")
    out.append(f"cyclic per cm CG: {math.degrees(cyclic_per_cg()) / 100:.2f} deg/cm; rotor tau {rotor_time_constant():.3f} s")
    out.append(f"measured: bench {MEAS_BENCH_W:.0f} W ({MASS * 1000 / MEAS_BENCH_W:.2f} g/W), flight {MEAS_FLIGHT_W:.0f} W "
               f"({MASS * 1000 / MEAS_FLIGHT_W:.2f} g/W)")
    out.append(f"bench model {r['bench_model']:.1f} W (a_rms {r['a_bench']:.0f}); flown band "
               f"{r['sp_less_flown_lo']['P_e']:.1f}..{r['sp_less_flown_hi']['P_e']:.1f}; balanced band "
               f"{r['sp_less_bal_lo']['P_e']:.1f}..{r['sp_less_bal_hi']['P_e']:.1f}; plate band "
               f"{r['sp_plate_lo']['P_e']:.1f}..{r['sp_plate_hi']['P_e']:.1f}")
    for m in missions():
        out.append(f"mission {m['key']:16s} {m['P_e']:6.1f} W {m['t_e']:5.1f} min {m['sorties_day']:6.1f}/day "
                   f"airframes {m['airframes']} month {m['sorties_month']:.0f}")
    for key in COST:
        out.append(f"cost {key:16s} L=5h {cost_per_hour(key, 5):6.2f}  L=50h {cost_per_hour(key, 50):5.2f}  "
                   f"L=500h {cost_per_hour(key, 500):5.2f}  L=inf {cost_per_hour(key, 1e12):5.2f}")
    for a, b in (("coax_sp_less_bal", "sp_less_bal"), ("coax_sp_less_bal", "quad_area"),
                 ("coax_sp_less_bal", "quad_foot"), ("sp_less_bal", "quad_area"), ("sp_plate", "sp_less_bal")):
        x = cost_crossover(a, b)
        out.append(f"crossover {a} beats {b} above {x if x is None else round(x)} h")
    out.append("reliability units: " + ", ".join(f"{k} {rel_units(k):.1f}" for k in
                                                  ("sp_less_bal", "coax_sp_less_bal", "quad_area", "sp_plate")))
    s = r["sens"]
    for k, v in s.items():
        out.append(f"sens {k:10s} eta_equal {v['eta_equal']:.1f} n0.2 {v['n02']:.1f} both {v['both']:.1f} "
                   f"kcoax lo/hi {v['kcoax_lo'] and round(v['kcoax_lo'], 1)} / {v['kcoax_hi'] and round(v['kcoax_hi'], 1)}")
    return "\n".join(out)


if __name__ == "__main__":
    print(summary())
