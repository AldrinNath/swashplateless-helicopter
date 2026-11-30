"""Hover performance of the swashplateless helicopter (no GUI code here).

Main rotor thrust uses T = K_T * rpm^2. The default K_T comes from a blade
element model of the Tarot 1555 blades moved out to a 431 mm hinged hub,
calibrated to typical 15x5.5 carbon-prop data (static C_T 0.065..0.085).
Replace it with the value fitted from your own thrust test as soon as you
have one - that is far more accurate than any model.

Power uses momentum theory with a figure of merit; the tail rotor must cancel
the main rotor torque Q = P / omega at the tail arm.
"""

import math
from dataclasses import dataclass, field

G = 9.81
RHO_REF = 1.20                # density the model K_T refers to

K_T_MODEL = 8.61e-7           # N per rpm^2   (model, C_T 0.075)
K_T_LOW = 7.46e-7             # pessimistic   (C_T 0.065)
K_T_HIGH = 9.76e-7            # optimistic    (C_T 0.085)


def air_density(alt_m, temp_c):
    pressure = 101325.0 * (1.0 - 2.25577e-5 * alt_m) ** 5.25588
    return pressure / (287.05 * (temp_c + 273.15))


def dshot_from_fraction(frac):
    return 48.0 + max(0.0, min(1.0, frac)) * 1999.0


@dataclass
class HoverInputs:
    mass_g: float = 610.0
    rotor_d_mm: float = 431.0
    download_pct: float = 5.0          # fuselage blockage / tail interference
    alt_m: float = 0.0
    temp_c: float = 25.0
    fm: float = 0.60                   # figure of merit, small rotors 0.5..0.65
    k_t: float = K_T_MODEL             # N/rpm^2 at RHO_REF
    main_kv: float = 330.0
    battery_v: float = 22.2
    drive_eff: float = 0.80            # motor + ESC
    rpm_limit: float = 5000.0
    tail_arm_mm: float = 313.0
    tail_d_in: float = 5.0
    tail_ct: float = 0.11              # 5" 2-blade ~0.09-0.11, 3-blade ~0.14-0.16
    tail_kv: float = 2300.0
    tail_fm: float = 0.50
    yaw_margin: float = 1.5            # tail thrust reserve for yaw control
    blade_mass_g: float = 15.0
    blade_cg_mm: float = 110.0         # blade CG distance from the shaft


@dataclass
class HoverResult:
    rows: list = field(default_factory=list)      # (section, label, value, unit)
    warnings: list = field(default_factory=list)
    values: dict = field(default_factory=dict)


def hover(inp: HoverInputs) -> HoverResult:
    res = HoverResult()
    v = res.values

    rho = air_density(inp.alt_m, inp.temp_c)
    weight = inp.mass_g / 1000.0 * G
    thrust = weight * (1.0 + inp.download_pct / 100.0)
    radius = inp.rotor_d_mm / 2000.0
    area = math.pi * radius ** 2
    k_t = inp.k_t * rho / RHO_REF

    rpm = math.sqrt(thrust / k_t)
    rpm_lo = math.sqrt(thrust / (K_T_HIGH * rho / RHO_REF))
    rpm_hi = math.sqrt(thrust / (K_T_LOW * rho / RHO_REF))
    omega = rpm * 2 * math.pi / 60
    tip = omega * radius

    vi = math.sqrt(thrust / (2 * rho * area))
    p_ideal = thrust * vi
    p_shaft = p_ideal / inp.fm
    torque = p_shaft / omega
    ct_heli = thrust / (rho * area * tip ** 2)
    p_elec = p_shaft / inp.drive_eff

    no_load = inp.main_kv * inp.battery_v
    usable = min(0.85 * no_load, inp.rpm_limit)
    thr_frac = rpm / (0.92 * no_load) if no_load > 0 else float("nan")
    tw_max = k_t * usable ** 2 / weight

    # tail rotor
    arm = inp.tail_arm_mm / 1000.0
    d_t = inp.tail_d_in * 0.0254
    a_t = math.pi * (d_t / 2) ** 2
    tail_thrust = torque / arm
    n_t = math.sqrt(tail_thrust / (inp.tail_ct * rho * d_t ** 4))
    tail_rpm = n_t * 60
    tail_rpm_max = tail_rpm * math.sqrt(inp.yaw_margin)
    tail_p = tail_thrust ** 1.5 / math.sqrt(2 * rho * a_t) / inp.tail_fm
    tail_no_load = inp.tail_kv * inp.battery_v
    tail_frac = tail_rpm / (0.92 * tail_no_load) if tail_no_load > 0 else float("nan")
    tail_frac_max = tail_rpm_max / (0.92 * tail_no_load) if tail_no_load > 0 else float("nan")
    main_cmd = dshot_from_fraction(thr_frac)
    tail_cmd = dshot_from_fraction(tail_frac)
    roll_trim = math.degrees(math.atan2(tail_thrust, thrust))

    # blade loads
    cf_hover = inp.blade_mass_g / 1000.0 * omega ** 2 * inp.blade_cg_mm / 1000.0
    om_lim = inp.rpm_limit * 2 * math.pi / 60
    cf_limit = inp.blade_mass_g / 1000.0 * om_lim ** 2 * inp.blade_cg_mm / 1000.0

    total_elec = p_elec + tail_p / 0.75 + 2.0

    v.update(rpm=rpm, rpm_lo=rpm_lo, rpm_hi=rpm_hi, torque=torque, p_shaft=p_shaft, tail_thrust=tail_thrust,
             tail_rpm=tail_rpm, tail_rpm_max=tail_rpm_max, main_cmd=main_cmd, tail_cmd=tail_cmd,
             tail_ratio=tail_cmd / main_cmd if main_cmd > 0 else float("nan"), rho=rho, thrust=thrust,
             roll_trim=roll_trim, tw_max=tw_max, current=total_elec / inp.battery_v)

    add = res.rows.append
    add(("Air / loading", "Air density", f"{rho:.3f}", "kg/m3"))
    add(("Air / loading", "Weight", f"{weight:.2f}", "N"))
    add(("Air / loading", "Thrust needed (with download)", f"{thrust:.2f}  ({thrust / G * 1000:.0f} g)", "N"))
    add(("Air / loading", "Disk area / disk loading", f"{area:.4f} / {thrust / area:.1f}", "m2 / N/m2"))
    add(("Main rotor", "HOVER RPM (this K_T)", f"{rpm:.0f}", "rpm"))
    add(("Main rotor", "Model band (C_T 0.085 .. 0.065)", f"{rpm_lo:.0f} .. {rpm_hi:.0f}", "rpm"))
    add(("Main rotor", "Tip speed / Mach", f"{tip:.0f} / {tip / 343:.2f}", "m/s / -"))
    add(("Main rotor", "Rotor C_T (heli convention)", f"{ct_heli:.4f}", "-"))
    add(("Main rotor", "Induced velocity", f"{vi:.2f}", "m/s"))
    add(("Main rotor", "Ideal / shaft power (FM)", f"{p_ideal:.1f} / {p_shaft:.1f}", "W"))
    add(("Main rotor", "Rotor torque", f"{torque:.3f}", "N m"))
    add(("Main rotor", "Hover throttle (approx)", f"{thr_frac * 100:.0f} %  (DShot ~{main_cmd:.0f})", ""))
    add(("Main rotor", "Max thrust / weight", f"{tw_max:.2f}", "at %.0f rpm" % usable))
    add(("Tail rotor", "Anti-torque thrust", f"{tail_thrust:.3f}  ({tail_thrust / G * 1000:.0f} g)", "N"))
    add(("Tail rotor", "Tail RPM at hover", f"{tail_rpm:.0f}", "rpm"))
    add(("Tail rotor", f"Tail RPM with x{inp.yaw_margin:g} yaw reserve", f"{tail_rpm_max:.0f}", "rpm"))
    add(("Tail rotor", "Tail / main RPM ratio", f"{tail_rpm / rpm:.2f}", "constant: both scale with rpm"))
    add(("Tail rotor", "Tail power", f"{tail_p:.1f}", "W"))
    add(("Tail rotor", "Tail throttle hover / max", f"{tail_frac * 100:.0f} % / {tail_frac_max * 100:.0f} %", ""))
    add(("Tail rotor", "Suggested firmware tailRatio", f"{v['tail_ratio']:.3f}", "tail DShot per main DShot"))
    add(("Tail rotor", "Roll trim to cancel tail thrust", f"{roll_trim:.1f}", "deg"))
    add(("Electrical", "Electrical power (main+tail+avionics)", f"{total_elec:.0f}", "W"))
    add(("Electrical", "Hover current", f"{total_elec / inp.battery_v:.2f}", f"A at {inp.battery_v:g} V"))
    add(("Blades", "Centrifugal pull per blade at hover", f"{cf_hover:.0f}  ({cf_hover / G:.1f} kgf)", "N"))
    add(("Blades", f"... at the {inp.rpm_limit:.0f} rpm limit", f"{cf_limit:.0f}  ({cf_limit / G:.1f} kgf)", "N"))

    if thr_frac > 0.65:
        res.warnings.append(f"Hover needs ~{thr_frac * 100:.0f}% throttle at {inp.battery_v:g} V: little room left for "
                            "climb and for the torque-modulation cyclic. Use a higher voltage (5S/6S).")
    if tw_max < 1.5:
        res.warnings.append(f"Max thrust/weight only {tw_max:.2f} - aim for 1.6 or more.")
    if tail_no_load > 40000:
        res.warnings.append(f"Tail motor no-load speed {tail_no_load:.0f} rpm at {inp.battery_v:g} V. A 2300KV motor is "
                            "usually rated 3-4S: keep the firmware tailMax low and check the motor/ESC rating.")
    if tail_frac_max > 0.9:
        res.warnings.append("Tail motor near full throttle for the yaw reserve - bigger/higher-pitch tail prop needed.")
    if tip / 343 > 0.5:
        res.warnings.append("Tip Mach above 0.5 - noisy and inefficient.")
    if rpm > 2500:
        res.warnings.append("Hover above 2500 rpm: if these are the printed blades rated for 2500 rpm, the blade/hinge "
                            f"load at hover is {(rpm / 2500) ** 2:.2f}x the rated load. Spin-test behind a shield first.")
    return res


def fit_thrust(points):
    """points: [(rpm, thrust_g)] -> (K_T in N/rpm^2, R^2). Fit T = K * rpm^2 through zero."""
    pts = [(r, t) for r, t in points if r > 0]
    if len(pts) < 2:
        return None, None
    num = sum(t / 1000 * G * r ** 2 for r, t in pts)
    den = sum(r ** 4 for r, _ in pts)
    k = num / den
    ys = [t / 1000 * G for _, t in pts]
    mean = sum(ys) / len(ys)
    ss_res = sum((y - k * r ** 2) ** 2 for (r, _), y in zip(pts, ys))
    ss_tot = sum((y - mean) ** 2 for y in ys)
    r2 = 1 - ss_res / ss_tot if ss_tot > 0 else 1.0
    return k, r2
