// =====================================================
// governor.h - main rotor RPM governor
//
// Holds the rotor at a commanded RPM whatever the battery voltage, cyclic
// load or yaw: lift ~ RPM^2, and the cyclic phase was measured at one RPM.
//
//   DShot = govFF * rpm_sp + govFF0          (feed-forward, from bench data)
//         + govKp * e + govKi * integral(e)  (e = rpm_sp - rpm)
//
// The setpoint moves towards the target at govRamp rpm/s (smooth spool-up,
// no yaw kick). Target 0 = motor off immediately (throttle stick down).
// =====================================================
#pragma once

struct GovState {
    bool  active = false;
    float target = 0;        // requested RPM
    float sp = 0;            // ramped setpoint
    float integ = 0;
    float out = 0;           // DShot base sent to the ISR
} gov;

float govUpdate(float targetRpm, float dt) {
    gov.target = targetRpm;
    if (targetRpm <= 0) {
        gov.active = false;
        gov.sp = 0;
        gov.integ = 0;
        gov.out = 0;
        govSpRate = NAN;                     // yaw spin-up FF falls back to the measured RPM
        return 0;
    }
    float rpm = fabsf(rpmFiltered);
    if (!gov.active) {
        gov.active = true;
        gov.sp = rpm;                        // start from the speed it has now
        gov.integ = 0;
    }

    float step = P.govRamp * dt;
    float spOld = gov.sp;
    if (gov.sp < targetRpm) gov.sp = fminf(gov.sp + step, targetRpm);
    else gov.sp = fmaxf(gov.sp - step, targetRpm);
    govSpRate = dt > 0 ? (gov.sp - spOld) / dt : 0.0f;

    float e = gov.sp - rpm;
    float ff = P.govFF * gov.sp + P.govFF0;
    float lo = (float)DSHOT_MIN, hi = P.mainMax;
    float newInteg = constrain(gov.integ + P.govKi * e * dt, -P.govIntMax, P.govIntMax);
    float out = ff + P.govKp * e + newInteg;

    // anti-windup: keep the integral when the output is at a limit it would push further into
    if (!((out > hi && e > 0) || (out < lo && e < 0))) gov.integ = newInteg;
    gov.out = constrain(ff + P.govKp * e + gov.integ, lo, hi);
    return gov.out;
}
