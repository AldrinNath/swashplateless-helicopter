// =====================================================
// yaw.h - tail rotor yaw control, two cascaded loops
//
//   heading loop (yawMode 2):  rate_sp = hdgKp * (heading_sp - yaw) + stick rate
//   rate loop    (yawMode 1/2): u = Kp*e + Ki*integral(e) - Kd*d(rate)/dt
//                               e = rate_sp - r   (r + = nose right, deg/s)
//   tail DShot = feed-forward - tailDir * u
//     yawFFMode 0: tailRatio * main DShot
//     yawFFMode 1: yawFF0 + yawFFk * sqrt(rpm^2 + yawFFacc * dRPM/dt)   (static + spin-up)
//   gains scaled by yawSchedRpm / rpm when yawSchedRpm > 0 (tail authority ~ rpm)
//   (model and identification: heli_gui/heli/yaw_model.py)
//
// tailDir = +1 when more tail thrust turns the nose LEFT (main rotor turning
// CCW seen from above). A wrong tailDir makes the loop push the wrong way:
// the yaw rate then runs away and the 'yawRunaway' failsafe cuts the motors.
//
// Runs once per IMU sample (1 kHz) from loop(). Inactive (tail = 0 and the
// integral reset) while the main motor is stopped.
// =====================================================
#pragma once

struct YawState {
    bool  active = false;      // closed loop running this sample
    float hdgSp = 0;           // heading setpoint (deg, same frame as yawDeg)
    float rateSp = 0;          // rate setpoint (deg/s)
    float guiRate = 0;         // 'yawrate' command (rate mode, GUI-armed)
    float rateF = 0;           // filtered yaw rate
    float prevRateF = 0;
    float dF = 0;              // filtered derivative of the rate
    float integ = 0;
    float pTerm = 0, iTerm = 0, dTerm = 0, u = 0;
    float ff = 0;
    float wdot = 0;            // filtered main rotor acceleration (rpm/s)
    float prevRpm = 0;
    float sched = 1;           // gain scale yawSchedRpm / rpm
    float tailOut = 0;        // DShot command for the tail (0 = stop)
    uint32_t runawaySinceMs = 0;
} yaw;

inline float wrap180(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

// Tail command that cancels the rotor torque on its own.
// Torque ~ rpm^2 and tail thrust ~ tail_rpm^2, so the tail speed must be a fixed
// multiple of the main rotor speed: the feed-forward is a straight line in main RPM
// (yawFFMode 1). The old form (tailRatio * main DShot) drifts with RPM because the
// main motor's DShot-vs-RPM line has an offset.
//
// Spin-up / spin-down (yawFFacc = A): the motor torque is drag + J*dW/dt, so the
// body feels the torque of an equivalent speed W_eq^2 = W^2 + A*dW/dt with
// A = J*(pi/30)/k_Q. The tail is fed that speed: it reacts to throttle changes
// at the same moment as the torque instead of waiting for the integral.
float yawFeedForward(float mainCmd) {
    if (mainCmd <= 0) return 0;
    if (P.yawFFMode > 0.5f) {
        float w = fabsf(rpmFiltered);
        float weq2 = w * w + P.yawFFacc * yaw.wdot;
        return fmaxf(0.0f, P.yawFFk * sqrtf(fmaxf(0.0f, weq2)) + P.yawFF0);
    }
    return P.tailRatio * mainCmd;
}

// Main rotor acceleration for the spin-up feed-forward (call every sample).
// With the governor running, its ramped setpoint slope is used: it is what the
// rotor is being driven to do, it is known in advance and it carries none of the
// 1/rev speed ripple the torque-modulation cyclic puts on the measured RPM
// (differentiating that ripple gave +-4000 rpm/s of noise in flight, LOG011).
float govSpRate = NAN;         // rpm/s, written by governor.h; NAN = governor off
void yawUpdateRotorAccel(float dt) {
    float w = fabsf(rpmFast);
    float d;
    if (!isnan(govSpRate)) d = govSpRate;
    else if (P.govOn > 0.5f) d = 0.0f;   // governor enabled but idle (throttle cut / spin-down):
                                         // the measured derivative is ripple noise -> no spin-up term
                                         // (LOG024: tail spikes to 1400 after the cut)
    else d = constrain((w - yaw.prevRpm) / dt, -20000.0f, 20000.0f);
    yaw.prevRpm = w;
    float a = dt / (dt + 1.0f / (2.0f * PI * P.yawAccHz));
    yaw.wdot += a * (d - yaw.wdot);
}

// Tail authority grows in proportion to main RPM (tail speed ~ main speed and
// dThrust/dCmd ~ tail speed): scale the gains back to the tuning point.
float yawGainScale() {
    if (P.yawSchedRpm < 1.0f) return 1.0f;
    float w = fabsf(rpmFiltered);
    if (w < 500.0f) return 1.0f;
    return constrain(P.yawSchedRpm / w, 0.5f, 2.0f);
}

// true while flying on the RC (and during the RC-lost landing) with rcFlightModes = 1:
// yaw is forced to heading hold and the cyclic to angle mode, whatever the
// parameters / CH6 say. Set every loop by heli_bringup.ino.
bool flightModesForced = false;

// Effective mode: forced flight mode, parameter, or the RC mode switch if yawModeSw = 1
int yawModeNow() {
    if (flightModesForced) return 2;
    if (P.yawModeSw > 0.5f && rcOk()) return rcModeSwitch();
    return constrain((int)(P.yawMode + 0.5f), 0, 2);
}

// Start from the current state: no jump when the loop engages
void yawReset() {
    yaw.hdgSp = yawDeg;
    yaw.rateF = gyrB[2];
    yaw.prevRateF = gyrB[2];
    yaw.dF = 0;
    yaw.integ = 0;
    yaw.guiRate = 0;
    yaw.pTerm = yaw.iTerm = yaw.dTerm = yaw.u = 0;
}

// stickRate: yaw stick command in deg/s (0 when there is no stick)
void yawUpdate(float dt, float stickRate, float mainCmd) {
    int mode = yawModeNow();
    bool mainRunning = mainCmd > 0;

    // filtered rate and derivative (first-order low-pass)
    float a = dt / (dt + 1.0f / (2.0f * PI * P.yawLpfHz));
    yaw.rateF += a * (gyrB[2] - yaw.rateF);
    float d = (yaw.rateF - yaw.prevRateF) / dt;
    yaw.prevRateF = yaw.rateF;
    yaw.dF += a * (d - yaw.dF);

    yawUpdateRotorAccel(dt);
    yaw.sched = yawGainScale();
    yaw.ff = yawFeedForward(mainCmd);

    if (mode == 0 || !mainRunning) {
        // open loop / main stopped: hold the setpoint on the current heading
        bool wasActive = yaw.active;
        yaw.active = false;
        yaw.hdgSp = yawDeg;
        yaw.integ = 0;
        yaw.rateSp = stickRate;
        yaw.pTerm = yaw.iTerm = yaw.dTerm = yaw.u = 0;
        yaw.tailOut = 0;
        if (wasActive) yaw.guiRate = 0;
        return;
    }

    if (!yaw.active) {
        yawReset();
        yaw.active = true;
    }

    // outer loop
    if (mode == 2) {
        yaw.hdgSp = wrap180(yaw.hdgSp + stickRate * dt);
        float err = wrap180(yaw.hdgSp - yawDeg);
        yaw.rateSp = constrain(P.hdgKp * err + stickRate, -P.yawRateMax, P.yawRateMax);
    } else {
        yaw.hdgSp = yawDeg;
        yaw.rateSp = constrain(stickRate + yaw.guiRate, -P.yawRateMax, P.yawRateMax);
    }

    // inner loop (D on measurement: no kick on setpoint steps)
    float e = yaw.rateSp - yaw.rateF;
    // gain scheduling scales what goes INTO the integral, never the stored value: no jumps
    float sc = yaw.sched;
    yaw.pTerm = sc * P.yawKp * e;
    yaw.dTerm = -sc * P.yawKd * yaw.dF;
    float newInteg = constrain(yaw.integ + sc * P.yawKi * e * dt, -P.yawIntMax, P.yawIntMax);

    float u = constrain(yaw.pTerm + newInteg + yaw.dTerm, -P.yawMaxOut, P.yawMaxOut);
    float dir = P.tailDir < 0 ? -1.0f : 1.0f;
    float tail = yaw.ff - dir * u;
    float lo = (float)DSHOT_MIN, hi = fminf(P.tailMax, (float)DSHOT_MAX);

    // anti-windup: keep the old integral when the tail is saturated and the
    // integral would push it further into the limit
    bool satHigh = tail > hi, satLow = tail < lo;
    float tailDelta = -dir * (newInteg - yaw.integ);
    if (!((satHigh && tailDelta > 0) || (satLow && tailDelta < 0))) yaw.integ = newInteg;

    yaw.iTerm = yaw.integ;
    yaw.u = constrain(yaw.pTerm + yaw.iTerm + yaw.dTerm, -P.yawMaxOut, P.yawMaxOut);
    yaw.tailOut = constrain(yaw.ff - dir * yaw.u, lo, hi);
}

// true while |r| has been above the runaway limit for 0.3 s with the loop active
bool yawRunawayDetected() {
    if (!yaw.active || fabsf(gyrB[2]) < P.yawRunaway) {
        yaw.runawaySinceMs = 0;
        return false;
    }
    if (yaw.runawaySinceMs == 0) yaw.runawaySinceMs = millis() | 1;
    return millis() - yaw.runawaySinceMs > 300;
}
