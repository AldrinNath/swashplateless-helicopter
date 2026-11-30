// =====================================================
// cyclic.h - roll / pitch control through 1/rev torque modulation
//
// The ISR adds to the main throttle:
//   R*cos(theta - phase) + P*cos(theta - phase - pitchSign*90deg)
// theta = rotor angle (encoder), phase = rotor angle of maximum +roll moment
// (identified with the phase sweep below, RPM dependent: cycPhaseSlope).
//
// Per axis, cascaded (cycMode 3), like the yaw loops:
//   angle P:  rate_sp = angKp * (angle_sp - angle)
//   rate PID: amp = Kp*e + Ki*integral(e) - Kd*d(rate)/dt
// cycMode 2 = rate loop only, 1 = open loop (stick / GUI -> amplitude).
// Gyro p/q are notched at 1x and 2x rotor speed (the cyclic itself shakes
// the airframe at these frequencies) and low-passed before the loops.
//
// Phase sweep ('cycsweep amp steps pulse_ms rest_ms', GUI-armed, main running):
// short cyclic pulses at evenly spaced phases (each followed by the opposite
// phase), printing the roll/pitch rate change of each pulse:
//   SWP,i,phase_deg,dp,dq,droll,dpitch,rpm      ...  SWP_END,rpm_mean
// The GUI fits these to get cycPhase and cycPitchSign.
// =====================================================
#pragma once

// ---------- biquad (notch / low-pass), direct form II transposed
struct Biquad {
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
};

void bqPass(Biquad &f) { f.b0 = 1; f.b1 = f.b2 = f.a1 = f.a2 = 0; }

void bqNotch(Biquad &f, float f0, float fs, float q) {
    float w = 2.0f * PI * f0 / fs, alpha = sinf(w) / (2.0f * q), cw = cosf(w), a0 = 1.0f + alpha;
    f.b0 = 1.0f / a0; f.b1 = -2.0f * cw / a0; f.b2 = 1.0f / a0;
    f.a1 = -2.0f * cw / a0; f.a2 = (1.0f - alpha) / a0;
}

void bqLowpass(Biquad &f, float f0, float fs) {
    float w = 2.0f * PI * f0 / fs, alpha = sinf(w) / (2.0f * 0.7071f), cw = cosf(w), a0 = 1.0f + alpha;
    f.b0 = (1.0f - cw) / 2.0f / a0; f.b1 = (1.0f - cw) / a0; f.b2 = f.b0;
    f.a1 = -2.0f * cw / a0; f.a2 = (1.0f - alpha) / a0;
}

inline float bqApply(Biquad &f, float x) {
    float y = f.b0 * x + f.z1;
    f.z1 = f.b1 * x - f.a1 * y + f.z2;
    f.z2 = f.b2 * x - f.a2 * y;
    return y;
}

// ---------- per-axis controller
struct AxisCtl {
    Biquad n1, n2, lp;
    float rateF = 0, prevRateF = 0, dF = 0;
    float angSp = 0, rateSp = 0;
    float integ = 0, pTerm = 0, iTerm = 0, dTerm = 0, u = 0;
};

AxisCtl axR, axP;

struct CyclicState {
    bool active = false;
    int mode = 0;
    float phaseDeg = 0;
    float guiRoll = 0, guiPitch = 0;       // 'att' angle setpoints
    float guiRateR = 0, guiRateP = 0;      // 'crate' rate setpoints
    float olR = 0, olP = 0;                // 'cycol' open-loop amplitudes
    float ampLimit = 0;                    // amplitude limit in use (logged as 'clim')
    uint32_t lastFilterMs = 0;
    uint32_t tiltSinceMs = 0;
    // authority monitor: fraction of time at the amplitude limit, and the steady (trim) command
    float satFrac = 0;                     // 0..1, 2 s average (logged as 'csat')
    float trimR = 0, trimP = 0;            // 3 s average of the loop output = CG / trim offset
    bool satWarned = false;
    uint32_t satBeepMs = 0;
} cyc;

// Amplitude limit: cycMax, and never more than cycBaseFrac of the throttle above
// the ESC minimum. A larger amplitude drives the command into the DShot floor
// once per revolution: the wave is clipped, the mean torque rises with the
// amplitude and the rotor speed surges (worst at low RPM, where the throttle is small).
float cycAmpLimit() {
    float lim = P.cycMax;
    if (P.cycBaseFrac > 0.0f) {
        float room = fminf(mainBase, P.mainMax) - (float)DSHOT_MIN;
        lim = fminf(lim, fmaxf(0.0f, P.cycBaseFrac * room));
    }
    return lim;
}

// Rotor dead zone: below a certain amplitude (about 20 % of the throttle, measured
// with open-loop steps) the blades hardly move on their hinges, so small commands
// do nothing and the loop gain jumps once the command gets through. The command
// magnitude m is therefore raised to  m + d*m/(m + w):  +d for large commands,
// blended in smoothly around zero (no jump of +-d on noise).
float cycDeadComp(float m) {
    if (P.cycDeadFrac <= 0.0f || m <= 0.0f) return m;
    float d = P.cycDeadFrac * fmaxf(0.0f, fminf(mainBase, P.mainMax) - (float)DSHOT_MIN);
    return m + d * m / (m + fmaxf(P.cycDeadW, 1.0f));
}

float cycPhaseNow(float rpmAbs) {
    return P.cycPhase + P.cycPhaseSlope * (rpmAbs - P.cycRefRpm) / 1000.0f;
}

// Notches follow the rotor speed (called every 50 ms)
void cycUpdateFilters(float rpmAbs) {
    const float fs = 1000.0f;                   // IMU sample rate
    float f1 = rpmAbs / 60.0f;
    AxisCtl *axes[2] = { &axR, &axP };
    for (AxisCtl *a : axes) {
        if (P.cycNotch > 0.5f && f1 > 8.0f && f1 < 0.45f * fs) bqNotch(a->n1, f1, fs, P.cycNotchQ);
        else bqPass(a->n1);
        if (P.cycNotch > 0.5f && f1 > 8.0f && 2 * f1 < 0.45f * fs) bqNotch(a->n2, 2 * f1, fs, P.cycNotchQ);
        else bqPass(a->n2);
        bqLowpass(a->lp, constrain(P.cycLpfHz, 5.0f, 0.45f * fs), fs);
    }
}

float axisFilter(AxisCtl &a, float rate) {
    return bqApply(a.lp, bqApply(a.n2, bqApply(a.n1, rate)));
}

void axisReset(AxisCtl &a) {
    a.integ = 0;
    a.pTerm = a.iTerm = a.dTerm = a.u = 0;
    a.dF = 0;
    a.prevRateF = a.rateF;
}

// One axis: returns the amplitude before the shared vector limit
// Sets the setpoints and P/D terms; returns P + current I + D (integral updated by the caller)
float axisRun(AxisCtl &a, int mode, float angle, float spIn, float angKp, float kp, float kd, float &e) {
    if (mode == 3) {
        a.angSp = constrain(spIn, -P.cycMaxAngle, P.cycMaxAngle);
        a.rateSp = constrain(angKp * (a.angSp - angle), -P.cycMaxRate, P.cycMaxRate);
    } else {
        a.angSp = angle;
        a.rateSp = constrain(spIn, -P.cycMaxRate, P.cycMaxRate);
    }
    e = a.rateSp - a.rateF;
    a.pTerm = kp * e;
    a.dTerm = -kd * a.dF;
    return a.pTerm + a.integ + a.dTerm;
}

// ---------- phase sweep state machine
struct Sweep {
    bool running = false;
    float amp = 0;
    int steps = 12, i = 0;
    uint32_t pulseMs = 250, restMs = 1500;
    bool inPulse = false;
    uint32_t stageStart = 0;
    double sumP = 0, sumQ = 0, sumRpm = 0;
    int n = 0, nRpm = 0;
    float baseP = 0, baseQ = 0, startRoll = 0, startPitch = 0;
} sweep;

bool cidBusy();     // identification test running (below)

float sweepPhaseDeg(int i, int steps) {
    // pairs: phi, phi + 180 (cancels slow drift / trim offsets)
    return (i / 2) * (360.0f / steps) + (i % 2) * 180.0f;
}

bool sweepStart(float amp, int steps, uint32_t pulseMs, uint32_t restMs) {
    if (steps < 4 || steps > 72 || (steps & 1)) {
        Serial.println("ERR cycsweep: steps must be even, 4..72");
        return false;
    }
    if (cidBusy()) {
        Serial.println("ERR cycsweep: identification test running");
        return false;
    }
    sweep = Sweep();
    sweep.running = true;
    sweep.amp = constrain(amp, 0.0f, cycAmpLimit());
    sweep.steps = steps;
    sweep.pulseMs = constrain(pulseMs, 50u, 2000u);
    sweep.restMs = constrain(restMs, 200u, 10000u);
    sweep.stageStart = millis();
    Serial.printf("SWP_BEGIN,%.0f,%d,%lu,%lu\n", sweep.amp, steps, sweep.pulseMs, sweep.restMs);
    return true;
}

void sweepAbort(const char *why) {
    if (!sweep.running) return;
    sweep.running = false;
    cycOvActive = false;
    Serial.printf("SWP_ABORT,%s\n", why);
}

// Called once per IMU sample while running
void sweepUpdate() {
    if (!sweep.running) return;
    uint32_t now = millis();
    uint32_t t = now - sweep.stageStart;
    float rpmAbs = fabsf(rpmFiltered);
    sweep.sumRpm += rpmAbs;
    sweep.nRpm++;

    if (!sweep.inPulse) {
        // baseline: mean rate over the last 150 ms of the rest
        if (t + 150 >= sweep.restMs) { sweep.sumP += axR.rateF; sweep.sumQ += axP.rateF; sweep.n++; }
        if (t >= sweep.restMs) {
            sweep.baseP = sweep.n ? sweep.sumP / sweep.n : 0;
            sweep.baseQ = sweep.n ? sweep.sumQ / sweep.n : 0;
            sweep.sumP = sweep.sumQ = 0;
            sweep.n = 0;
            sweep.startRoll = rollDeg;
            sweep.startPitch = pitchDeg;
            cycOvAmp = fminf(sweep.amp, cyc.ampLimit);
            cycOvPhase = sweepPhaseDeg(sweep.i, sweep.steps) * PI / 180.0f;
            cycOvActive = true;
            sweep.inPulse = true;
            sweep.stageStart = now;
        }
    } else {
        // response: mean rate over the last 40 % of the pulse
        if (t * 10 >= sweep.pulseMs * 6) { sweep.sumP += axR.rateF; sweep.sumQ += axP.rateF; sweep.n++; }
        if (t >= sweep.pulseMs) {
            cycOvActive = false;
            float dp = (sweep.n ? sweep.sumP / sweep.n : 0) - sweep.baseP;
            float dq = (sweep.n ? sweep.sumQ / sweep.n : 0) - sweep.baseQ;
            Serial.printf("SWP,%d,%.1f,%.2f,%.2f,%.2f,%.2f,%.0f\n", sweep.i, sweepPhaseDeg(sweep.i, sweep.steps),
                          dp, dq, rollDeg - sweep.startRoll, pitchDeg - sweep.startPitch, rpmAbs);
            sweep.sumP = sweep.sumQ = 0;
            sweep.n = 0;
            sweep.inPulse = false;
            sweep.stageStart = now;
            if (++sweep.i >= sweep.steps) {
                sweep.running = false;
                Serial.printf("SWP_END,%.0f\n", sweep.nRpm ? sweep.sumRpm / sweep.nRpm : 0);
            }
        }
    }
}

// ---------- identification test ('cycid axis type amp f0 f1 seconds')
// Adds a known excitation to the cyclic amplitude of one axis (on top of whatever
// the loop commands: open loop in cycMode 0/1, closed loop in 2/3) and records
// every IMU sample (1 kHz) in RAM. heli_bringup.ino then writes IDnnn.CSV to the
// SD card; matlab/cyclic_identify.m fits the plant and simulates the loops.
//   type 0 chirp:  sine, f0 -> f1 Hz (logarithmic) over the test
//   type 1 square: +-amp at f0 Hz (repeated steps)
//   type 2 prbs:   random +-amp, shortest pulse 1/(2*f1) s (broadband)
struct CidSample {                 // 20 bytes
    uint16_t dtUs;                 // time since the previous sample
    int16_t u, exc;                // applied amplitude of the axis (after limits), excitation part
    int16_t rate, rateF;           // raw / filtered gyro rate, 0.1 deg/s
    int16_t ang, rsp;              // angle 0.01 deg, rate setpoint 0.1 deg/s
    int16_t rate2;                 // raw rate of the other axis, 0.1 deg/s
    uint16_t rpm, base;            // rotor speed, main throttle without cyclic
};
constexpr int CID_MAX = 16000;     // 16 s at 1 kHz
constexpr float CID_LEAD = 0.5f;   // quiet recording before and after the excitation (s)
DMAMEM CidSample cidBuf[CID_MAX];

struct CycId {
    bool running = false;          // exciting + recording
    bool saving = false;           // buffer waits for / is being written to the SD card
    int axis = 1, type = 0;        // axis: 0 roll, 1 pitch
    float amp = 0, f0 = 0.5f, f1 = 30, dur = 10;
    int n = 0, total = 0, saved = 0;
    float t = 0, exc = 0;
    uint32_t lastUs = 0, lfsr = 0xACE1u;
    int bitIndex = -1;
    float bit = 1;
    int mode = 0;                  // cycMode during the test (file header)
} cid;

bool cidBusy() { return cid.running; }

float cidExcitation(float te) {
    if (te < 0 || te >= cid.dur) return 0;
    if (cid.type == 0) {
        float env = fminf(1.0f, fminf(te, cid.dur - te) / 0.2f);       // soft start / end
        float k = cid.f1 / cid.f0;
        float ph = fabsf(k - 1.0f) < 1e-3f ? 2.0f * PI * cid.f0 * te
                 : 2.0f * PI * cid.f0 * cid.dur / logf(k) * (powf(k, te / cid.dur) - 1.0f);
        return cid.amp * env * sinf(ph);
    }
    if (cid.type == 1) return fmodf(te * cid.f0, 1.0f) < 0.5f ? cid.amp : -cid.amp;
    int idx = (int)(te * 2.0f * cid.f1);
    if (idx != cid.bitIndex) {                                         // 16-bit LFSR
        cid.bitIndex = idx;
        uint32_t b = ((cid.lfsr >> 0) ^ (cid.lfsr >> 2) ^ (cid.lfsr >> 3) ^ (cid.lfsr >> 5)) & 1u;
        cid.lfsr = (cid.lfsr >> 1) | (b << 15);
        cid.bit = (cid.lfsr & 1u) ? 1.0f : -1.0f;
    }
    return cid.bit * cid.amp;
}

bool cidStart(int axis, int type, float amp, float f0, float f1, float dur) {
    if (sweep.running || cid.running) { Serial.println("ERR cycid: another cyclic test is running"); return false; }
    if (cid.saving) { Serial.println("ERR cycid: the last test is still being saved"); return false; }
    if (axis < 0 || axis > 1 || type < 0 || type > 2) { Serial.println("ERR cycid: axis 0|1, type 0 chirp 1 square 2 prbs"); return false; }
    cid = CycId();
    cid.axis = axis;
    cid.type = type;
    cid.amp = constrain(amp, 0.0f, P.cycMax);
    cid.f0 = constrain(f0, 0.05f, 100.0f);
    cid.f1 = constrain(f1, type == 0 ? cid.f0 : 0.5f, 100.0f);
    cid.dur = constrain(dur, 1.0f, CID_MAX / 1000.0f - 2.0f * CID_LEAD);
    cid.total = min(CID_MAX, (int)((cid.dur + 2.0f * CID_LEAD) * 1000.0f));
    cid.lastUs = micros();
    cid.running = true;
    Serial.printf("CID_BEGIN,%d,%d,%.0f,%.2f,%.2f,%.1f\n", axis, type, cid.amp, cid.f0, cid.f1, cid.dur);
    return true;
}

void cidAbort(const char *why) {
    if (!cid.running) return;
    cid.running = false;
    cid.exc = 0;
    Serial.printf("CID_ABORT,%s\n", why);
}

// One recorded sample; uAxis = amplitude actually sent to the rotor for the tested axis
void cidRecord(float uAxis) {
    AxisCtl &a = cid.axis ? axP : axR;
    uint32_t now = micros();
    CidSample &s = cidBuf[cid.n++];
    s.dtUs = (uint16_t)min((uint32_t)65535, now - cid.lastUs);
    cid.lastUs = now;
    s.u = (int16_t)constrain(uAxis, -32000.0f, 32000.0f);
    s.exc = (int16_t)cid.exc;
    s.rate = (int16_t)constrain(gyrB[cid.axis] * 10.0f, -32000.0f, 32000.0f);
    s.rateF = (int16_t)constrain(a.rateF * 10.0f, -32000.0f, 32000.0f);
    s.ang = (int16_t)constrain((cid.axis ? pitchDeg : rollDeg) * 100.0f, -32000.0f, 32000.0f);
    s.rsp = (int16_t)constrain(a.rateSp * 10.0f, -32000.0f, 32000.0f);
    s.rate2 = (int16_t)constrain(gyrB[1 - cid.axis] * 10.0f, -32000.0f, 32000.0f);
    s.rpm = (uint16_t)constrain(fabsf(rpmFiltered), 0.0f, 65535.0f);
    s.base = (uint16_t)constrain(fminf(mainBase, P.mainMax), 0.0f, 65535.0f);
    if (cid.n >= cid.total) {
        cid.running = false;
        cid.exc = 0;
        cid.saved = 0;
        cid.saving = true;
        Serial.printf("CID_END,%d\n", cid.n);
    }
}

// ---------- main update, once per IMU sample
// armed: motors may run; rcSticks: use the transmitter sticks for setpoints
void cyclicUpdate(float dt, bool armed, bool rcSticks) {
    float rpmAbs = fabsf(rpmFiltered);

    if (millis() - cyc.lastFilterMs >= 50) {
        cyc.lastFilterMs = millis();
        cycUpdateFilters(rpmAbs);
    }

    // filtered body rates (always, so plots show them)
    axR.rateF = axisFilter(axR, gyrB[0]);
    axP.rateF = axisFilter(axP, gyrB[1]);
    float a = dt / (dt + 1.0f / (2.0f * PI * P.cycLpfHz));
    axR.dF += a * ((axR.rateF - axR.prevRateF) / dt - axR.dF);
    axP.dF += a * ((axP.rateF - axP.prevRateF) / dt - axP.dF);
    axR.prevRateF = axR.rateF;
    axP.prevRateF = axP.rateF;

    cyc.mode = flightModesForced ? 3 : constrain((int)(P.cycMode + 0.5f), 0, 3);   // 3 = angle
    cyc.phaseDeg = cycPhaseNow(rpmAbs);
    cycPhaseRad = cyc.phaseDeg * PI / 180.0f;
    cycPitchShift = (P.cycPitchSign < 0 ? -1.0f : 1.0f) * PI / 2;
    cyc.ampLimit = cycAmpLimit();

    // Switches ON only above cycOnRpm (frame vibrates / no lift at low speed) and,
    // once on, stays on until the rotor drops below cycOffRpm: after lift-off the
    // descent and landing keep full cyclic control down to cycOffRpm.
    static bool rpmOk = false;
    float offRpm = fminf(P.cycOffRpm, P.cycOnRpm - 50.0f);
    if (rpmAbs > P.cycOnRpm) rpmOk = true;
    else if (rpmAbs < offRpm) rpmOk = false;
    bool running = armed && mainCmdOut > 0 && rpmOk && !encoderLost;

    if (sweep.running) {
        if (!running) sweepAbort("main stopped / disarmed / encoder");
        else sweepUpdate();
    }
    if (cid.running && !running) cidAbort("main stopped / disarmed / encoder / RPM below cycOnRpm");

    static float fade = 0;     // 0 -> 1 over 0.5 s after the cyclic engages
    if (!running || (cyc.mode == 0 && !sweep.running && !cid.running)) {
        fade = 0;
        cyc.active = false;
        cyc.satFrac = 0;
        cyc.satWarned = false;
        axisReset(axR);
        axisReset(axP);
        axR.angSp = rollDeg;  axP.angSp = pitchDeg;
        axR.rateSp = axP.rateSp = 0;
        cycAmpR = cycAmpP = 0;
        cycEnabled = false;
        if (!armed) { cyc.olR = cyc.olP = 0; cyc.guiRateR = cyc.guiRateP = 0; }
        return;
    }

    if (!cyc.active) {
        axisReset(axR);
        axisReset(axP);
        cyc.active = true;
    }

    // setpoints
    float sR, sP;
    // pitch stick forward = nose down (reverse CH2 on the transmitter if it is the other way)
    float stR = rcSticks ? rcStick(P.chRoll) : 0, stP = rcSticks ? -rcStick(P.chPitch) : 0;
    if (cyc.mode == 3) {
        sR = rcSticks ? stR * P.cycMaxAngle : cyc.guiRoll;
        sP = rcSticks ? stP * P.cycMaxAngle : cyc.guiPitch;
        // optical-flow velocity / position hold (flow.h) drives the angle setpoints;
        // the sticks then command a velocity inside posHoldStep()
        if (rcSticks && ph.engaged) { sR = ph.rollSp; sP = ph.pitchSp; }
    } else if (cyc.mode == 2) {
        sR = rcSticks ? stR * P.cycMaxRate : cyc.guiRateR;
        sP = rcSticks ? stP * P.cycMaxRate : cyc.guiRateP;
    } else {
        sR = rcSticks ? stR * P.cycMax : cyc.olR;
        sP = rcSticks ? stP * P.cycMax : cyc.olP;
    }

    float uR, uP;
    if (cyc.mode == 0 || cyc.mode == 1) {
        // open loop (mode 0 only reaches here during a sweep / identification test)
        uR = cyc.mode == 1 ? sR : 0;
        uP = cyc.mode == 1 ? sP : 0;
        axR.u = uR; axP.u = uP;
    } else {
        float eR, eP;
        float rawR = axisRun(axR, cyc.mode, rollDeg, sR, P.rollAngKp, P.rollRateKp, P.rollRateKd, eR);
        float rawP = axisRun(axP, cyc.mode, pitchDeg, sP, P.pitchAngKp, P.pitchRateKp, P.pitchRateKd, eP);
        float mag = sqrtf(rawR * rawR + rawP * rawP);
        bool saturated = cycDeadComp(mag) > cyc.ampLimit;
        // anti-windup: hold an integral that would push further into the limit
        float nR = constrain(axR.integ + P.rollRateKi * eR * dt, -P.cycIntMax, P.cycIntMax);
        float nP = constrain(axP.integ + P.pitchRateKi * eP * dt, -P.cycIntMax, P.cycIntMax);
        if (!(saturated && eR * rawR > 0)) axR.integ = nR;
        if (!(saturated && eP * rawP > 0)) axP.integ = nP;
        axR.iTerm = axR.integ;
        axP.iTerm = axP.integ;
        uR = axR.pTerm + axR.iTerm + axR.dTerm;
        uP = axP.pTerm + axP.iTerm + axP.dTerm;
        axR.u = uR; axP.u = uP;
    }

    // fade in over 0.5 s when it engages (no kick); time-based, so it stays at
    // full authority all the way down to cycOffRpm during the descent
    fade = fminf(1.0f, fade + dt / 0.5f);
    uR *= fade;
    uP *= fade;

    // identification test: known excitation on top of the loop output
    if (cid.running) {
        cid.exc = cidExcitation(cid.t - CID_LEAD);
        cid.t += dt;
        if (cid.axis) uP += cid.exc; else uR += cid.exc;
    }

    // dead-zone compensation, then the shared amplitude limit (both keep the direction of the moment)
    float mag = sqrtf(uR * uR + uP * uP);
    if (mag > 0) {
        float magC = cycDeadComp(mag);
        uR *= magC / mag;
        uP *= magC / mag;
        mag = magC;
    }
    // authority monitor (closed loop only): when the steady trim eats the amplitude limit, the
    // loop saturates and a slow growing oscillation follows (LOG159) - warn the pilot to land
    if (cyc.mode >= 2 && !cid.running) {
        cyc.satFrac += ((mag > cyc.ampLimit ? 1.0f : 0.0f) - cyc.satFrac) * dt / 2.0f;
        cyc.trimR += (axR.u - cyc.trimR) * dt / 3.0f;
        cyc.trimP += (axP.u - cyc.trimP) * dt / 3.0f;
        uint32_t nowMs = millis();
        if (cyc.satFrac > 0.25f) {
            if (!cyc.satWarned)
                Serial.printf("E,CYCLIC,authority low: at the amplitude limit %.0f %% of the time, steady trim "
                              "roll %.0f pitch %.0f of %.0f - LAND (balance the CG)\n",
                              100 * cyc.satFrac, cyc.trimR, cyc.trimP, cyc.ampLimit);
            cyc.satWarned = true;
            if (nowMs - cyc.satBeepMs > 3000) { beep(BP_ERROR); cyc.satBeepMs = nowMs; }
        } else if (cyc.satFrac < 0.1f) {
            cyc.satWarned = false;
        }
    }
    if (mag > cyc.ampLimit && mag > 0) {
        uR *= cyc.ampLimit / mag;
        uP *= cyc.ampLimit / mag;
    }
    if (cid.running) {
        cid.mode = cyc.mode;
        cidRecord(cid.axis ? uP : uR);
    }
    // during a sweep pulse the ISR uses the override instead
    cycAmpR = uR;
    cycAmpP = uP;
    cycEnabled = true;
}

// Tilt failsafe: beyond tiltLimit for 0.2 s while armed
bool cyclicTiltExceeded() {
    if (fabsf(rollDeg) < P.tiltLimit && fabsf(pitchDeg) < P.tiltLimit) {
        cyc.tiltSinceMs = 0;
        return false;
    }
    if (cyc.tiltSinceMs == 0) cyc.tiltSinceMs = millis() | 1;
    return millis() - cyc.tiltSinceMs > 200;
}
