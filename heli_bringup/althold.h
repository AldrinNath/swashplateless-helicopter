// =====================================================
// althold.h - altitude hold: throttle stick = climb rate
//
// On with altMode 1 and the altSwCh switch above 1300 us (mid / high), armed
// from the RC, governor on, EKF estimator on (flowEst 1), above altMinHgt.
//
//   stick 40..60 % (altDeadzone 0.2)  -> hold the height (where it stopped)
//   above / below                      -> climb / descend, altVzMax at full stick
//
//   height loop:  vz_sp = altKh * (h_sp - h)            (|vz_sp| <= altVzMax / 2)
//   rate loop:    a     = altKv * (vz_sp - vz)          (-2.5 .. +3 m/s^2)
//   thrust ~ rpm^2 (fixed pitch):
//                 rpm   = rpmI * sqrt((1 + a / g) / (cos roll cos pitch))
//   rpmI = hover RPM, starts at the RPM it is flying at when engaged (no jump)
//          and is trimmed by altKi * integral(vz_sp - vz).
// Envelope: climb slows approaching altMaxHgt (max 0.8 (altMaxHgt - h) m/s; the ceiling
// is at most 1.5 m); descent slows near the floor (max 0.8 (h - 0.1) m/s, at least
// 0.25 m/s: ~0.7 m/s at 1 m, 0.32 at 0.5 m).
// Engaging: only on a switch flip (off -> on) while armed, and only in a steady
// hover: climb rate under 0.3 m/s, height between altMinHgt and altMaxHgt, rotor
// and governor setpoint within 10 % of the hover RPM (last learned one, else
// rpmHover); it then starts from the learned hover RPM if it has one. The flip
// stays pending until those hold. After ANY hand-back it needs a new flip - it
// never re-engages by itself (LOG158: re-engaged mid-fall at 2100 rpm).
// Hand-back (switch off, landed = h < 10 cm with the stick asking down for 1 s,
// rangefinder lost 0.3 s / jumping > 20 cm between two frames / disagreeing with
// the EKF 0.25 s - the last three with an error beep): THROTTLE CATCH - the rotor
// stays at the learned hover RPM until the stick is moved 15 % or its RPM
// crosses that value, then blends to the stick over 0.5 s. So a stick that sits
// far from the manual hover point does not make it climb or drop (LOG158: hand-back
// at 58 % stick -> 3590 rpm -> climbed to 2.5 m). Stick below 5 % stops the motor
// at once, as always.
// The governor's ramp (govRamp rpm/s) still limits how fast the RPM moves.
// =====================================================
#pragma once

float rcRpmTarget();                   // heli_bringup.ino: RPM the throttle stick asks for (0 = off)

struct AltHold {
    int want = 0;                      // switch asks for it (and it is allowed)
    bool engaged = false;
    bool pending = false;              // switch flipped on, waiting for a steady hover
    bool prevSw = true;                // switch state last time (true: a switch already on at arming needs a flip)
    uint32_t pendingSinceMs = 0;
    bool waitMsgDone = false;
    uint32_t usableSinceMs = 0, unusableSinceMs = 0, landedSinceMs = 0;
    bool holding = false, braking = false;
    uint32_t brakeStartMs = 0;
    float hSp = 0;                     // held height (m)
    float vzSp = 0;                    // climb-rate setpoint (m/s)
    float aCmd = 0;                    // vertical acceleration asked for (m/s^2)
    float rpmI = 0;                    // learned hover RPM (level)
    float hoverRef = 0;                // last learned hover RPM (0 = not learned yet)
    float rpmCmd = 0;                  // RPM sent to the governor
    bool catching = false;             // throttle catch after a hand-back
    float catchRpm = 0, catchThr = 0, catchSign = 0;
    float blend = 1;                   // hand-back to the stick: 0 = all altitude hold, 1 = all stick
    float blendRpm = 0;                // RPM when the hand-back started
    uint32_t lastUs = 0;
} alt;

bool altAllowed() {
    return P.altMode > 0.5f && flightModesForced && sysState == ST_ARMED_RC && P.govOn > 0.5f && ekfOn();
}

// range frame recent and the EKF height initialised
bool altHeightOk() {
    return ekf.hInit && flow.rangeMm > 0 && millis() - flow.lastRangeMs < 300;
}

float altStickVz() {
    float s = (rcThrottle() - 0.5f) * 2.0f;           // -1 .. +1, centre 0
    float dz = P.altDeadzone;
    float m = fabsf(s);
    if (m <= dz) return 0;
    return copysignf(P.altVzMax * fminf((m - dz) / fmaxf(1 - dz, 0.05f), 1.0f), s);
}

void altDisengage(const char *why, bool error) {
    if (alt.engaged) {
        // throttle catch: hold the hover RPM until the pilot moves the stick
        float stickRpm = rcRpmTarget();
        alt.catching = true;
        alt.catchRpm = alt.rpmI;
        alt.catchThr = rcThrottle();
        alt.catchSign = stickRpm > alt.catchRpm ? 1.0f : -1.0f;
        alt.blend = 1;
        Serial.printf("E,ALTHOLD,%s - holding %.0f rpm until the throttle stick moves (flip the switch to re-engage)\n",
                      why, alt.catchRpm);
        if (error) beep(BP_ERROR);
    }
    alt.engaged = false;
    alt.pending = false;                              // a new flip is needed to engage again
    alt.holding = alt.braking = false;
}

// 100 Hz, from the main loop
void altService() {
    uint32_t nowUs = micros();
    float dt = alt.lastUs ? (nowUs - alt.lastUs) * 1e-6f : 0.01f;
    if (dt < 0.01f) return;
    alt.lastUs = nowUs;
    if (dt > 0.05f) dt = 0.05f;
    uint32_t now = millis();

    // hand-back: throttle catch, then the blend to the stick
    if (alt.catching) {
        float stickRpm = rcRpmTarget();
        bool moved = fabsf(rcThrottle() - alt.catchThr) > 0.15f;
        bool crossed = (stickRpm - alt.catchRpm) * alt.catchSign <= 0;
        if (stickRpm <= 0 || moved || crossed) {
            alt.catching = false;
            alt.blendRpm = alt.catchRpm;
            alt.blend = stickRpm <= 0 ? 1 : 0;        // stick at the bottom: motor off at once
        }
    }
    if (alt.blend < 1) alt.blend = fminf(alt.blend + dt / 0.5f, 1.0f);

    bool allowed = altAllowed();
    bool sw = rcChannel(P.altSwCh) > 1300.0f;
    alt.want = allowed && sw;
    if (!allowed) {                                   // disarmed / failsafe / modes off: nothing to blend
        if (alt.engaged) Serial.println("E,ALTHOLD,off (not armed from the RC / mode off)");
        alt.engaged = false;
        alt.pending = false;
        alt.catching = false;
        alt.blend = 1;
        alt.prevSw = true;                            // after arming, a switch already on needs a flip
        return;
    }
    if (sw && !alt.prevSw && !alt.engaged) {          // flipped on: engage once it is in a steady hover
        alt.pending = true;
        alt.pendingSinceMs = now;
        alt.waitMsgDone = false;
    }
    if (!sw) alt.pending = false;
    alt.prevSw = sw;
    // usable: range coming in, rotor turning, the rangefinder agrees with the EKF, no jump in the last second
    bool jumpNow = flow.rangeJumpMs && now - flow.rangeJumpMs < 100;
    bool jumpRecent = flow.rangeJumpMs && now - flow.rangeJumpMs < 1000;
    bool usable = altHeightOk() && fabsf(mainRpm()) > 1500 && ekf.rngRejS == 0 && !jumpRecent;
    if (usable) { alt.unusableSinceMs = 0; if (!alt.usableSinceMs) alt.usableSinceMs = now | 1; }
    else { alt.usableSinceMs = 0; if (!alt.unusableSinceMs) alt.unusableSinceMs = now | 1; }

    if (!alt.want) { altDisengage("switch off", false); return; }
    // rangefinder jumped (hand / object below, table edge): the EKF coasts on the accelerometer
    // and re-anchors after 0.5 s - hand back to the pilot before that rather than fly on it
    if (alt.engaged && (jumpNow || ekf.rngRejS > 0.25f)) {
        altDisengage("rangefinder jumped (something below?)", true);
        return;
    }
    if (alt.engaged && alt.unusableSinceMs && now - alt.unusableSinceMs > 300) {
        altDisengage("rangefinder lost", true);
        return;
    }
    float h = flow.ekfH, vz = flow.ekfVz;
    if (!alt.engaged) {
        if (!alt.pending) return;
        // steady hover only: not climbing / falling, inside the height band, rotor near hover RPM
        float ref = alt.hoverRef > 0 ? alt.hoverRef : P.rpmHover;
        float rpmNow = fabsf(mainRpm());
        const char *why = nullptr;
        if (!(alt.usableSinceMs && now - alt.usableSinceMs > 300)) why = "rangefinder not steady";
        else if (h < P.altMinHgt) why = "below the min height";
        else if (h > P.altMaxHgt) why = "above the ceiling";
        else if (fabsf(vz) > 0.3f) why = "climbing / descending";
        else if (fabsf(rpmNow - ref) > 0.10f * ref || fabsf(gov.sp - ref) > 0.10f * ref) why = "rotor RPM far from hover";
        else if (!gov.active || alt.catching || alt.blend < 1) why = "throttle hand-back still running";
        if (why) {
            if (!alt.waitMsgDone && now - alt.pendingSinceMs > 1500) {
                Serial.printf("E,ALTHOLD,waiting: %s (h %.2f m, climb %+.2f m/s, %.0f rpm, hover %.0f)\n",
                              why, h, vz, rpmNow, ref);
                alt.waitMsgDone = true;
            }
            return;
        }
        float c = fmaxf(cosf(rollDeg * DEG_TO_RAD) * cosf(pitchDeg * DEG_TO_RAD), 0.7f);
        alt.engaged = true;
        alt.pending = false;
        // hover guess: the learned one if there is one (better than the RPM of the moment), else the
        // RPM it flies at now (no jump on the first engage)
        alt.rpmI = alt.hoverRef > 0 ? alt.hoverRef : gov.sp * sqrtf(c);
        alt.rpmCmd = alt.rpmI / sqrtf(c);
        alt.holding = false;
        alt.braking = true;                           // stop, then hold where it stopped
        alt.brakeStartMs = now;
        alt.landedSinceMs = 0;
        beep(BP_CLICK);
        Serial.printf("E,ALTHOLD,engaged at %.2f m, %.0f rpm\n", h, gov.sp);
        return;
    }

    // ---- setpoint from the stick
    float sv = altStickVz();
    if (sv != 0) {
        alt.vzSp = sv;
        alt.holding = false;
        alt.braking = false;
    } else {
        if (!alt.holding && !alt.braking) { alt.braking = true; alt.brakeStartMs = now; }
        if (alt.braking) {
            alt.vzSp = 0;
            if (fabsf(vz) < 0.15f || now - alt.brakeStartMs > 1500) {
                alt.braking = false;
                alt.holding = true;
                alt.hSp = h;
            }
        }
        if (alt.holding) {
            float lim = 0.5f * P.altVzMax;
            alt.vzSp = constrain(P.altKh * (alt.hSp - h), -lim, lim);
        }
    }
    // envelope: slow down approaching the ceiling and the floor, 0.8 m/s per m of room left
    // (the rotor needs ~0.4 s to change thrust: steeper would overshoot)
    alt.vzSp = fminf(alt.vzSp, 0.8f * (P.altMaxHgt - 0.05f - h));   // aims 5 cm low: overshoot stays under it
    // descent limit 0.8 (h - 0.1) m/s: the rotor needs ~0.4 s to raise thrust, so braking starts early
    float down = fmaxf(0.25f, fminf(P.altVzMax, 0.8f * (h - 0.1f)));
    alt.vzSp = fmaxf(alt.vzSp, -down);

    // ---- landed: on the floor and the pilot asks for down
    if (h < 0.10f && sv < 0) {
        if (!alt.landedSinceMs) alt.landedSinceMs = now | 1;
        if (now - alt.landedSinceMs > 1000) { altDisengage("landed", false); return; }
    } else {
        alt.landedSinceMs = 0;
    }

    // ---- climb-rate loop -> RPM
    const float g = 9.80665f;
    float e = alt.vzSp - vz;
    alt.aCmd = constrain(P.altKv * e, -2.5f, 3.0f);
    float c = fmaxf(cosf(rollDeg * DEG_TO_RAD) * cosf(pitchDeg * DEG_TO_RAD), 0.7f);
    float lo = P.govMinRpm, hi = fminf(P.rpmMaxStick, P.rpmLimit - 300.0f);
    float cmd = alt.rpmI * sqrtf(fmaxf(1.0f + alt.aCmd / g, 0.3f) / c);
    bool satHi = cmd >= hi, satLo = cmd <= lo;
    // integrate unless pushing into a limit or the governor ramp is still catching up
    bool ramping = fabsf(gov.target - gov.sp) > 100.0f;
    if (!ramping && !(satHi && e > 0) && !(satLo && e < 0)) {
        alt.rpmI += P.altKi * e * dt * alt.rpmI / (2.0f * g);   // d rpm = d a * rpm / (2 g)
    }
    // landing: ground effect holds it up just above the floor - take 3 %/s off the hover RPM
    if (sv < 0 && h < 0.25f && vz > -0.1f) alt.rpmI -= 0.03f * alt.rpmI * dt;
    alt.rpmI = constrain(alt.rpmI, lo, hi);
    alt.rpmCmd = constrain(cmd, lo, hi);
    if (h > 0.3f) alt.hoverRef = alt.rpmI;           // remembered for the next engage check (not in ground effect)
}

// what the governor gets in RC flight: altitude hold, the throttle catch, the blend, or the stick
float altRpmTarget(float stickRpm) {
    if (alt.engaged) return alt.rpmCmd;
    if (alt.catching) return stickRpm <= 0 ? 0 : alt.catchRpm;   // stick below 5 %: motor off, as always
    if (alt.blend < 1) {
        if (stickRpm <= 0) return 0;                  // stick below 5 %: motor off, as always
        return alt.blendRpm + (stickRpm - alt.blendRpm) * alt.blend;
    }
    return stickRpm;
}

// 'alm': 1 engaged, 2 throttle catch (holding hover RPM after a hand-back),
// -1 flipped on and waiting for a steady hover, -2 switch on but needs a new flip, 0 off
int altLogMode() {
    if (alt.engaged) return 1;
    if (alt.catching) return 2;
    if (alt.want) return alt.pending ? -1 : -2;
    return 0;
}
