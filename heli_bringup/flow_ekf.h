// =====================================================
// flow_ekf.h - 9-state EKF for optical-flow position and height (no Arduino code:
//              the same maths is in heli_gui/heli/flow_ekf.py for tests and log replay)
//
// States:  px py   position (m), frame of the last 'flowzero' (x = nose then)
//          vx vy   velocity (m/s), level body frame (x nose, y right)
//          bx by   acceleration offset (m/s^2), level body frame: hover trim,
//                  CG / IMU offsets, steady wind. Hover-still tilt = atan(b/g).
//          h vz    height above ground (m, up +) and climb rate (m/s)
//          bz      accelerometer vertical offset (m/s^2; calibration, vibration rectification)
//
// Prediction, horizontal (tilt drives the acceleration; the accelerometer's
// 1 g of in-plane vibration is not used):
//   ax = -g tan(pitch),  ay = g tan(roll) / cos(pitch)
//   vx' = ax + bx - drag vx + r vy      vy' = ay + by - drag vy - r vx
//   p'  = R(psi) v,   b random walk
// Prediction, vertical: the accelerometer (earth-vertical, averaged over the
// step): vz' = a_up - bz, h' = vz. Its vibration is mostly at 1/rev and above,
// which the integration removes; the rangefinder pins h and bz.
// Flow update (rad/s, gyro already removed):  fx - q = c vx / h,  p - fy = c vy / h
//   with c = cos(roll) cos(pitch); innovation gate in sigmas.
// Range update: range = h / c.
// The flow frames are ~20 ms old when they arrive; at the ~5 Hz bandwidth of
// this filter that is ignored (error ~ acceleration x 20 ms).
// =====================================================
#pragma once
#include <math.h>
#include <stdint.h>

struct FlowEkfCfg {
    // defaults from simulated hovers (heli/flow_ekf.py --sim): best over calm and gusty cases
    float accNoise = 0.6f;     // m/s^2: how far the tilt model may be off (gusts, drag, rotor forces)
    float biasNoise = 0.05f;   // m/s^2 per sqrt(s): how fast the trim may change
    float accZNoise = 0.3f;    // m/s^2/sqrt(Hz): vertical accelerometer error after averaging (higher made
                               // the height so uncertain after a few rejected range frames that a jump got in)
    float bzNoise = 0.05f;     // m/s^2 per sqrt(s): drift of the accelerometer vertical offset
    float bzMax = 3.0f;        // m/s^2
    float flowNoise = 0.3f;    // rad/s: flow noise (1 count ~ 0.16 rad/s at 100 Hz, + gyro residual)
    float rngNoise = 0.03f;    // m (+2 % of range)
    float drag = 0.3f;         // 1/s
    float gate = 5.0f;         // sigmas
    float biasMax = 2.0f;      // m/s^2 (~11 deg of trim)
};

struct FlowEkf {
    static constexpr int N = 9;
    enum { PX, PY, VX, VY, BX, BY, H, VZ, BZ };
    float x[N];
    float P[N][N];
    bool hInit = false;
    float ratio = 0;           // last flow innovation / gate (> 1 = rejected)
    uint32_t flowAcc = 0, flowRej = 0, rngRej = 0;
    float rngRejS = 0;         // time the range has been rejected in a row (s)

    void reset() {
        for (int i = 0; i < N; i++) { x[i] = 0; for (int j = 0; j < N; j++) P[i][j] = 0; }
        P[VX][VX] = P[VY][VY] = 0.25f;
        P[BX][BX] = P[BY][BY] = 0.25f;
        P[H][H] = 1.0f;
        P[VZ][VZ] = 0.25f;
        P[BZ][BZ] = 0.25f;
        hInit = false;
        ratio = 0;
        rngRejS = 0;
    }

    // rangefinder gone (no valid reading for a while): height unknown until the next reading,
    // which then sets h directly (alt hold hands back because hInit is false)
    void loseHeight() {
        hInit = false;
        x[VZ] = 0;
        decorrelate(H, 1.0f);
        decorrelate(VZ, 0.25f);
        rngRejS = 0;
    }

    void decorrelate(int k, float var) {
        for (int i = 0; i < N; i++) { P[k][i] = 0; P[i][k] = 0; }
        P[k][k] = var;
    }

    // velocity unknown again (no flow for a while): v = 0, wide
    void resetVel() {
        x[VX] = x[VY] = 0;
        decorrelate(VX, 0.25f);
        decorrelate(VY, 0.25f);
    }

    void zeroPos() {
        x[PX] = x[PY] = 0;
        decorrelate(PX, 0);
        decorrelate(PY, 0);
    }

    // horiz = false: no flow lately (on the ground, out of range) - only height runs
    // flying = false (disarmed / rotor slow, e.g. carried by hand): tilt does not accelerate it, so
    //   constant-velocity model with 3x the acceleration noise, and the trim is neither used nor learned
    // aUp: earth-vertical acceleration from the accelerometer, averaged over dt (m/s^2, up +)
    void predict(float dt, float rollRad, float pitchRad, float r, float psi, bool horiz, bool flying,
                 float aUp, const FlowEkfCfg &cfg) {
        const float g = 9.80665f;
        float ax = 0, ay = 0, kd = 0, kb = 0, qa = 3 * cfg.accNoise;
        if (flying) {
            float rl = fminf(fmaxf(rollRad, -0.5f), 0.5f), pt = fminf(fmaxf(pitchRad, -0.5f), 0.5f);
            ax = -g * tanf(pt);
            ay = g * tanf(rl) / cosf(pt);
            kd = cfg.drag;
            kb = 1;
            qa = cfg.accNoise;
        }
        float c = cosf(psi), s = sinf(psi);
        float vx = x[VX], vy = x[VY];

        // state
        x[PX] += (vx * c - vy * s) * dt;
        x[PY] += (vx * s + vy * c) * dt;
        x[VX] += (ax + kb * x[BX] - kd * vx + r * vy) * dt;
        x[VY] += (ay + kb * x[BY] - kd * vy - r * vx) * dt;
        float vz = x[VZ];
        if (hInit) {                            // no height yet / lost: do not integrate the accelerometer
            x[VZ] += (aUp - x[BZ]) * dt;        // (it drifts away within seconds without the rangefinder)
            x[H] += vz * dt;
        } else {
            x[VZ] = 0;
        }

        // P = F P F' + Q, F = I + dt A (sparse)
        float F[N][N];
        for (int i = 0; i < N; i++) for (int j = 0; j < N; j++) F[i][j] = (i == j) ? 1.0f : 0.0f;
        F[PX][VX] = c * dt;  F[PX][VY] = -s * dt;
        F[PY][VX] = s * dt;  F[PY][VY] = c * dt;
        F[VX][VX] = 1 - kd * dt;  F[VX][VY] = r * dt;   F[VX][BX] = kb * dt;
        F[VY][VX] = -r * dt;  F[VY][VY] = 1 - kd * dt;  F[VY][BY] = kb * dt;
        F[H][VZ] = dt;
        F[VZ][BZ] = -dt;
        float FP[N][N];
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++) {
                float a = 0;
                for (int k = 0; k < N; k++) a += F[i][k] * P[k][j];
                FP[i][j] = a;
            }
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++) {
                float a = 0;
                for (int k = 0; k < N; k++) a += FP[i][k] * F[j][k];
                P[i][j] = a;
            }
        P[VX][VX] += qa * qa * dt;
        P[VY][VY] += qa * qa * dt;
        if (horiz && flying) {
            P[BX][BX] += cfg.biasNoise * cfg.biasNoise * dt;
            P[BY][BY] += cfg.biasNoise * cfg.biasNoise * dt;
        }
        P[VZ][VZ] += cfg.accZNoise * cfg.accZNoise * dt;
        if (hInit) P[BZ][BZ] += cfg.bzNoise * cfg.bzNoise * dt;
        if (!flying) {                          // trim frozen: no flow update may move it
            decorrelate(BX, P[BX][BX]);
            decorrelate(BY, P[BY][BY]);
        }
        if (!horiz) resetVel();
        symmetrize();
    }

    // one scalar measurement z = Hrow x + noise (Hrow linearised), innovation nu
    void scalarUpdate(const float Hrow[N], float nu, float R) {
        float PHt[N];
        for (int i = 0; i < N; i++) {
            float a = 0;
            for (int k = 0; k < N; k++) a += P[i][k] * Hrow[k];
            PHt[i] = a;
        }
        float S = R;
        for (int k = 0; k < N; k++) S += Hrow[k] * PHt[k];
        if (!(S > 1e-12f)) return;
        for (int i = 0; i < N; i++) x[i] += PHt[i] / S * nu;
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++) P[i][j] -= PHt[i] * PHt[j] / S;
    }

    // innovation variance of a scalar measurement
    float innovVar(const float Hrow[N], float R) const {
        float S = R;
        for (int i = 0; i < N; i++) {
            if (Hrow[i] == 0) continue;
            for (int k = 0; k < N; k++) S += Hrow[i] * P[i][k] * Hrow[k];
        }
        return S;
    }

    // yx = fx - q, yy = p - fy (rad/s); c = cos(roll) cos(pitch). Returns false if gated out.
    bool updateFlow(float yx, float yy, float c, const FlowEkfCfg &cfg) {
        if (!hInit) return false;
        float h = fmaxf(x[H], 0.05f);
        float R = cfg.flowNoise * cfg.flowNoise;
        float H1[N] = { 0 }, H2[N] = { 0 };
        H1[VX] = c / h;  H1[H] = -c * x[VX] / (h * h);
        H2[VY] = c / h;  H2[H] = -c * x[VY] / (h * h);
        float nu1 = yx - c * x[VX] / h, nu2 = yy - c * x[VY] / h;
        float t1 = nu1 * nu1 / innovVar(H1, R), t2 = nu2 * nu2 / innovVar(H2, R);
        ratio = sqrtf(fmaxf(t1, t2)) / cfg.gate;
        if (ratio > 1) { flowRej++; return false; }
        scalarUpdate(H1, nu1, R);
        // second axis: relinearise at the updated state
        h = fmaxf(x[H], 0.05f);
        H2[VY] = c / h;  H2[H] = -c * x[VY] / (h * h);
        nu2 = yy - c * x[VY] / h;
        scalarUpdate(H2, nu2, R);
        clampBias(cfg);
        symmetrize();
        flowAcc++;
        return true;
    }

    // range along the sensor axis (m); dt since the last range frame (for the reject timer)
    void updateRange(float range, float c, float dt, const FlowEkfCfg &cfg) {
        float sig = cfg.rngNoise + 0.02f * range;
        float R = sig * sig;
        if (!hInit) {
            x[H] = range * c; x[VZ] = 0;
            decorrelate(H, R); decorrelate(VZ, 0.25f);
            hInit = true;
            return;
        }
        float Hr[N] = { 0 };
        Hr[H] = 1.0f / c;
        float nu = range - x[H] / c;
        if (nu * nu / innovVar(Hr, R) > cfg.gate * cfg.gate) {
            rngRej++;
            rngRejS += dt;
            if (rngRejS > 0.5f) {             // the floor really changed (table, step): re-anchor h (vz is still good)
                x[H] = range * c;
                decorrelate(H, R);
                rngRejS = 0;
            }
            return;
        }
        rngRejS = 0;
        scalarUpdate(Hr, nu, R);
        if (x[H] < 0) x[H] = 0;
        clampBias(cfg);
        symmetrize();
    }

    void clampBias(const FlowEkfCfg &cfg) {
        x[BX] = fminf(fmaxf(x[BX], -cfg.biasMax), cfg.biasMax);
        x[BY] = fminf(fmaxf(x[BY], -cfg.biasMax), cfg.biasMax);
        x[BZ] = fminf(fmaxf(x[BZ], -cfg.bzMax), cfg.bzMax);
    }

    void symmetrize() {
        for (int i = 0; i < N; i++) {
            if (P[i][i] < 1e-9f) P[i][i] = 1e-9f;
            for (int j = i + 1; j < N; j++) {
                float a = 0.5f * (P[i][j] + P[j][i]);
                P[i][j] = P[j][i] = a;
            }
        }
    }
};
