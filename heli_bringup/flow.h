// =====================================================
// flow.h - MechFlow V1 optical flow (PMW3901) + rangefinder (VL53L1X)
//          velocity / position estimate and position hold
//
// Module: one UART, MSP v2 at 115200 baud, 100 Hz:
//   MSP2_SENSOR_OPTIC_FLOW  0x1F02  quality u8, motionX i32, motionY i32
//   MSP2_SENSOR_RANGEFINDER 0x1F01  quality u8, distance mm i32 (< 0 = out of range)
// Wiring: module TX -> Teensy pin 0 (RX1), 5 V, GND. Module RX is not needed.
// The Teensy pins are NOT 5 V tolerant: check that the module's TX idles at 3.3 V.
//
// Flow model (camera looking down, x forward, y right, p = roll rate right,
// q = pitch rate nose up). The motion counts are mapped with a 2x2 matrix
// (flowM11..22, found by 'flowcal': rock the helicopter by hand) so that a pure
// rotation gives  fx = q, fy = p  (rad/s). A translation then adds
//   fx = q + vx/h,   fy = p - vy/h      ->   vx = h (fx - q),  vy = h (p - fy)
// with h = range * cos(roll) * cos(pitch). The gyro is averaged over the same
// 10 ms as the flow frame and delayed by flowDelayMs (sensor latency).
//
// Position hold (cyclic angle mode on the RC, switch on posSwCh, posMode caps it):
//   switch low  = normal angle mode
//   switch mid  = velocity hold: sticks command a velocity, centred sticks brake to 0
//   switch high = position hold: centred sticks hold the position (posMode 2)
//   velocity loop: tilt (deg) = velKp * (v_sp - v) + velKi * integral, limited to posMaxTilt
//   position loop: v_sp = posKp * (p_sp - p), limited to posMaxVel
// Falls back to normal angle mode (and beeps) when the flow or the height is not usable.
// Throttle / height stay with the pilot.
// =====================================================
#pragma once

#include "flow_ekf.h"

constexpr uint16_t MSP2_SENSOR_RANGEFINDER = 0x1F01;
constexpr uint16_t MSP2_SENSOR_OPTIC_FLOW  = 0x1F02;

struct FlowState {
    uint32_t frames = 0, rangeFrames = 0, crcErrors = 0;
    uint32_t lastFlowMs = 0, lastRangeMs = 0, lastFlowUs = 0, lastValidMs = 0;
    uint32_t lastGoodRangeMs = 0;      // last range frame with a valid distance
    uint32_t heightLost = 0;           // times the EKF height was dropped for lack of range
    uint32_t rangeJumpMs = 0;          // last time the range changed > 20 cm between two frames (0 = never)
    float fps = 0;
    uint32_t fpsFrames = 0, fpsStartMs = 0;
    uint8_t quality = 0;               // 0..255
    int32_t motionX = 0, motionY = 0;  // raw, this frame
    int32_t rangeMm = -1;
    uint8_t rangeQ = 0;
    float fx = 0, fy = 0;              // rotation-equivalent flow rates (rad/s)
    float gq = 0, gp = 0;              // gyro over the same frame (rad/s)
    float hgt = 0;                     // height above ground (m)
    bool hgtOk = false;
    bool valid = false;                // velocity usable this frame
    float vxRaw = 0, vyRaw = 0;        // body velocity from this frame (m/s)
    float vx = 0, vy = 0;              // filtered body velocity (m/s)
    float px = 0, py = 0;              // position (m): x along the nose direction at the last zero, y to its right
    float yaw0 = 0;                    // heading at the last 'flowzero' (deg): the position frame
    // EKF extras (flowEst 1), for the log / GUI
    float trimRoll = 0, trimPitch = 0; // hover-still attitude the EKF has learned (deg)
    float ekfH = 0, ekfVz = 0;         // filtered height (m), climb rate (m/s)
    float ekfRatio = 0;                // last flow innovation / gate (> 1 = rejected)
} flow;

FlowEkf ekf;
FlowEkfCfg ekfCfg;
uint32_t ekfLastUs = 0;
int ekfModeLast = -1;

// heading relative to the position frame (deg, -180..180)
float flowPsiDeg() {
    float d = yawDeg - flow.yaw0;
    while (d > 180) d -= 360;
    while (d < -180) d += 360;
    return d;
}

struct PosHold {
    int want = 0;                      // mode asked for by the switch (0 off, 1 velocity, 2 position)
    int mode = 0;                      // engaged mode
    bool engaged = false;
    uint32_t usableSinceMs = 0, unusableSinceMs = 0;
    float spX = 0, spY = 0;            // position setpoint (heading frame)
    bool braking = false;              // position mode: sticks just released, stopping before capture
    uint32_t brakeStartMs = 0;
    float vspX = 0, vspY = 0;          // velocity setpoint (body)
    float ix = 0, iy = 0;              // velocity-loop integrals (deg)
    float rollSp = 0, pitchSp = 0;     // angle setpoints for the cyclic (deg)
} ph;

// ---------- gyro history: 10 ms box average, one value per ms
constexpr int FG_N = 64;
float fgQ[FG_N], fgP[FG_N];
int fgIdx = 0;
float boxQ[10], boxP[10], boxR[10], sumQ = 0, sumP = 0, sumR = 0;
int boxI = 0;
float fgR = 0;                                 // yaw rate, 10 ms average, now (rad/s)
float aUpSum = 0, aUpLast = 0;                 // earth-vertical acceleration (m/s^2, up +), summed per EKF step
int aUpN = 0;

// once per IMU sample (1 kHz), body rates in deg/s
void flowGyroSample(float p, float q, float r) {
    // vertical acceleration: third row of the body->NED rotation applied to the specific force (g)
    float fD = 2 * (q1 * q3 - q0 * q2) * accB[0] + 2 * (q2 * q3 + q0 * q1) * accB[1] +
               (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * accB[2];
    aUpSum += -(fD + 1.0f) * 9.80665f;
    aUpN++;
    sumQ += q - boxQ[boxI];
    sumP += p - boxP[boxI];
    sumR += r - boxR[boxI];
    boxQ[boxI] = q; boxP[boxI] = p; boxR[boxI] = r;
    if (++boxI >= 10) {
        boxI = 0;
        sumQ = sumP = sumR = 0;                // re-sum: no slow float drift
        for (int i = 0; i < 10; i++) { sumQ += boxQ[i]; sumP += boxP[i]; sumR += boxR[i]; }
    }
    fgR = sumR * 0.1f * DEG_TO_RAD;
    fgIdx = (fgIdx + 1) % FG_N;
    fgQ[fgIdx] = sumQ * 0.1f * DEG_TO_RAD;
    fgP[fgIdx] = sumP * 0.1f * DEG_TO_RAD;
}

void flowGyroAt(int delayMs, float &q, float &p) {
    int k = (fgIdx - constrain(delayMs, 0, FG_N - 1) + FG_N) % FG_N;
    q = fgQ[k];
    p = fgP[k];
}

// ---------- rotation calibration ('flowcal start' / 'flowcal stop' / 'flowcal apply')
// Least squares  [q p]' = M [motionX motionY]'  for several gyro delays.
constexpr int FC_NL = 8;
const int FC_LAGS[FC_NL] = { 0, 5, 10, 15, 20, 25, 30, 40 };
struct FlowCal {
    bool running = false;
    uint32_t n = 0, skipped = 0;
    double qSum = 0;                   // quality over all frames (used + skipped)
    double Srr[2][2];
    double Sgr[FC_NL][2][2];
    double Sgg[FC_NL];
    // result
    bool done = false;
    float M[2][2];
    int lag = 0;
    float r2 = 0;
} fcal;

void flowCalStart() {
    fcal = FlowCal();
    memset(fcal.Srr, 0, sizeof(fcal.Srr));
    memset(fcal.Sgr, 0, sizeof(fcal.Sgr));
    memset(fcal.Sgg, 0, sizeof(fcal.Sgg));
    fcal.running = true;
    Serial.println("OK flowcal running: rock the helicopter in roll and pitch (+-20 deg, ~1 Hz) for 15 s, "
                   "30-60 cm above a textured surface, rotor stopped. Then 'flowcal stop'.");
}

void flowCalAdd(float mx, float my) {
    fcal.qSum += flow.quality;
    if (flow.quality < P.flowMinQual) { fcal.skipped++; return; }
    double r[2] = { mx, my };
    for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) fcal.Srr[i][j] += r[i] * r[j];
    for (int l = 0; l < FC_NL; l++) {
        float q, p;
        flowGyroAt(FC_LAGS[l], q, p);
        double g[2] = { q, p };
        for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) fcal.Sgr[l][i][j] += g[i] * r[j];
        fcal.Sgg[l] += g[0] * g[0] + g[1] * g[1];
    }
    fcal.n++;
}

void flowCalStop() {
    if (!fcal.running) { Serial.println("ERR flowcal is not running"); return; }
    fcal.running = false;
    double det = fcal.Srr[0][0] * fcal.Srr[1][1] - fcal.Srr[0][1] * fcal.Srr[1][0];
    if (fcal.n < 300 || fabs(det) < 1e-9) {
        Serial.printf("FCAL_FAIL,too little data (%lu frames, %lu skipped for low quality) - rock it longer over texture\n",
                      fcal.n, fcal.skipped);
        return;
    }
    double inv[2][2] = { { fcal.Srr[1][1] / det, -fcal.Srr[0][1] / det }, { -fcal.Srr[1][0] / det, fcal.Srr[0][0] / det } };
    float bestR2 = -1e9f;
    Serial.print("FCAL_LAGS");
    for (int l = 0; l < FC_NL; l++) {
        double M[2][2], tr = 0;
        for (int i = 0; i < 2; i++)
            for (int j = 0; j < 2; j++) {
                M[i][j] = fcal.Sgr[l][i][0] * inv[0][j] + fcal.Sgr[l][i][1] * inv[1][j];
                tr += M[i][j] * fcal.Sgr[l][i][j];
            }
        float r2 = fcal.Sgg[l] > 0 ? (float)(tr / fcal.Sgg[l]) : 0;      // 1 - residual / total
        Serial.printf(",%d:%.3f", FC_LAGS[l], r2);
        if (r2 > bestR2) {
            bestR2 = r2;
            fcal.lag = FC_LAGS[l];
            for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) fcal.M[i][j] = (float)M[i][j];
        }
    }
    Serial.println();
    fcal.r2 = bestR2;
    fcal.done = true;
    float rms = sqrtf(fcal.Sgg[0] / fcal.n);
    float meanQ = fcal.qSum / (fcal.n + fcal.skipped);
    Serial.printf("FCAL,%lu,%d,%.3f,%.6f,%.6f,%.6f,%.6f,%.2f,%lu,%.0f\n", fcal.n, fcal.lag, fcal.r2,
                  fcal.M[0][0], fcal.M[0][1], fcal.M[1][0], fcal.M[1][1], rms, fcal.skipped, meanQ);
    Serial.printf("E,FLOW,calibration: fit %.0f %%, delay %d ms, gyro rms %.2f rad/s, %lu of %lu frames below "
                  "flowMinQual (mean quality %.0f)%s - 'flowcal apply' then 'save'\n",
                  100 * fcal.r2, fcal.lag, rms, fcal.skipped, fcal.n + fcal.skipped, meanQ,
                  fcal.r2 < 0.8f ? " (POOR: rock about the sensor, over more texture)" :
                  rms < 0.5f ? " (rock it harder)" : "");
}

void flowCalApply() {
    if (!fcal.done) { Serial.println("ERR run 'flowcal start' / 'flowcal stop' first"); return; }
    // all or nothing: half a matrix is worse than the old one
    const char *names[4] = { "flowM11", "flowM12", "flowM21", "flowM22" };
    float vals[4] = { fcal.M[0][0], fcal.M[0][1], fcal.M[1][0], fcal.M[1][1] };
    for (int i = 0; i < 4; i++) {
        ParamDef *d = paramFind(names[i]);
        if (!d || !(vals[i] >= d->minV && vals[i] <= d->maxV)) {
            Serial.printf("ERR flowcal NOT applied: %s = %.6f is outside %g..%g\n", names[i], vals[i],
                          d ? d->minV : 0.0f, d ? d->maxV : 0.0f);
            return;
        }
    }
    for (int i = 0; i < 4; i++) paramSet(names[i], vals[i]);
    paramSet("flowDelayMs", fcal.lag);
    Serial.println("OK flow calibration applied ('save' to keep it)");
}

// ---------- EKF glue (flowEst 1)
bool ekfOn() { return P.flowEst > 0.5f; }

void ekfPublish() {
    const float g = 9.80665f;
    flow.vx = ekf.x[FlowEkf::VX];
    flow.vy = ekf.x[FlowEkf::VY];
    flow.px = ekf.x[FlowEkf::PX];
    flow.py = ekf.x[FlowEkf::PY];
    flow.trimPitch = atanf(ekf.x[FlowEkf::BX] / g) * RAD_TO_DEG;   // -g tan(pitch) + bx = 0
    flow.trimRoll = -atanf(ekf.x[FlowEkf::BY] / g) * RAD_TO_DEG;   //  g tan(roll) + by = 0
    flow.ekfH = ekf.x[FlowEkf::H];
    flow.ekfVz = ekf.x[FlowEkf::VZ];
    flow.ekfRatio = ekf.ratio;
}

// run the prediction up to now (called before every measurement and at 200 Hz)
void ekfPredictTo(uint32_t nowUs) {
    if (!ekfLastUs) { ekfLastUs = nowUs; return; }
    float dt = (nowUs - ekfLastUs) * 1e-6f;
    if (dt < 1e-4f) return;
    ekfLastUs = nowUs;
    if (dt > 0.05f) dt = 0.05f;
    ekfCfg.accNoise = P.ekfAccNoise;
    ekfCfg.biasNoise = P.ekfBiasNoise;
    ekfCfg.flowNoise = P.ekfFlowNoise;
    ekfCfg.rngNoise = P.ekfRngNoise;
    ekfCfg.drag = P.ekfDrag;
    ekfCfg.gate = P.ekfGate;
    bool horiz = millis() - flow.lastValidMs < 300;        // flow accepted lately: run the velocity
    // rotor lifting it: tilt accelerates it. Hand-held / bench: it does not.
    bool flying = (sysState == ST_ARMED_RC || sysState == ST_FAILSAFE) && fabsf(mainRpm()) > 1500;
    if (aUpN) { aUpLast = aUpSum / aUpN; aUpSum = 0; aUpN = 0; }   // mean over this step (no aliasing)
    ekf.predict(dt, rollDeg * DEG_TO_RAD, pitchDeg * DEG_TO_RAD, fgR, flowPsiDeg() * DEG_TO_RAD, horiz, flying,
                aUpLast, ekfCfg);
    ekfPublish();
}

// ---------- frame processing
// position to 0, and the current nose direction becomes +x ("up" on the GUI map)
void flowZero() {
    flow.px = flow.py = 0;
    flow.yaw0 = yawDeg;
    ph.spX = ph.spY = 0;
    if (ekfOn()) ekf.zeroPos();
}

void flowOnRange(uint8_t q, int32_t mm) {
    uint32_t now = millis();
    float dt = flow.lastRangeMs ? (now - flow.lastRangeMs) * 1e-3f : 0.05f;
    // > 20 cm in one frame (~55 ms) is faster than it can fly vertically: something passed under it
    if (mm > 0 && flow.rangeMm > 0 && abs(mm - flow.rangeMm) > 200 && now - flow.lastRangeMs < 200)
        flow.rangeJumpMs = now | 1;
    flow.rangeQ = q;
    flow.rangeMm = mm;
    flow.lastRangeMs = now;
    flow.rangeFrames++;
    if (mm > 0) flow.lastGoodRangeMs = now;
    float c =cosf(rollDeg * DEG_TO_RAD) * cosf(pitchDeg * DEG_TO_RAD);
    flow.hgt = mm > 0 ? mm * 0.001f * c : 0;    // also without flow frames (VL53L1X alone)
    flow.hgtOk = mm > 0 && flow.hgt >= P.flowMinHgt && flow.hgt <= P.flowMaxHgt;
    if (ekfOn() && mm > 0 && mm < 6000) {
        ekfPredictTo(micros());
        ekf.updateRange(mm * 0.001f, c, dt, ekfCfg);
        ekfPublish();
    }
}

void posHoldStep(float dt);

void flowOnFlow(uint8_t q, int32_t mx, int32_t my) {
    uint32_t nowUs = micros();
    float dt = flow.lastFlowUs ? (nowUs - flow.lastFlowUs) * 1e-6f : 0.01f;
    flow.lastFlowUs = nowUs;
    flow.lastFlowMs = millis();
    flow.frames++;
    flow.fpsFrames++;
    if (flow.lastFlowMs - flow.fpsStartMs >= 1000) {
        flow.fps = flow.fpsFrames * 1000.0f / (flow.lastFlowMs - flow.fpsStartMs);
        flow.fpsFrames = 0;
        flow.fpsStartMs = flow.lastFlowMs;
    }
    flow.quality = q;
    flow.motionX = mx;
    flow.motionY = my;

    flow.fx = P.flowM11 * mx + P.flowM12 * my;
    flow.fy = P.flowM21 * mx + P.flowM22 * my;
    flowGyroAt((int)(P.flowDelayMs + 0.5f), flow.gq, flow.gp);
    if (fcal.running) flowCalAdd(mx, my);

    bool rangeFresh = flow.rangeMm > 0 && millis() - flow.lastRangeMs < 300;
    float tilt = cosf(rollDeg * DEG_TO_RAD) * cosf(pitchDeg * DEG_TO_RAD);
    flow.hgt = rangeFresh ? flow.rangeMm * 0.001f * tilt : 0;
    flow.hgtOk = rangeFresh && flow.hgt >= P.flowMinHgt && flow.hgt <= P.flowMaxHgt;
    bool dtOk = dt > 0.002f && dt < 0.05f;
    flow.valid = flow.hgtOk && dtOk && q >= P.flowMinQual;

    float dtc = constrain(dt, 0.005f, 0.03f);
    uint32_t now = millis();
    if (flow.valid) {                          // velocity measured by this frame alone (logged as fvxm / fvym)
        flow.vxRaw = flow.hgt * (flow.fx - flow.gq);
        flow.vyRaw = flow.hgt * (flow.gp - flow.fy);
    } else {
        flow.vxRaw = flow.vyRaw = 0;           // nothing measured (not the last value)
    }
    if (ekfOn()) {
        ekfPredictTo(nowUs);
        bool acc = flow.valid && ekf.updateFlow(flow.fx - flow.gq, flow.gp - flow.fy, tilt, ekfCfg);
        if (acc) flow.lastValidMs = now;
        flow.valid = acc;                      // gated-out frames do not drive the hold
        ekfPublish();
    } else {
        // flowEst 0: low-pass the measured velocity and integrate it
        if (flow.valid) {
            if (now - flow.lastValidMs > 300) flow.vx = flow.vy = 0;   // first frame after a gap: no stale velocity
            flow.lastValidMs = now;
            float a = dtc / (dtc + 1.0f / (2.0f * PI * P.flowLpfHz));
            flow.vx += a * (flow.vxRaw - flow.vx);
            flow.vy += a * (flow.vyRaw - flow.vy);
        }
        if (flow.valid || now - flow.lastValidMs < 200) {
            // a few low-quality frames: keep integrating the last velocity rather than drop the motion
            float c = cosf(flowPsiDeg() * DEG_TO_RAD), s = sinf(flowPsiDeg() * DEG_TO_RAD);
            flow.px += (flow.vx * c - flow.vy * s) * dtc;
            flow.py += (flow.vx * s + flow.vy * c) * dtc;
        }
    }
    posHoldStep(dtc);
}

// ---------- MSP v2 parser
uint8_t crc8DvbS2(uint8_t crc, uint8_t b) {
    crc ^= b;
    for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    return crc;
}

struct MspParser {
    uint8_t st = 0, crc = 0;
    uint16_t cmd = 0, len = 0, pos = 0;
    uint8_t buf[64];
} msp;

int32_t rdI32(const uint8_t *b) {
    return (int32_t)((uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24));
}

void mspFrame() {
    if (msp.cmd == MSP2_SENSOR_OPTIC_FLOW && msp.len >= 9) flowOnFlow(msp.buf[0], rdI32(msp.buf + 1), rdI32(msp.buf + 5));
    // tofOn 1: the height comes from the VL53L1X on Wire1 (tof.h), not from the module
    else if (msp.cmd == MSP2_SENSOR_RANGEFINDER && msp.len >= 5 && P.tofOn < 0.5f) flowOnRange(msp.buf[0], rdI32(msp.buf + 1));
}

void mspByte(uint8_t b) {
    switch (msp.st) {
        case 0: msp.st = (b == '$') ? 1 : 0; break;
        case 1: msp.st = (b == 'X') ? 2 : 0; break;
        case 2: msp.st = (b == '<' || b == '>' || b == '!') ? 3 : 0; break;
        case 3: msp.crc = crc8DvbS2(0, b); msp.st = 4; break;                         // flag
        case 4: msp.cmd = b; msp.crc = crc8DvbS2(msp.crc, b); msp.st = 5; break;
        case 5: msp.cmd |= (uint16_t)b << 8; msp.crc = crc8DvbS2(msp.crc, b); msp.st = 6; break;
        case 6: msp.len = b; msp.crc = crc8DvbS2(msp.crc, b); msp.st = 7; break;
        case 7:
            msp.len |= (uint16_t)b << 8; msp.crc = crc8DvbS2(msp.crc, b); msp.pos = 0;
            if (msp.len > sizeof(msp.buf)) msp.st = 0;
            else msp.st = msp.len ? 8 : 9;
            break;
        case 8:
            msp.buf[msp.pos++] = b; msp.crc = crc8DvbS2(msp.crc, b);
            if (msp.pos >= msp.len) msp.st = 9;
            break;
        case 9:
            if (b == msp.crc) mspFrame(); else flow.crcErrors++;
            msp.st = 0;
            break;
        default: msp.st = 0;
    }
}

void flowInit() {
    static uint8_t rxExtra[512];                // ~150 ms of frames: an SD card write cannot overflow it
    if (P.flowOn > 0.5f) {
        Serial1.addMemoryForRead(rxExtra, sizeof(rxExtra));
        Serial1.begin(115200);
    }
}

// ---------- position hold
int posSwitchPos() {
    float v = rcChannel(P.posSwCh);
    if (v < 900) return 0;                                  // channel not present
    return v < 1300 ? 0 : (v < 1700 ? 1 : 2);
}

void posHoldDisengage(bool lost) {
    if (ph.engaged) {
        Serial.printf("E,POSHOLD,%s\n", lost ? "flow/height not usable - back to angle mode" : "off");
        if (lost) beep(BP_ERROR);
    }
    ph.engaged = false;
    ph.mode = 0;
}

// engage / disengage, every loop
void posHoldSupervise() {
    bool allowed = flightModesForced && sysState == ST_ARMED_RC && P.posMode > 0.5f;
    ph.want = allowed ? min(posSwitchPos(), (int)(P.posMode + 0.5f)) : 0;
    uint32_t now = millis();
    bool usable = flow.valid && now - flow.lastFlowMs < 100 && flow.hgt >= (ph.engaged ? 0.8f : 1.0f) * P.posMinHgt;
    if (usable) { ph.unusableSinceMs = 0; if (!ph.usableSinceMs) ph.usableSinceMs = now | 1; }
    else { ph.usableSinceMs = 0; if (!ph.unusableSinceMs) ph.unusableSinceMs = now | 1; }

    if (ph.want == 0) { posHoldDisengage(false); return; }
    if (ph.engaged && ph.unusableSinceMs && now - ph.unusableSinceMs > 200) { posHoldDisengage(true); return; }
    if (!ph.engaged && ph.usableSinceMs && now - ph.usableSinceMs > 500) {
        ph.engaged = true;
        ph.ix = ph.iy = 0;
        ph.spX = flow.px; ph.spY = flow.py;
        ph.braking = ph.want == 2;                  // stop first, then hold where it stopped
        ph.brakeStartMs = now;
        ph.rollSp = rollDeg; ph.pitchSp = pitchDeg;
        ph.mode = ph.want;
        beep(BP_CLICK);
        Serial.printf("E,POSHOLD,%s hold engaged at %.2f m\n", ph.want == 2 ? "position" : "velocity", flow.hgt);
    }
    if (ph.engaged && ph.mode != ph.want) {
        if (ph.want == 2) { ph.braking = true; ph.brakeStartMs = now; }   // velocity -> position: capture after stopping
        ph.mode = ph.want;
    }
}

// one control step per flow frame
void posHoldStep(float dt) {
    if (!ph.engaged || !flow.valid) return;
    float stF = rcStick(P.chPitch);                 // stick forward = +  (same sign the angle mode uses, negated)
    float stR = rcStick(P.chRoll);                  // stick right = +
    bool sticks = fabsf(stF) > 0.08f || fabsf(stR) > 0.08f;
    float c = cosf(flowPsiDeg() * DEG_TO_RAD), s = sinf(flowPsiDeg() * DEG_TO_RAD);

    if (ph.mode == 2 && !sticks) {
        if (ph.braking) {
            // stop first, then hold where it stopped (no spring back)
            ph.vspX = ph.vspY = 0;
            if (hypotf(flow.vx, flow.vy) < 0.15f || millis() - ph.brakeStartMs > 2000) {
                ph.braking = false;
                ph.spX = flow.px; ph.spY = flow.py;
            }
        } else {
            float eN = ph.spX - flow.px, eE = ph.spY - flow.py;
            float vN = P.posKp * eN, vE = P.posKp * eE;
            float m = hypotf(vN, vE);
            if (m > P.posMaxVel) { vN *= P.posMaxVel / m; vE *= P.posMaxVel / m; }
            ph.vspX = vN * c + vE * s;              // heading frame -> body
            ph.vspY = -vN * s + vE * c;
        }
    } else {
        ph.vspX = stF * P.posStickVel;
        ph.vspY = stR * P.posStickVel;
        if (ph.mode == 2 && sticks) { ph.braking = true; ph.brakeStartMs = millis(); ph.spX = flow.px; ph.spY = flow.py; }
    }

    float ex = ph.vspX - flow.vx, ey = ph.vspY - flow.vy;
    float ax = P.velKp * ex + ph.ix;                // forward tilt wanted (deg)
    float ay = P.velKp * ey + ph.iy;                // right tilt wanted (deg)
    float m = hypotf(ax, ay);
    bool sat = m > P.posMaxTilt;
    if (sat) { ax *= P.posMaxTilt / m; ay *= P.posMaxTilt / m; }
    // integrate unless that pushes further into the tilt limit
    float nix = constrain(ph.ix + P.velKi * ex * dt, -P.velIntMax, P.velIntMax);
    float niy = constrain(ph.iy + P.velKi * ey * dt, -P.velIntMax, P.velIntMax);
    if (!(sat && ex * ax > 0)) ph.ix = nix;
    if (!(sat && ey * ay > 0)) ph.iy = niy;
    ph.pitchSp = -ax;                               // nose down accelerates forward
    ph.rollSp = ay;                                 // right side down accelerates right
}

// every loop: read the module, supervise the hold
void flowService() {
    int m = ekfOn() ? 1 : 0;
    if (m != ekfModeLast) {                    // boot or estimator switched: start the EKF from here
        ekf.reset();
        ekf.x[FlowEkf::PX] = flow.px;
        ekf.x[FlowEkf::PY] = flow.py;
        ekfLastUs = 0;
        ekfModeLast = m;
    }
    if (P.flowOn > 0.5f) {
        int n = 0;
        while (Serial1.available() && n++ < 256) mspByte((uint8_t)Serial1.read());
    }
    if (millis() - flow.lastFlowMs > 100) flow.valid = false;
    if (millis() - flow.lastRangeMs > 300) { flow.hgt = 0; flow.hgtOk = false; }   // no height: show 0
    if (m) {
        // no valid range for 0.5 s: stop the height estimate (it would drift on the accelerometer alone)
        if (ekf.hInit && millis() - flow.lastGoodRangeMs > 500) {
            ekf.loseHeight();
            ekfPublish();
            static uint32_t lastMsgMs = 0;
            flow.heightLost++;
            if (millis() - lastMsgMs > 5000) lastMsgMs = millis(), Serial.println("E,FLOW,no valid range for 0.5 s - height estimate stopped until the rangefinder is back");
        }
        if (micros() - ekfLastUs > 5000) ekfPredictTo(micros());     // 200 Hz between measurements
    } else if (millis() - flow.lastValidMs > 300) {
        flow.vx = flow.vy = 0;                 // not measuring: show 0, not the last value
    }
    if (millis() - flow.fpsStartMs > 2000) { flow.fps = 0; flow.fpsStartMs = millis(); flow.fpsFrames = 0; }
    posHoldSupervise();
}

// value for the 'phm' log column: engaged mode, or minus the wanted mode when it cannot engage
int posHoldLogMode() {
    return ph.engaged ? ph.mode : -ph.want;
}

void flowPrintStatus() {
    Serial.printf("FLOW,%.0f fps,q %u,range %ld mm (q %u),h %.2f m %s,valid %d,crc err %lu,"
                  "fx %.3f fy %.3f gq %.3f gp %.3f rad/s,v %.2f %.2f m/s,p %.2f %.2f m,hold %d\n",
                  flow.fps, flow.quality, (long)flow.rangeMm, flow.rangeQ, flow.hgt, flow.hgtOk ? "ok" : "out",
                  flow.valid ? 1 : 0, flow.crcErrors, flow.fx, flow.fy, flow.gq, flow.gp,
                  flow.vx, flow.vy, flow.px, flow.py, posHoldLogMode());
    if (ekfOn())
        Serial.printf("FLOW,EKF,h %.2f m,vz %.2f m/s,trim roll %.1f pitch %.1f deg,flow frames used %lu gated %lu,"
                      "range gated %lu,sd v %.2f m/s h %.3f m\n",
                      flow.ekfH, flow.ekfVz, flow.trimRoll, flow.trimPitch, ekf.flowAcc, ekf.flowRej, ekf.rngRej,
                      sqrtf(ekf.P[FlowEkf::VX][FlowEkf::VX]), sqrtf(ekf.P[FlowEkf::H][FlowEkf::H]));
    else
        Serial.println("FLOW,estimator: low-pass (flowEst 0)");
}
