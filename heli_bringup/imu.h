// =====================================================
// imu.h - MPU6050, all three axes
//
// Body frame (aerospace): x forward, y right, z down.
//   roll  + = right side down     p = roll rate
//   pitch + = nose up             q = pitch rate
//   yaw   + = nose right          r = yaw rate (yaw drifts: no magnetometer)
//
// Mounting: P.imuRot = where the chip's X arrow points (0 nose, 1 right,
// 2 tail, 3 left), P.imuFlip = 1 if the chip is upside down.
// Attitude: Mahony filter at 1 kHz; accel correction skipped when |a| is
// off 1 g by more than P.accelGate (vibration / manoeuvres).
// =====================================================
#pragma once

#include <Wire.h>

volatile bool imuDataReady = false;
volatile uint32_t imuIntCount = 0;

bool     imuOk = false;
uint8_t  imuWhoAmI = 0;
float    gyroScale = 65.5f;          // LSB per deg/s
float    accelScale = 4096.0f;       // LSB per g
float    gyroBias[3] = { 0, 0, 0 };  // deg/s, chip frame

// Body-frame outputs
float accB[3] = { 0, 0, 1 };         // g (specific force; level = 0,0,-1)
float accLp[3] = { 0, 0, -1 };       // low-passed accel used for the attitude correction
float gyrB[3] = { 0, 0, 0 };         // deg/s (p, q, r)
float rollDeg = 0, pitchDeg = 0, yawDeg = 0;
float imuTempC = 0;

float q0 = 1, q1 = 0, q2 = 0, q3 = 0; // NED attitude quaternion

// Vibration: RMS of accel around its slow mean, per body axis (g)
float vibMean[3] = { 0, 0, -1 };
float vibSq[3] = { 0, 0, 0 };
float vibRms[3] = { 0, 0, 0 };

// Diagnostics
uint32_t imuSamples = 0;
uint32_t imuI2cErrors = 0;
uint32_t imuGyroSat = 0;
uint32_t imuAccelSat = 0;
uint32_t imuGated = 0;
uint32_t imuLastSampleMs = 0;
float    imuRateHz = 0;
uint32_t imuRateSamples = 0;
uint32_t imuRateStartMs = 0;
bool     imuAccelUsed = true;

void imuISR() {
    imuDataReady = true;
    imuIntCount++;
}

bool mpuWrite(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t *buf, uint8_t n) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(MPU_ADDR, n) != n) return false;
    for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
}

// Raw chip-frame reading: accel xyz, temperature, gyro xyz (14 bytes)
bool mpuReadRaw(int16_t acc[3], int16_t gyr[3], int16_t &temp) {
    uint8_t b[14];
    if (!mpuRead(0x3B, b, 14)) return false;
    acc[0] = (b[0] << 8) | b[1];
    acc[1] = (b[2] << 8) | b[3];
    acc[2] = (b[4] << 8) | b[5];
    temp   = (b[6] << 8) | b[7];
    gyr[0] = (b[8] << 8) | b[9];
    gyr[1] = (b[10] << 8) | b[11];
    gyr[2] = (b[12] << 8) | b[13];
    return true;
}

// Raw accel -> g in chip axes, with the 6-side calibration applied
void accelCorrect(const int16_t a[3], float s[3]) {
    s[0] = ((float)a[0] / accelScale - P.accOffX) * P.accGainX;
    s[1] = ((float)a[1] / accelScale - P.accOffY) * P.accGainY;
    s[2] = ((float)a[2] / accelScale - P.accOffZ) * P.accGainZ;
}

// Chip frame (x arrow, y, z up out of the component side) -> body NED
void chipToBody(const float s[3], float b[3]) {
    int rot = constrain((int)(P.imuRot + 0.5f), 0, 3);
    float ux, uy, uz = s[2];
    // aligned frame u: x forward, y left, z up
    switch (rot) {
        default:
        case 0: ux =  s[0]; uy =  s[1]; break;   // arrow to the nose
        case 1: ux =  s[1]; uy = -s[0]; break;   // arrow to the right
        case 2: ux = -s[0]; uy = -s[1]; break;   // arrow to the tail
        case 3: ux = -s[1]; uy =  s[0]; break;   // arrow to the left
    }
    if (P.imuFlip > 0.5f) { uy = -uy; uz = -uz; }   // upside down: rolled 180 deg
    b[0] = ux;
    b[1] = -uy;
    b[2] = -uz;
}

bool imuConfigure() {
    uint8_t dl = constrain((int)(P.dlpf + 0.5f), 0, 6);

    uint8_t gsel = 0;
    if (P.gyroRange >= 2000) { gsel = 3; gyroScale = 16.4f; }
    else if (P.gyroRange >= 1000) { gsel = 2; gyroScale = 32.8f; }
    else if (P.gyroRange >= 500) { gsel = 1; gyroScale = 65.5f; }
    else { gsel = 0; gyroScale = 131.0f; }

    uint8_t asel = 0;
    if (P.accelRange >= 16) { asel = 3; accelScale = 2048.0f; }
    else if (P.accelRange >= 8) { asel = 2; accelScale = 4096.0f; }
    else if (P.accelRange >= 4) { asel = 1; accelScale = 8192.0f; }
    else { asel = 0; accelScale = 16384.0f; }

    bool ok = true;
    ok &= mpuWrite(0x6B, 0x01);                // wake, PLL clock
    ok &= mpuWrite(0x19, dl == 0 ? 7 : 0);     // 1 kHz sample rate
    ok &= mpuWrite(0x1A, dl);
    ok &= mpuWrite(0x1B, gsel << 3);
    ok &= mpuWrite(0x1C, asel << 3);
    ok &= mpuWrite(0x37, 0x10);                // INT active high, cleared by any read
    ok &= mpuWrite(0x38, 0x01);                // data-ready interrupt
    return ok;
}

// Gyro bias; returns false if the helicopter moved or the INT line is dead
bool imuCalibrateGyro(uint16_t samples = 1500) {
    float sum[3] = { 0, 0, 0 };
    float sumSq[3] = { 0, 0, 0 };
    uint16_t n = 0;
    uint32_t start = millis();

    while (n < samples) {
        statusUpdate();
        if (millis() - start > 5000) {
            Serial.println("E,IMU,gyro calibration timeout - check MPU INT on pin 2");
            return false;
        }
        if (!imuDataReady) continue;
        imuDataReady = false;

        int16_t a[3], g[3], t;
        if (!mpuReadRaw(a, g, t)) { imuI2cErrors++; continue; }
        for (int k = 0; k < 3; k++) {
            float v = (float)g[k] / gyroScale;
            sum[k] += v;
            sumSq[k] += v * v;
        }
        n++;
    }

    float worstStd = 0;
    for (int k = 0; k < 3; k++) {
        float mean = sum[k] / n;
        float var = sumSq[k] / n - mean * mean;
        worstStd = fmaxf(worstStd, sqrtf(fmaxf(var, 0)));
    }
    if (worstStd > 2.0f) {
        Serial.printf("E,IMU,moved during gyro calibration (noise %.2f deg/s) - keep still\n", worstStd);
        return false;
    }
    for (int k = 0; k < 3; k++) gyroBias[k] = sum[k] / n;
    Serial.printf("E,IMU,gyro bias %.3f %.3f %.3f deg/s (noise %.3f)\n",
                  gyroBias[0], gyroBias[1], gyroBias[2], worstStd);
    return true;
}

// Start the quaternion at the accelerometer attitude (yaw 0)
void imuResetAttitude() {
    int16_t a[3], g[3], t;
    if (!mpuReadRaw(a, g, t)) return;
    float s[3];
    accelCorrect(a, s);
    float b[3];
    chipToBody(s, b);
    float roll = atan2f(-b[1], -b[2]);
    float pitch = atan2f(b[0], sqrtf(b[1] * b[1] + b[2] * b[2]));
    float cr = cosf(roll / 2), sr = sinf(roll / 2), cp = cosf(pitch / 2), sp = sinf(pitch / 2);
    q0 = cr * cp; q1 = sr * cp; q2 = cr * sp; q3 = -sr * sp;
    for (int k = 0; k < 3; k++) { vibMean[k] = b[k]; vibSq[k] = 0; accLp[k] = b[k]; }
}

bool imuInit() {
    pinMode(PIN_MPU_INT, INPUT);
    Wire.begin();
    Wire.setClock(400000);
    delay(50);

    imuWhoAmI = 0;
    uint8_t who = 0;
    if (!mpuRead(0x75, &who, 1)) return false;
    imuWhoAmI = who;

    if (!imuConfigure()) return false;
    attachInterrupt(digitalPinToInterrupt(PIN_MPU_INT), imuISR, RISING);
    delay(100);
    imuResetAttitude();
    imuLastSampleMs = millis();
    imuRateStartMs = millis();
    return true;
}

// Mahony update, gyro in rad/s and 'down' unit vector in body frame
void mahony(float gx, float gy, float gz, float dx, float dy, float dz, bool useAccel, float kp, float dt) {
    if (useAccel) {
        // estimated 'down' direction from the quaternion
        float vx = 2 * (q1 * q3 - q0 * q2);
        float vy = 2 * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
        float ex = dy * vz - dz * vy;
        float ey = dz * vx - dx * vz;
        float ez = dx * vy - dy * vx;
        gx += kp * ex;
        gy += kp * ey;
        gz += kp * ez;
    }
    gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
    float a = q0, b = q1, c = q2;
    q0 += -b * gx - c * gy - q3 * gz;
    q1 += a * gx + c * gz - q3 * gy;
    q2 += a * gy - b * gz + q3 * gx;
    q3 += a * gz + b * gy - c * gx;
    float n = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}

// Call from loop(); returns true when a new sample was processed
bool imuService() {
    if (!imuOk || !imuDataReady) return false;
    imuDataReady = false;

    int16_t a[3], g[3], t;
    if (!mpuReadRaw(a, g, t)) {
        imuI2cErrors++;
        return false;
    }

    uint32_t nowMs = millis();
    imuLastSampleMs = nowMs;
    imuSamples++;
    imuRateSamples++;
    if (nowMs - imuRateStartMs >= 1000) {
        imuRateHz = imuRateSamples * 1000.0f / (nowMs - imuRateStartMs);
        imuRateSamples = 0;
        imuRateStartMs = nowMs;
    }

    for (int k = 0; k < 3; k++) {
        if (abs(g[k]) >= MPU_RAW_SATURATION) imuGyroSat++;
        if (abs(a[k]) >= MPU_RAW_SATURATION) imuAccelSat++;
    }

    float sa[3], sg[3];
    for (int k = 0; k < 3; k++) {
        sg[k] = (float)g[k] / gyroScale - gyroBias[k];
    }
    accelCorrect(a, sa);
    chipToBody(sa, accB);
    chipToBody(sg, gyrB);
    imuTempC = t / 340.0f + 36.53f;

    // vibration (1 s mean, RMS of the rest)
    for (int k = 0; k < 3; k++) {
        vibMean[k] += 0.005f * (accB[k] - vibMean[k]);
        float d = accB[k] - vibMean[k];
        vibSq[k] += 0.005f * (d * d - vibSq[k]);
        vibRms[k] = sqrtf(vibSq[k]);
    }

    // Attitude correction uses low-passed accel: rotor vibration (1/rev, 2/rev)
    // otherwise drags the 'down' direction around. While the rotor turns, the
    // gyro is trusted more (mahonyKpSpin) - same fix as on the roll rig.
    float la = 0.001f / (0.001f + 1.0f / (2.0f * PI * P.accLpfHz));
    for (int k = 0; k < 3; k++) accLp[k] += la * (accB[k] - accLp[k]);
    bool spinning = fabsf(rpmFiltered) > 500.0f;
    float kpNow = spinning ? P.mahonyKpSpin : P.mahonyKp;
    float gate = spinning ? fminf(P.accelGate, 0.15f) : P.accelGate;

    float norm = sqrtf(accLp[0] * accLp[0] + accLp[1] * accLp[1] + accLp[2] * accLp[2]);
    imuAccelUsed = norm > 0.1f && fabsf(norm - 1.0f) <= gate;
    if (!imuAccelUsed) imuGated++;

    const float d2r = PI / 180.0f;
    float dx = 0, dy = 0, dz = 0;
    if (imuAccelUsed) {
        dx = -accLp[0] / norm; dy = -accLp[1] / norm; dz = -accLp[2] / norm;   // 'down'
    }
    mahony(gyrB[0] * d2r, gyrB[1] * d2r, gyrB[2] * d2r, dx, dy, dz, imuAccelUsed, kpNow, 0.001f);

    const float r2d = 180.0f / PI;
    rollDeg  = atan2f(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)) * r2d - P.trimRoll;
    pitchDeg = asinf(constrain(2 * (q0 * q2 - q3 * q1), -1.0f, 1.0f)) * r2d - P.trimPitch;
    yawDeg   = atan2f(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3)) * r2d;
    return true;
}

inline bool imuFresh() {
    return imuOk && (millis() - imuLastSampleMs) < IMU_TIMEOUT_MS;
}

// 'level': average the untrimmed angles for 1 s and store them as trims
bool imuLevel() {
    float sr = 0, sp = 0;
    int n = 0;
    uint32_t start = millis();
    while (millis() - start < 1000) {
        statusUpdate();
        if (imuService()) {
            sr += rollDeg + P.trimRoll;
            sp += pitchDeg + P.trimPitch;
            n++;
        }
    }
    if (n < 100) return false;
    P.trimRoll = sr / n;
    P.trimPitch = sp / n;
    return true;
}

// ---------- 6-side accelerometer calibration
//
// Put the IMU (or the whole helicopter) still on each of its six sides and
// run 'acccal' once per side; the side is detected automatically. With all
// six: offset = (up + down) / 2, gain = 2 / (up - down) per chip axis.
// Captures use uncalibrated readings, so a re-calibration starts clean.

float   acalUp[3] = { 1, 1, 1 };      // reading with the axis pointing up (+1 g)
float   acalDown[3] = { -1, -1, -1 }; // pointing down (-1 g)
uint8_t acalMask = 0;                 // bit 2k = +k up, bit 2k+1 = -k up

const char *ACAL_SIDE[6] = { "+X up", "X down", "+Y up", "Y down", "+Z up (flat)", "Z down (upside down)" };

// Mean of 1000 uncalibrated samples (g, chip axes) and the largest std dev
bool imuAccelAverage(float mean[3], float &stdMax) {
    double sum[3] = { 0, 0, 0 }, sumSq[3] = { 0, 0, 0 };
    int n = 0;
    uint32_t start = millis();
    while (n < 1000) {
        statusUpdate();
        if (millis() - start > 3000) return false;
        if (!imuDataReady) continue;
        imuDataReady = false;
        int16_t a[3], g[3], t;
        if (!mpuReadRaw(a, g, t)) { imuI2cErrors++; continue; }
        for (int k = 0; k < 3; k++) {
            double v = (double)a[k] / accelScale;
            sum[k] += v;
            sumSq[k] += v * v;
        }
        n++;
    }
    stdMax = 0;
    for (int k = 0; k < 3; k++) {
        mean[k] = sum[k] / n;
        float var = sumSq[k] / n - (double)mean[k] * mean[k];
        stdMax = fmaxf(stdMax, sqrtf(fmaxf(var, 0)));
    }
    return true;
}

// Captures the current side. Returns 1 when all six are done and applied,
// 0 for a good capture, -1 on an error (message already printed).
int imuAccelCaptureSide() {
    float m[3], sd;
    if (!imuAccelAverage(m, sd)) {
        Serial.println("ERR acccal: no IMU data");
        return -1;
    }
    if (sd > 0.03f) {
        Serial.printf("ERR acccal: moving (noise %.3f g) - hold it still\n", sd);
        return -1;
    }
    int k = 0;
    for (int i = 1; i < 3; i++) if (fabsf(m[i]) > fabsf(m[k])) k = i;
    if (fabsf(m[k]) < 0.6f) {
        Serial.println("ERR acccal: no axis is vertical - put it flat on one side");
        return -1;
    }
    int slot = 2 * k + (m[k] < 0 ? 1 : 0);
    if (m[k] > 0) acalUp[k] = m[k];
    else acalDown[k] = m[k];
    acalMask |= 1 << slot;
    Serial.printf("ACAL,%u,%d,%.4f,%.4f,%.4f\n", acalMask, slot, m[0], m[1], m[2]);
    Serial.printf("E,IMU,captured side %s (%d of 6)\n", ACAL_SIDE[slot], __builtin_popcount(acalMask));

    if (acalMask != 0x3F) return 0;

    float off[3], gain[3];
    for (int i = 0; i < 3; i++) {
        off[i] = 0.5f * (acalUp[i] + acalDown[i]);
        gain[i] = 2.0f / (acalUp[i] - acalDown[i]);
        if (fabsf(off[i]) > 0.5f || gain[i] < 0.5f || gain[i] > 1.5f) {
            Serial.printf("ERR acccal: axis %c result out of range (offset %.3f gain %.3f) - redo\n",
                          'X' + i, off[i], gain[i]);
            acalMask = 0;
            return -1;
        }
    }
    P.accOffX = off[0];  P.accOffY = off[1];  P.accOffZ = off[2];
    P.accGainX = gain[0]; P.accGainY = gain[1]; P.accGainZ = gain[2];
    acalMask = 0;
    Serial.printf("ACAL_DONE,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", off[0], off[1], off[2], gain[0], gain[1], gain[2]);
    imuResetAttitude();
    return 1;
}

// 'accdiag': raw accel in every range (uncalibrated) + the calibrated value now.
// A good sensor shows |a| ~1.00 g in all ranges before calibration is even applied.
//   ADIAG,range_g,rawX,rawY,rawZ,gX,gY,gZ,|a|
//   ADIAG_CAL,offX,offY,offZ,gainX,gainY,gainZ,|a|_calibrated
void imuAccelDiag() {
    float savedRange = P.accelRange;
    const float ranges[4] = { 2, 4, 8, 16 };
    for (int i = 0; i < 4; i++) {
        P.accelRange = ranges[i];
        imuConfigure();
        statusDelay(80);                    // let the new range settle
        imuDataReady = false;
        float m[3], sd;
        if (!imuAccelAverage(m, sd)) {
            Serial.printf("ADIAG,%.0f,ERR no data\n", ranges[i]);
            continue;
        }
        float n = sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
        Serial.printf("ADIAG,%.0f,%.0f,%.0f,%.0f,%.4f,%.4f,%.4f,%.4f\n", ranges[i],
                      m[0] * accelScale, m[1] * accelScale, m[2] * accelScale, m[0], m[1], m[2], n);
    }
    P.accelRange = savedRange;
    imuConfigure();
    statusDelay(80);

    float m[3], sd;
    if (imuAccelAverage(m, sd)) {
        float c[3] = { (m[0] - P.accOffX) * P.accGainX, (m[1] - P.accOffY) * P.accGainY, (m[2] - P.accOffZ) * P.accGainZ };
        Serial.printf("ADIAG_CAL,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                      P.accOffX, P.accOffY, P.accOffZ, P.accGainX, P.accGainY, P.accGainZ,
                      sqrtf(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]));
    }
}

void imuResetYaw() {
    // remove the yaw part of the quaternion, keep roll and pitch
    float roll = atan2f(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2));
    float pitch = asinf(constrain(2 * (q0 * q2 - q3 * q1), -1.0f, 1.0f));
    float cr = cosf(roll / 2), sr = sinf(roll / 2), cp = cosf(pitch / 2), sp = sinf(pitch / 2);
    q0 = cr * cp; q1 = sr * cp; q2 = cr * sp; q3 = -sr * sp;
}
