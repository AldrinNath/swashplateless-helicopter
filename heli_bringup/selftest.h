// =====================================================
// selftest.h - hardware checks, one result line per item:
//   R,<item>,PASS|WARN|FAIL|INFO,<detail>
// FAIL on the IMU or encoder blocks arming; RC and SD only warn.
// =====================================================
#pragma once

bool faultImu = true;
bool faultEnc = true;
bool gyroCalibrated = false;

void stResult(const char *item, const char *level, const char *fmt, ...) {
    char detail[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(detail, sizeof(detail), fmt, ap);
    va_end(ap);
    Serial.printf("R,%s,%s,%s\n", item, level, detail);
}

void testIndicators() {
    // Each colour 300 ms, then a beep: the GUI asks the user to confirm
    const LedColor seq[3] = { C_RED, C_GREEN, C_BLUE };
    for (int i = 0; i < 3; i++) {
        ledTest(seq[i], 0.3f);
        statusDelay(320);
    }
    stResult("LED", "INFO", "shown red, green, blue - check each lit (ledInvert=1 if inverted)");
    beepByName("click");
    statusDelay(100);
    beepByName("selftest_ok");
    stResult("BUZZER", "INFO", "%.0f Hz beep played - check it was heard", P.buzzerHz);
}

void testImu() {
    faultImu = true;

    if (!imuOk) imuOk = imuInit();
    if (!imuOk) {
        stResult("IMU_I2C", "FAIL", "no reply at 0x68 (SDA 18, SCL 19, AD0 to GND, 3.3 V)");
        return;
    }

    if (imuWhoAmI == 0x68) stResult("IMU_I2C", "PASS", "WHO_AM_I 0x68 (MPU6050)");
    else stResult("IMU_I2C", "WARN", "WHO_AM_I 0x%02X (not a genuine MPU6050 - clone?)", imuWhoAmI);

    // Data-ready interrupt rate
    uint32_t c0 = imuIntCount;
    statusDelay(200);
    float hz = (imuIntCount - c0) * 5.0f;
    if (hz > 800 && hz < 1200) stResult("IMU_INT", "PASS", "data ready %.0f Hz on pin 2", hz);
    else if (hz > 0) stResult("IMU_INT", "WARN", "data ready %.0f Hz (expected 1000)", hz);
    else {
        stResult("IMU_INT", "FAIL", "no interrupts on pin 2");
        return;
    }

    // Accel magnitude and gyro noise over 0.3 s
    float sumN = 0, sumG = 0, sumG2 = 0;
    int n = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < 300) {
        statusUpdate();
        if (imuService()) {
            float norm = sqrtf(accB[0] * accB[0] + accB[1] * accB[1] + accB[2] * accB[2]);
            float gm = sqrtf(gyrB[0] * gyrB[0] + gyrB[1] * gyrB[1] + gyrB[2] * gyrB[2]);
            sumN += norm; sumG += gm; sumG2 += gm * gm;
            n++;
        }
    }
    if (n < 100) {
        stResult("IMU_DATA", "FAIL", "only %d samples in 0.3 s", n);
        return;
    }
    float meanN = sumN / n;
    float gyroMean = sumG / n;
    if (meanN > 0.92f && meanN < 1.08f) stResult("IMU_ACCEL", "PASS", "|a| = %.3f g, roll %.1f pitch %.1f", meanN, rollDeg, pitchDeg);
    else stResult("IMU_ACCEL", "FAIL", "|a| = %.3f g (expected 1.0) - run the 6-side accel calibration (IMU tab)", meanN);

    if (!gyroCalibrated) stResult("IMU_GYRO", "WARN", "not calibrated yet ('cal' with the heli still)");
    else if (gyroMean < 1.5f) stResult("IMU_GYRO", "PASS", "residual rate %.2f deg/s", gyroMean);
    else stResult("IMU_GYRO", "WARN", "residual rate %.2f deg/s (moving? recalibrate)", gyroMean);

    stResult("IMU_TEMP", imuTempC > -10 && imuTempC < 70 ? "PASS" : "WARN", "%.1f C", imuTempC);

    faultImu = !(meanN > 0.92f && meanN < 1.08f);
}

void testEncoder() {
    faultEnc = true;

    uint32_t r0 = encReads, e0 = encErrors, j0 = encJumps;
    statusDelay(250);
    uint32_t reads = encReads - r0, errs = encErrors - e0, jumps = encJumps - j0;

    // one read per motor ISR tick (more with retries)
    uint32_t expected = controlHz / 4;
    if (reads < expected * 8 / 10) {
        stResult("ENC_SPI", "FAIL", "only %lu reads in 0.25 s, expected %lu (ISR not running?)", reads, expected);
        return;
    }
    if (errs == 0 && !encoderLost) stResult("ENC_SPI", "PASS", "%lu reads, 0 errors, angle %u", reads, encAngle);
    else if (errs * 100 < reads && !encoderLost) stResult("ENC_SPI", "WARN", "%lu reads, %lu errors, %lu jumps", reads, errs, jumps);
    else {
        stResult("ENC_SPI", "FAIL", "%lu reads, %lu errors - check CS 10, MOSI 11, MISO 12, SCK 13, 3.3/5 V", reads, errs);
        return;
    }

    uint16_t agcReg = 0, mag = 0;
    if (!encReadDiag(agcReg, mag)) {
        stResult("ENC_MAGNET", "WARN", "diagnostic read failed");
        faultEnc = false;
        return;
    }
    uint8_t agc = agcReg & 0xFF;
    bool lf = agcReg & (1 << 8), cof = agcReg & (1 << 9), magh = agcReg & (1 << 10), magl = agcReg & (1 << 11);
    if (magh || magl || cof || !lf) {
        stResult("ENC_MAGNET", "FAIL", "AGC %u MAG %u%s%s%s%s", agc, mag,
                 magh ? " field too STRONG" : "", magl ? " field too WEAK" : "",
                 cof ? " CORDIC overflow" : "", lf ? "" : " loops not ready");
        return;
    }
    stResult("ENC_MAGNET", agc > 20 && agc < 235 ? "PASS" : "WARN", "AGC %u (ideal ~128), MAG %u", agc, mag);
    faultEnc = false;
}

void testRc() {
    // Measure the frame rate here: rcFps is only updated by loop()
    uint32_t f0 = rcFrames;
    uint32_t t0 = millis();
    while (millis() - t0 < 500) { rcService(); statusUpdate(); }
    float fps = (rcFrames - f0) * 2.0f;
    if (!rcEverSeen) {
        stResult("RC_PPM", "WARN", "no PPM on pin 14 - receiver bound? output mode PPM?");
        return;
    }
    if (!rcOk()) {
        stResult("RC_PPM", "WARN", "PPM seen earlier but lost now");
        return;
    }
    stResult("RC_PPM", rcCount >= 6 ? "PASS" : "WARN", "%d channels, %.0f frames/s, bad %lu",
             rcCount, fps, rcBadFrames);
    if (rcArmSwitch()) stResult("RC_ARM", "WARN", "arm switch (CH%d) is ON - must be OFF to arm", paramChannel(P.chArm));
    if (rcThrottle() * 100.0f > P.armThrPct) stResult("RC_THR", "WARN", "throttle stick not low (%.0f %%)", rcThrottle() * 100.0f);
}

void testSd(bool speed) {
    if (!sdOk) sdInit();
    if (!sdOk) {
        stResult("SD", "WARN", "no card in the built-in slot (FAT32/exFAT)");
        return;
    }
    stResult("SD", "PASS", "%.1f GB, %.1f GB used", sdTotalBytes / 1e9, sdUsedBytes / 1e9);
    if (sdLogActive) return;               // never test while logging
    float w, r;
    bool ok = sdSpeedTest(speed ? 2048 : 256, w, r);
    if (ok) stResult("SD_RW", w > 300 ? "PASS" : "WARN", "write %.0f KB/s, read %.0f KB/s, verified", w, r);
    else stResult("SD_RW", "FAIL", "write/read-back failed");
}

void testEsc() {
    stResult("ESC", "INFO", "no telemetry wire: use 'escbeep main' / 'escbeep tail' - each ESC should beep");
    stResult("ESC_DSHOT", "INFO", "DShot300 @ %lu Hz, %s, ISR max %.1f us", (unsigned long)controlHz,
             P.dshotMode > 0.5f ? "both pins together" : "one pin at a time",
             isrMaxCycles * 1e6f / F_CPU_ACTUAL);
}

void testTof() {
    if (P.tofOn < 0.5f) return;
    if (!tof.present) {
        stResult("TOF", "WARN", "VL53L1X not answering on Wire1 - VCC 3.3 V, SDA 17, SCL 16, XSHUT 15 (no alt hold)");
        return;
    }
    if (tof.frames == 0) { stResult("TOF", "PASS", "VL53L1X answering, ranging started ('flow' shows the readings)"); return; }
    stResult("TOF", "PASS", "VL53L1X %u mm (%s), %lu readings", tof.mm,
             VL53L1X::rangeStatusToString((VL53L1X::RangeStatus)tof.status), tof.frames);
}

void runSelfTest(bool sdSpeed = false) {
    Serial.println("R_BEGIN");
    testIndicators();
    testImu();
    testEncoder();
    testRc();
    testSd(sdSpeed);
    testEsc();
    testTof();
    Serial.printf("R_END,%s\n", (faultImu || faultEnc) ? "FAULT" : "OK");
    if (!faultImu && !faultEnc) beep(BP_SELFTEST_OK);
}
