// =====================================================
// tof.h - VL53L1X time-of-flight rangefinder on its own I2C bus (Wire1)
//
// Wiring (7Semi VL53L1X breakout):
//   VCC -> Teensy 3.3 V (not 5 V: the board's I2C pull-ups go to VCC and the Teensy pins are 3.3 V only)
//   GND -> GND,  SDA -> pin 17 (SDA1),  SCL -> pin 16 (SCL1),  XSHUT -> pin 15
//   Sensor window pointing straight down, nothing in its 27 deg cone (skids, wires).
// Library: Pololu VL53L1X (Arduino library manager).
//
// Long distance mode, 33 ms timing budget, one reading every 40 ms (25 Hz).
// Each reading goes to flowOnRange() exactly like the MechFlow range frames did, so the
// EKF height, the altitude hold and the range-jump check work unchanged.
// The bus is polled right after an IMU sample: a reading takes ~0.8 ms at 400 kHz, inside
// the 1 ms to the next sample (the motor / cyclic output runs in its own timer interrupt).
// If the sensor stops answering it is reset (XSHUT) and restarted - only disarmed with the
// rotor stopped, because a restart blocks the loop for up to ~100 ms.
// =====================================================
#pragma once

#include <Wire.h>
#include <VL53L1X.h>

constexpr uint32_t TOF_PERIOD_MS = 40;
constexpr uint32_t TOF_BUDGET_US = 33000;

struct TofState {
    bool present = false;              // started and answering
    uint32_t lastPollUs = 0, lastFrameMs = 0, lastTryMs = 0;
    uint32_t frames = 0, invalid = 0, i2cErrors = 0, restarts = 0;
    uint32_t errAtFrame = 0;           // i2cErrors at the last reading
    uint8_t status = 255;              // VL53L1X::RangeStatus of the last reading
    uint16_t mm = 0;                   // last raw reading
    float signal = 0, ambient = 0;     // return signal / ambient light (MCPS)
    float hz = 0;
    uint32_t hzFrames = 0, hzStartMs = 0;
} tof;

VL53L1X tofDev;

bool tofStart() {
    pinMode(PIN_TOF_XSHUT, OUTPUT);
    digitalWriteFast(PIN_TOF_XSHUT, LOW);       // hardware reset
    delay(2);
    digitalWriteFast(PIN_TOF_XSHUT, HIGH);
    delay(3);                                   // boot takes 1.2 ms
    Wire1.begin();
    Wire1.setClock(400000);
    tofDev.setBus(&Wire1);
    tofDev.setTimeout(100);
    tof.present = tofDev.init() && tofDev.setDistanceMode(VL53L1X::Long) &&
                  tofDev.setMeasurementTimingBudget(TOF_BUDGET_US);
    if (tof.present) tofDev.startContinuous(TOF_PERIOD_MS);
    tof.lastTryMs = tof.lastFrameMs = millis();
    return tof.present;
}

void tofInit() {
    if (P.tofOn < 0.5f) return;
    if (tofStart())
        Serial.printf("E,TOF,VL53L1X started on Wire1 (SDA 17, SCL 16): long mode, %lu Hz\n", 1000 / TOF_PERIOD_MS);
    else
        Serial.println("E,TOF,VL53L1X NOT found on Wire1 - check VCC 3.3 V, SDA 17, SCL 16, XSHUT 15 (retrying while disarmed)");
}

bool tofMayRestart() {
    bool disarmed = sysState == ST_READY || sysState == ST_NO_RC || sysState == ST_FAULT;
    return disarmed && fabsf(mainRpm()) < 100;
}

// after each IMU sample
void tofService() {
    if (P.tofOn < 0.5f) return;
    uint32_t now = millis();
    if (now - tof.hzStartMs >= 1000) {
        tof.hz = tof.hzFrames * 1000.0f / (now - tof.hzStartMs);
        tof.hzFrames = 0;
        tof.hzStartMs = now;
    }
    if (!tof.present) {
        if (now - tof.lastTryMs > 2000 && tofMayRestart()) {
            tof.restarts++;
            if (tofStart()) Serial.println("E,TOF,VL53L1X restarted");
        }
        return;
    }
    if (now - tof.lastFrameMs > 500) {          // stopped answering
        tof.present = false;
        tof.lastTryMs = now;
        // tell apart: bus errors (wiring / pull-ups) vs sensor alive but not ranging (it reset itself:
        // supply dip, XSHUT glitch)
        uint32_t errs = tof.i2cErrors - tof.errAtFrame;
        uint16_t id = tofDev.readReg16Bit(VL53L1X::IDENTIFICATION__MODEL_ID);
        bool idOk = tofDev.last_status == 0 && id == 0xEACC;
        Serial.printf("E,TOF,VL53L1X stopped - height lost: %lu I2C errors since the last reading, %s\n", errs,
                      idOk ? (errs ? "sensor answers now (bus glitch?)"
                                   : "sensor answers but stopped ranging (it reset itself: check VCC / GND / XSHUT wires)")
                           : "sensor does not answer (check SDA 17 / SCL 16 / VCC / GND wires)");
        return;
    }
    // poll every 3 ms once the next reading is due
    uint32_t nowUs = micros();
    if (now - tof.lastFrameMs < TOF_PERIOD_MS - 8 || nowUs - tof.lastPollUs < 3000) return;
    tof.lastPollUs = nowUs;
    bool ready = tofDev.dataReady();
    if (tofDev.last_status) { tof.i2cErrors++; return; }
    if (!ready) return;

    uint16_t mm = tofDev.read(false);
    if (tofDev.last_status) { tof.i2cErrors++; return; }
    const VL53L1X::RangingData &r = tofDev.ranging_data;
    tof.lastFrameMs = now;
    tof.errAtFrame = tof.i2cErrors;
    tof.frames++;
    tof.hzFrames++;
    tof.mm = mm;
    tof.status = r.range_status;
    tof.signal = r.peak_signal_count_rate_MCPS;
    tof.ambient = r.ambient_count_rate_MCPS;
    // valid, or valid but below the 4 cm minimum (on the ground), or the first reading after a start
    bool ok = (r.range_status == VL53L1X::RangeValid || r.range_status == VL53L1X::RangeValidMinRangeClipped ||
               r.range_status == VL53L1X::RangeValidNoWrapCheckFail) && mm > 0;
    if (!ok) tof.invalid++;
    flowOnRange(ok ? 100 : 0, ok ? (int32_t)mm : -1);
}

void tofPrintStatus() {
    if (P.tofOn < 0.5f) { Serial.println("TOF,off (tofOn 0): height from the MechFlow module"); return; }
    Serial.printf("TOF,%s,%.0f Hz,%u mm,%s,signal %.1f ambient %.2f MCPS,frames %lu invalid %lu,i2c err %lu,restarts %lu\n",
                  tof.present ? "running" : "NOT ANSWERING", tof.hz, tof.mm,
                  tof.status == 255 ? "no reading yet" : VL53L1X::rangeStatusToString((VL53L1X::RangeStatus)tof.status),
                  tof.signal, tof.ambient, tof.frames, tof.invalid, tof.i2cErrors, tof.restarts);
}
