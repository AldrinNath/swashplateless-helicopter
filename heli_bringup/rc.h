// =====================================================
// rc.h - FS-iA10B PPM on pin 14
//
// PulsePosition captures the edges in a hardware timer, so the
// interrupt-free DShot frames cannot disturb the measurement.
// The FS-iA10B sends 8 channels in PPM mode, ~50 frames per second.
// =====================================================
#pragma once

#include <PulsePosition.h>

constexpr int RC_MAX_CH = 8;

PulsePositionInput ppmIn(RISING);

float    rcUs[RC_MAX_CH] = { 0 };   // channel pulse widths (us), 1-based in the GUI
int      rcCount = 0;               // channels in the last frame
uint32_t rcLastFrameMs = 0;
uint32_t rcFrames = 0;
uint32_t rcBadFrames = 0;
float    rcFps = 0;
uint32_t rcFpsFrames = 0;
uint32_t rcFpsStartMs = 0;
bool     rcEverSeen = false;

void rcInit() {
    ppmIn.begin(PIN_PPM);
    rcFpsStartMs = millis();
}

void rcService() {
    int n = ppmIn.available();
    if (n > 0) {
        bool valid = n >= 4;
        float tmp[RC_MAX_CH];
        int count = min(n, RC_MAX_CH);
        for (int i = 0; i < count; i++) {
            tmp[i] = ppmIn.read(i + 1);
            if (tmp[i] < 800 || tmp[i] > 2200) valid = false;
        }
        if (valid) {
            for (int i = 0; i < count; i++) rcUs[i] = tmp[i];
            for (int i = count; i < RC_MAX_CH; i++) rcUs[i] = 0;
            rcCount = count;
            rcLastFrameMs = millis();
            rcFrames++;
            rcFpsFrames++;
            rcEverSeen = true;
        } else {
            rcBadFrames++;
        }
    }

    uint32_t now = millis();
    if (now - rcFpsStartMs >= 1000) {
        rcFps = rcFpsFrames * 1000.0f / (now - rcFpsStartMs);
        rcFpsFrames = 0;
        rcFpsStartMs = now;
    }
}

inline bool rcOk() {
    return rcEverSeen && (millis() - rcLastFrameMs) < RC_TIMEOUT_MS;
}

inline float rcChannel(float chParam) {
    int ch = paramChannel(chParam);
    return ch <= rcCount ? rcUs[ch - 1] : 0.0f;
}

// 0..1
float rcThrottle() {
    float v = (rcChannel(P.chThr) - P.rcMin) / (P.rcMax - P.rcMin);
    return constrain(v, 0.0f, 1.0f);
}

// -1..1 with a small centre deadband
float rcStick(float chParam) {
    float mid = 0.5f * (P.rcMin + P.rcMax);
    float half = 0.5f * (P.rcMax - P.rcMin);
    float v = (rcChannel(chParam) - mid) / half;
    if (fabsf(v) < 0.02f) v = 0;
    return constrain(v, -1.0f, 1.0f);
}

inline bool rcArmSwitch() {
    return rcChannel(P.chArm) > 1700.0f;
}

// 0, 1, 2 for a three-position switch
inline int rcModeSwitch() {
    float v = rcChannel(P.chMode);
    return v < 1300 ? 0 : (v < 1700 ? 1 : 2);
}
