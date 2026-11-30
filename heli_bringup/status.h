// =====================================================
// status.h - RGB status LED and buzzer
//
// Every system state has an LED colour + blink pattern, and every
// state change / event has a beep pattern. Nothing here blocks:
// statusUpdate() is called from loop().
//
// LED pins 38/39/40 are not PWM pins, so colours are on/off mixes.
// The buzzer (pin 37) is driven by a hardware PWM square wave at
// P.buzzerHz, which works for passive and active buzzers.
// =====================================================
#pragma once

enum SysState : uint8_t {
    ST_BOOT = 0,     // white solid             - starting, self-test running
    ST_CALIBRATING,  // blue fast blink         - keep the helicopter still
    ST_FAULT,        // red slow blink          - self-test failed, arming blocked
    ST_NO_RC,        // yellow slow blink       - disarmed, no RC signal
    ST_READY,        // green double blip       - disarmed, all good
    ST_ARMED_RC,     // red solid               - armed from the transmitter
    ST_ARMED_GUI,    // magenta solid           - armed for a bench motor test
    ST_FAILSAFE,     // red fast blink + beeps  - link lost / overspeed, motors cut
    ST_COUNT
};

const char *STATE_NAMES[ST_COUNT] = {
    "BOOT", "CALIBRATING", "FAULT", "NO_RC", "READY", "ARMED_RC", "ARMED_GUI", "FAILSAFE"
};

enum LedColor : uint8_t { C_OFF = 0, C_RED = 1, C_GREEN = 2, C_YELLOW = 3, C_BLUE = 4, C_MAGENTA = 5, C_CYAN = 6, C_WHITE = 7 };

const char *COLOR_NAMES[8] = { "off", "red", "green", "yellow", "blue", "magenta", "cyan", "white" };

// 16 steps of 100 ms (1.6 s loop); bit 15 is the first step
struct LedPattern {
    LedColor color;
    uint16_t bits;
};

const LedPattern STATE_LED[ST_COUNT] = {
    { C_WHITE,   0xFFFF },  // BOOT
    { C_BLUE,    0xAAAA },  // CALIBRATING   5 Hz
    { C_RED,     0xFF00 },  // FAULT         slow
    { C_YELLOW,  0xFF00 },  // NO_RC         slow
    { C_GREEN,   0xA000 },  // READY         double blip
    { C_RED,     0xFFFF },  // ARMED_RC      solid
    { C_MAGENTA, 0xFFFF },  // ARMED_GUI     solid
    { C_RED,     0xCCCC },  // FAILSAFE      fast
};

// ---------- beep patterns: on/off pairs in ms, a zero 'on' ends the pattern
struct Beep {
    const char *name;
    uint16_t steps[12];
};

enum BeepId : uint8_t {
    BP_BOOT = 0, BP_SELFTEST_OK, BP_FAULT, BP_CAL_START, BP_CAL_DONE, BP_READY, BP_NO_RC,
    BP_ARM, BP_DISARM, BP_FAILSAFE, BP_ERROR, BP_RC_LOST, BP_RC_BACK, BP_LOG_START,
    BP_LOG_STOP, BP_CLICK, BP_COUNT
};

const Beep BEEPS[BP_COUNT] = {
    { "boot",       { 60, 60, 60, 60, 300, 0 } },               // dit dit daah
    { "selftest_ok",{ 400, 0 } },
    { "fault",      { 500, 200, 500, 200, 500, 0 } },           // three long
    { "cal_start",  { 40, 0 } },
    { "cal_done",   { 40, 80, 40, 0 } },
    { "ready",      { 80, 80, 80, 0 } },                        // two short
    { "no_rc",      { 200, 0 } },
    { "arm",        { 700, 0 } },                               // one long: motors live
    { "disarm",     { 150, 100, 60, 0 } },                      // daa-dit
    { "failsafe",   { 100, 100, 100, 100, 100, 100, 100, 0 } }, // repeats while in failsafe
    { "error",      { 250, 80, 250, 0 } },
    { "rc_lost",    { 60, 60, 60, 60, 60, 0 } },
    { "rc_back",    { 60, 0 } },
    { "log_start",  { 30, 60, 120, 0 } },
    { "log_stop",   { 120, 60, 30, 0 } },
    { "click",      { 15, 0 } },
};

// ---------- runtime state
SysState sysState = ST_BOOT;
uint32_t stateSinceMs = 0;
bool sdLogActive = false;              // set by sdcard.h, shown as a cyan blip

LedColor ledOverride = C_OFF;          // 'led <colour>' test
bool ledOverrideOn = false;
uint32_t ledOverrideUntil = 0;

int8_t previewState = -1;              // 'preview <state>': show a state's pattern
uint32_t previewUntil = 0;

const Beep *beepActive = nullptr;
uint8_t beepStep = 0;
uint32_t beepStepStart = 0;
bool buzzerIsOn = false;
uint32_t lastFailsafeBeep = 0;
uint32_t lastFaultBeep = 0;

void ledWrite(LedColor c) {
    bool inv = P.ledInvert > 0.5f;
    digitalWriteFast(PIN_LED_R, ((c & 1) != 0) != inv);
    digitalWriteFast(PIN_LED_G, ((c & 2) != 0) != inv);
    digitalWriteFast(PIN_LED_B, ((c & 4) != 0) != inv);
}

void buzzerWrite(bool on) {
    if (on == buzzerIsOn) return;
    buzzerIsOn = on;
    if (on) {
        analogWriteFrequency(PIN_BUZZER, P.buzzerHz);
        analogWrite(PIN_BUZZER, 128);
    } else {
        analogWrite(PIN_BUZZER, 0);
    }
}

void beep(BeepId id) {
    if (P.buzzerOn < 0.5f || id >= BP_COUNT) return;
    beepActive = &BEEPS[id];
    beepStep = 0;
    beepStepStart = millis();
    buzzerWrite(true);
}

bool beepByName(const char *name) {
    for (int i = 0; i < BP_COUNT; i++) {
        if (strcasecmp(BEEPS[i].name, name) == 0) {
            float wasOn = P.buzzerOn;
            P.buzzerOn = 1;                 // a requested test always sounds
            beep((BeepId)i);
            P.buzzerOn = wasOn;
            return true;
        }
    }
    return false;
}

void statusInit() {
    pinMode(PIN_LED_R, OUTPUT);
    pinMode(PIN_LED_G, OUTPUT);
    pinMode(PIN_LED_B, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    analogWriteResolution(8);
    analogWrite(PIN_BUZZER, 0);
    ledWrite(C_WHITE);
}

// Entry beep for each state
void setState(SysState s, const char *reason = "") {
    if (s == sysState) return;
    SysState old = sysState;
    sysState = s;
    stateSinceMs = millis();
    Serial.printf("E,STATE,%s,%s,%s\n", STATE_NAMES[s], STATE_NAMES[old], reason);

    switch (s) {
        case ST_CALIBRATING: beep(BP_CAL_START); break;
        case ST_FAULT:       beep(BP_FAULT); lastFaultBeep = millis(); break;
        case ST_NO_RC:       beep(old == ST_READY ? BP_RC_LOST : BP_NO_RC); break;
        case ST_READY:
            if (old == ST_ARMED_RC || old == ST_ARMED_GUI || old == ST_FAILSAFE) beep(BP_DISARM);
            else if (old == ST_NO_RC) beep(BP_RC_BACK);
            else beep(BP_READY);
            break;
        case ST_ARMED_RC:
        case ST_ARMED_GUI:   beep(BP_ARM); break;
        case ST_FAILSAFE:    beep(BP_FAILSAFE); lastFailsafeBeep = millis(); break;
        default: break;
    }
}

void statusUpdate() {
    uint32_t now = millis();

    // ---------- buzzer pattern player
    if (beepActive) {
        uint16_t dur = beepActive->steps[beepStep];
        if (now - beepStepStart >= dur) {
            beepStep++;
            beepStepStart = now;
            if (beepStep >= 12 || beepActive->steps[beepStep] == 0) {
                beepActive = nullptr;
                buzzerWrite(false);
            } else {
                buzzerWrite((beepStep & 1) == 0);     // even steps sound
            }
        }
    }

    // Repeating alarms
    if (sysState == ST_FAILSAFE && !beepActive && now - lastFailsafeBeep > 1500) {
        lastFailsafeBeep = now;
        beep(BP_FAILSAFE);
    }
    if (sysState == ST_FAULT && !beepActive && now - lastFaultBeep > 10000) {
        lastFaultBeep = now;
        beep(BP_FAULT);
    }

    // ---------- LED
    if (ledOverrideOn) {
        if ((int32_t)(now - ledOverrideUntil) >= 0) ledOverrideOn = false;
        else { ledWrite(ledOverride); return; }
    }

    SysState shown = sysState;
    if (previewState >= 0) {
        if ((int32_t)(now - previewUntil) >= 0) previewState = -1;
        else shown = (SysState)previewState;
    }

    const LedPattern &lp = STATE_LED[shown];
    uint8_t step = (now / 100) % 16;
    bool on = (lp.bits >> (15 - step)) & 1;

    // SD logging: cyan blip in the last step of each cycle
    if (sdLogActive && step == 15 && previewState < 0) {
        ledWrite(C_CYAN);
        return;
    }

    ledWrite(on ? lp.color : C_OFF);
}

// 'led red 3' : force a colour for a few seconds (wiring check)
void ledTest(LedColor c, float seconds) {
    ledOverride = c;
    ledOverrideOn = true;
    ledOverrideUntil = millis() + (uint32_t)(seconds * 1000.0f);
}

// 'preview READY' : show a state's LED pattern + its beep for 4 s
bool previewByName(const char *name) {
    for (int i = 0; i < ST_COUNT; i++) {
        if (strcasecmp(STATE_NAMES[i], name) == 0) {
            previewState = i;
            previewUntil = millis() + 4000;
            static const BeepId entry[ST_COUNT] = {
                BP_BOOT, BP_CAL_START, BP_FAULT, BP_NO_RC, BP_READY, BP_ARM, BP_ARM, BP_FAILSAFE
            };
            float wasOn = P.buzzerOn;
            P.buzzerOn = 1;
            beep(entry[i]);
            P.buzzerOn = wasOn;
            return true;
        }
    }
    return false;
}

// Blocking helper used only during boot / calibration so the LED keeps animating
void statusDelay(uint32_t ms) {
    uint32_t start = millis();
    while (millis() - start < ms) {
        statusUpdate();
        delay(1);
    }
}

// Machine-readable table for the GUI: L,state,colour,bits
void statusPrintTable() {
    for (int i = 0; i < ST_COUNT; i++) {
        Serial.printf("L,%s,%s,%04X\n", STATE_NAMES[i], COLOR_NAMES[STATE_LED[i].color], STATE_LED[i].bits);
    }
    for (int i = 0; i < BP_COUNT; i++) {
        Serial.printf("B,%s", BEEPS[i].name);
        for (int k = 0; k < 12 && BEEPS[i].steps[k]; k++) Serial.printf(",%u", BEEPS[i].steps[k]);
        Serial.println();
    }
}
