// =====================================================
// motors.h - timer ISR (param dshotHz): AS5047P read + DShot300 to both ESCs
//
// dshotMode 0: main frame then tail frame (proven, ~107 us per tick)
// dshotMode 1: both frames in one 53 us window (pins 8 and 9 together)
// The main throttle is ramped in the ISR; the overspeed cut is here too.
// =====================================================
#pragma once

#include <SPI.h>

// Bit timing in CPU cycles, computed once in motorsInit()
uint32_t dshotBit = 2000, dshotZero = 750, dshotOne = 1500;

// Frame rate actually running (param dshotHz)
volatile uint32_t controlHz = 2000;

IntervalTimer controlTimer;
SPISettings encoderSPI(8000000, MSBFIRST, SPI_MODE1);

// ---------- commands from loop()
volatile bool  mainEnabled = false;
volatile float mainTarget = 0.0f;         // DShot units, ramped in the ISR
volatile bool  mainDirect = false;        // governor running: no ramp (it ramps the RPM itself)
volatile bool  tailEnabled = false;
volatile uint16_t tailTarget = 0;

// Cyclic (set by cyclic.h). Amplitudes in DShot units.
volatile bool  cycEnabled = false;
volatile float cycAmpR = 0.0f;            // roll command
volatile float cycAmpP = 0.0f;            // pitch command
volatile float cycPhaseRad = 0.0f;        // rotor angle of maximum +roll moment
volatile float cycPitchShift = PI / 2;    // +-90 deg: pitch axis relative to roll
volatile bool  cycOvActive = false;       // phase sweep override
volatile float cycOvAmp = 0.0f;
volatile float cycOvPhase = 0.0f;
volatile bool  cycApplied = false;        // cyclic actually added in the last tick

// DShot special commands (1..47) e.g. beacon beeps; sent instead of throttle
volatile uint16_t escCmdValue[2] = { 0, 0 };
volatile uint16_t escCmdFrames[2] = { 0, 0 };

// ---------- outputs
volatile float    mainBase = 0.0f;
volatile uint16_t mainCmdOut = 0;
volatile uint16_t tailCmdOut = 0;
volatile bool     overspeedTrip = false;
volatile uint32_t isrMaxCycles = 0;
volatile uint32_t isrCount = 0;

// ---------- encoder state
volatile float    rpmFiltered = 0.0f;     // signed, raw encoder direction
volatile float    rpmFast = 0.0f;         // same, lighter filtering
volatile uint16_t encAngle = 0;           // 0..16383
volatile bool     encoderLost = true;
volatile uint32_t encReads = 0;
volatile uint32_t encErrors = 0;
volatile uint32_t encJumps = 0;

volatile bool     encDiagRequest = false;
volatile bool     encDiagReady = false;
volatile uint16_t encDiagAgc = 0;         // raw DIAAGC register
volatile uint16_t encDiagMag = 0;
volatile bool     encDiagOk = false;

uint16_t encPrevAngle = 0;
uint32_t encPrevCycles = 0;
uint32_t encLastGoodCycles = 0;
uint32_t encPrevFrameCycles = 0;
bool     encFirst = true;
uint8_t  encRejects = 0;

static inline uint32_t cycles() { return ARM_DWT_CYCCNT; }

// ---------- DShot
uint16_t dshotPacket(uint16_t value) {
    uint16_t packet = value << 1;                   // telemetry bit 0
    uint16_t csum = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
    return (packet << 4) | csum;
}

// dshotMode 1: both frames in one pass; every edge is timed from the start of its bit
void dshotSendPair(uint16_t mainValue, uint16_t tailValue) {
    uint16_t pm = dshotPacket(mainValue);
    uint16_t pt = dshotPacket(tailValue);

    __disable_irq();

    for (int i = 15; i >= 0; i--) {
        bool bm = pm & (1U << i);
        bool bt = pt & (1U << i);

        uint32_t t0 = cycles();

        digitalWriteFast(PIN_ESC_MAIN, HIGH);
        digitalWriteFast(PIN_ESC_TAIL, HIGH);

        while ((uint32_t)(cycles() - t0) < dshotZero) {}

        if (!bm) digitalWriteFast(PIN_ESC_MAIN, LOW);
        if (!bt) digitalWriteFast(PIN_ESC_TAIL, LOW);

        while ((uint32_t)(cycles() - t0) < dshotOne) {}

        digitalWriteFast(PIN_ESC_MAIN, LOW);
        digitalWriteFast(PIN_ESC_TAIL, LOW);

        while ((uint32_t)(cycles() - t0) < dshotBit) {}
    }

    __enable_irq();
}

// dshotMode 0 (default): one pin at a time - same code as dshot_pin_test,
// which is proven on these ESCs
template <uint8_t PIN>
void dshotSendSingle(uint16_t value) {
    uint16_t p = dshotPacket(value);

    __disable_irq();

    for (int i = 15; i >= 0; i--) {
        uint32_t high = (p & (1U << i)) ? dshotOne : dshotZero;
        uint32_t t0 = cycles();
        digitalWriteFast(PIN, HIGH);
        while ((uint32_t)(cycles() - t0) < high) {}
        digitalWriteFast(PIN, LOW);
        while ((uint32_t)(cycles() - t0) < dshotBit) {}
    }

    __enable_irq();
}

// ---------- AS5047P
static inline bool encParityOK(uint16_t frame) {
    return (__builtin_popcount(frame) & 1) == 0;
}

static inline uint16_t encReadCommand(uint16_t address) {
    uint16_t command = 0x4000 | (address & 0x3FFF);
    if (__builtin_parity(command)) command |= 0x8000;
    return command;
}

// Pipelined: the reply to a command arrives in the next frame
uint16_t encFrame(uint16_t command) {
    SPI.beginTransaction(encoderSPI);
    digitalWriteFast(PIN_ENC_CS, LOW);
    delayNanoseconds(400);
    uint16_t response = SPI.transfer16(command);
    delayNanoseconds(50);
    digitalWriteFast(PIN_ENC_CS, HIGH);
    SPI.endTransaction();
    delayNanoseconds(400);
    return response;
}

bool encDecode(uint16_t response, uint16_t &a) {
    encReads++;
    if (!encParityOK(response)) {
        encErrors++;
        return false;
    }
    if (response & 0x4000) {
        encErrors++;
        encFrame(ENC_ERRFL_CMD);            // clear the error flag
        encFrame(ENC_ANGLE_CMD);
        return false;
    }
    a = response & 0x3FFF;
    return true;
}

void encTrack(uint16_t a, uint32_t sampleCycles) {
    if (encFirst) {
        encPrevAngle = a;
        encPrevCycles = sampleCycles;
        encLastGoodCycles = sampleCycles;
        encFirst = false;
        return;
    }

    int32_t delta = (int32_t)a - (int32_t)encPrevAngle;
    if (delta > 8191) delta -= 16384;
    if (delta < -8192) delta += 16384;

    uint32_t dt = sampleCycles - encPrevCycles;
    if (dt == 0) return;

    float maxCountsPerCycle = ENC_MAX_PLAUSIBLE_RPM / 60.0f * 16384.0f / (float)F_CPU_ACTUAL;
    int32_t limit = (int32_t)(maxCountsPerCycle * (float)dt) + 16;
    int32_t mag = delta < 0 ? -delta : delta;

    if (mag > limit) {
        encJumps++;
        if (++encRejects < 3) return;       // drop isolated glitches
        encRejects = 0;
        encPrevAngle = a;
        encPrevCycles = sampleCycles;
        encLastGoodCycles = sampleCycles;
        return;
    }

    encRejects = 0;

    float rpm = (float)delta / (float)dt * (float)F_CPU_ACTUAL * 60.0f / 16384.0f;
    rpmFiltered += 0.01f * (rpm - rpmFiltered);
    rpmFast += 0.1f * (rpm - rpmFast);         // ~10x faster: used for dRPM/dt (yaw spin-up feed-forward)

    encPrevAngle = a;
    encPrevCycles = sampleCycles;
    encLastGoodCycles = sampleCycles;
    encAngle = a;
}

// ---------- ISR
void controlISR() {
    uint32_t start = cycles();

    // Optional diagnostics read (AGC + magnitude), ~10 us, on request
    if (encDiagRequest) {
        encFrame(encReadCommand(ENC_REG_DIAAGC));               // reply: old angle
        uint16_t r1 = encFrame(encReadCommand(ENC_REG_MAG));    // reply: DIAAGC
        uint16_t r2 = encFrame(ENC_ANGLE_CMD);                  // reply: MAG
        encDiagOk = encParityOK(r1) && encParityOK(r2) && !(r1 & 0x4000) && !(r2 & 0x4000);
        encDiagAgc = r1 & 0x3FFF;
        encDiagMag = r2 & 0x3FFF;
        encDiagRequest = false;
        encDiagReady = true;
        encPrevFrameCycles = cycles();
    }

    // 1. Encoder (reply = angle latched at the previous frame)
    uint32_t sampleCycles = encPrevFrameCycles;
    uint16_t a = 0;
    bool valid = encDecode(encFrame(ENC_ANGLE_CMD), a);
    if (!valid) {
        valid = encDecode(encFrame(ENC_ANGLE_CMD), a);
        sampleCycles = start;
    }
    encPrevFrameCycles = cycles();
    if (valid) encTrack(a, sampleCycles);

    float sinceGood = (float)(cycles() - encLastGoodCycles) / (float)F_CPU_ACTUAL;
    encoderLost = encFirst || sinceGood > ENCODER_TIMEOUT_S;
    if (encoderLost) { rpmFiltered *= 0.999f; rpmFast *= 0.999f; }

    // 2. Overspeed cut
    if (mainEnabled && fabsf(rpmFiltered) > P.rpmLimit) {
        mainEnabled = false;
        overspeedTrip = true;
    }

    // 3. Main ramp
    float target = mainEnabled ? mainTarget : 0.0f;
    float stepV = P.rampPerS / (float)controlHz;
    float base = mainBase;
    if (mainDirect && mainEnabled) base = target;
    else if (base < target) base = fminf(base + stepV, target);
    else base = fmaxf(base - stepV, target);
    mainBase = base;

    uint16_t mainOut = 0;
    bool cycNow = false;
    if (mainEnabled && base >= (float)DSHOT_MIN) {
        float v = fminf(base, P.mainMax);

        // Cyclic: 1/rev torque modulation at the predicted rotor angle.
        //   v += R*cos(theta - phase) + P*cos(theta - phase - pitchShift)
        // (sweep: v += amp*cos(theta - sweepPhase))
        if (cycEnabled && !encoderLost && fabsf(rpmFiltered) > P.cycOffRpm - 150.0f) {
            float omega = rpmFiltered / 60.0f * 16384.0f / (float)F_CPU_ACTUAL;     // counts per cycle
            float theta = ((float)encAngle + omega * (float)(cycles() - encLastGoodCycles)) *
                          (2.0f * PI / 16384.0f);
            if (cycOvActive) {
                v += cycOvAmp * cosf(theta - cycOvPhase);
            } else {
                v += cycAmpR * cosf(theta - cycPhaseRad) + cycAmpP * cosf(theta - cycPhaseRad - cycPitchShift);
            }
            cycNow = true;
        }
        // cyclic peaks may go above mainMax, never below the ESC minimum
        mainOut = (uint16_t)constrain(v + 0.5f, (float)DSHOT_MIN, (float)DSHOT_MAX);
    }
    cycApplied = cycNow;

    uint16_t tailOut = 0;
    if (tailEnabled && tailTarget >= DSHOT_MIN) {
        tailOut = (uint16_t)constrain((float)tailTarget, (float)DSHOT_MIN, fminf(P.tailMax, (float)DSHOT_MAX));
    }

    // 4. Special commands only while that motor is stopped
    if (escCmdFrames[0] && mainOut == 0) { mainOut = escCmdValue[0]; escCmdFrames[0]--; }
    if (escCmdFrames[1] && tailOut == 0) { tailOut = escCmdValue[1]; escCmdFrames[1]--; }

    mainCmdOut = mainOut;
    tailCmdOut = tailOut;

    if (P.dshotMode > 0.5f) {
        dshotSendPair(mainOut, tailOut);
    } else {
        dshotSendSingle<PIN_ESC_MAIN>(mainOut);
        dshotSendSingle<PIN_ESC_TAIL>(tailOut);
    }

    uint32_t used = cycles() - start;
    if (used > isrMaxCycles) isrMaxCycles = used;
    isrCount++;
}

void motorsInit() {
    pinMode(PIN_ESC_MAIN, OUTPUT);
    pinMode(PIN_ESC_TAIL, OUTPUT);
    digitalWriteFast(PIN_ESC_MAIN, LOW);
    digitalWriteFast(PIN_ESC_TAIL, LOW);

    pinMode(PIN_ENC_CS, OUTPUT);
    digitalWriteFast(PIN_ENC_CS, HIGH);
    SPI.begin();
    encFrame(ENC_ANGLE_CMD);                // prime the pipeline

    dshotBit = F_CPU_ACTUAL / 300000UL;
    dshotZero = dshotBit * 3 / 8;
    dshotOne = dshotBit * 3 / 4;

    // Starts at once: ESCs need zero-throttle frames to arm
    controlHz = (uint32_t)P.dshotHz;
    controlTimer.begin(controlISR, 1000000UL / controlHz);
    controlTimer.priority(32);
}

// 'set dshotHz': takes effect from the next tick
void motorsSetRate(float hz) {
    controlHz = (uint32_t)hz;
    controlTimer.update(1000000UL / controlHz);
}

void motorsStop() {
    cycEnabled = false;
    cycOvActive = false;
    mainEnabled = false;
    tailEnabled = false;
    mainTarget = 0.0f;
    tailTarget = 0;
}

// Encoder RPM with the configured sign (positive = your chosen direction)
inline float mainRpm() { return rpmFiltered * (P.encDir < 0 ? -1.0f : 1.0f); }

// Blocking request for AGC / magnitude (loop context only)
bool encReadDiag(uint16_t &agcReg, uint16_t &mag) {
    encDiagReady = false;
    encDiagRequest = true;
    uint32_t t = millis();
    while (!encDiagReady) {
        if (millis() - t > 50) return false;
    }
    agcReg = encDiagAgc;
    mag = encDiagMag;
    return encDiagOk;
}

// 'escbeep main 1' : DShot beacon 1..5 (only while that motor is stopped)
void escBeacon(int motor, uint16_t cmd) {
    escCmdValue[motor] = cmd;
    escCmdFrames[motor] = 10;
}
