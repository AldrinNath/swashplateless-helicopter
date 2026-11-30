#include <Arduino.h>
#include <SPI.h>
#include <IntervalTimer.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// =====================================================
// AS5047P SPI CLOCK SPEED TEST
//
// Tests the encoder link at 1-10 MHz and counts every
// kind of error: parity, sensor error flag, impossible
// angle jumps and wrong register readback.
//
// DShot300 is kept only to hold the ESC armed (throttle 0)
// or spin the motor at a constant throttle, so the encoder
// can be tested with motor noise present.
// =====================================================

// =====================================================
// PIN CONFIGURATION
// =====================================================

constexpr uint8_t ESC_PIN = 9;
constexpr uint8_t AS5047_CS = 10;

// =====================================================
// DSHOT300 CONFIGURATION (same as the tested sketch)
// =====================================================

#define DSHOT_BIT_CYCLES  (F_CPU_ACTUAL / 300000UL)
#define DSHOT_ZERO_CYCLES (DSHOT_BIT_CYCLES * 3 / 8)
#define DSHOT_ONE_CYCLES  (DSHOT_BIT_CYCLES * 3 / 4)

constexpr uint32_t DSHOT_RATE_US = 1000;

// Safety limit for this test only
constexpr uint16_t MAX_TEST_THROTTLE = 800;

IntervalTimer dshotTimer;

volatile uint16_t throttleCommand = 0;

// =====================================================
// AS5047P REGISTERS
// =====================================================

constexpr uint16_t REG_ERRFL     = 0x0001;
constexpr uint16_t REG_ZPOSM     = 0x0016;
constexpr uint16_t REG_ZPOSL     = 0x0017;
constexpr uint16_t REG_SETTINGS1 = 0x0018;
constexpr uint16_t REG_SETTINGS2 = 0x0019;
constexpr uint16_t REG_DIAAGC    = 0x3FFC;
constexpr uint16_t REG_MAG       = 0x3FFD;

// Read command for ANGLECOM (0x3FFF): R bit + address + even parity
constexpr uint16_t ANGLE_CMD = 0xFFFF;

constexpr uint32_t AS5047_MAX_CLOCK_HZ = 10000000;

// =====================================================
// SPI AND SAMPLING CONFIGURATION
// =====================================================

uint32_t spiClockHz = 1000000;

SPISettings encoderSPI(1000000, MSBFIRST, SPI_MODE1);

uint32_t sampleRateHz = 10000;
uint32_t samplePeriodCycles = 0;
uint32_t nextSampleCycles = 0;

// Any motion faster than this between two samples is
// physically impossible and is counted as a glitch.
constexpr float MAX_PLAUSIBLE_RPM = 12000.0f;
int32_t jumpThresholdCounts = 0;

constexpr uint32_t RPM_WINDOW_US = 10000;
constexpr uint32_t PRINT_RATE_US = 20000;   // 50 Hz

uint32_t rpmWindowCycles = 0;

// =====================================================
// ENCODER STATE
// =====================================================

uint16_t angle = 0;
uint16_t previousAngle = 0;

int32_t angleUnwrappedCounts = 0;

bool firstReading = true;
uint8_t consecutiveRejects = 0;

float rpm = 0.0f;

int32_t rpmWindowStartCounts = 0;
uint32_t rpmWindowStartCycles = 0;

uint32_t lastFrameCycles = 0;
uint32_t previousFrameCycles = 0;

uint16_t lastErrfl = 0;

// =====================================================
// STATISTICS
// =====================================================

struct Stats {
    uint32_t frames;
    uint32_t parityErrors;
    uint32_t errorFlags;
    uint32_t jumps;
    uint32_t overruns;

    uint64_t frameCyclesSum;
    uint32_t frameCyclesMin;
    uint32_t frameCyclesMax;

    // Angle noise (Welford), only meaningful while stationary
    uint32_t noiseN;
    double noiseMean;
    double noiseM2;

    int32_t minCounts;
    int32_t maxCounts;
};

Stats stats;

// =====================================================
// TIMING AND MODE VARIABLES
// =====================================================

bool streamEnabled = false;

uint32_t lastPrint = 0;

// =====================================================
// SERIAL INPUT
// =====================================================

char inputBuffer[64];
uint8_t inputIndex = 0;

// =====================================================
// DWT CYCLE COUNTER
// =====================================================

static inline uint32_t getCycles() {
    return ARM_DWT_CYCCNT;
}

static inline void waitCycles(uint32_t cycles) {

    uint32_t start = getCycles();

    while ((uint32_t)(getCycles() - start) < cycles) {}
}

static inline float cyclesToUs(uint32_t cycles) {
    return (float)cycles / ((float)F_CPU_ACTUAL * 1.0e-6f);
}

// =====================================================
// DSHOT PACKET GENERATION
// =====================================================

uint16_t makeDShotPacket(uint16_t value) {

    uint16_t packet = value << 1;

    uint16_t checksum =
        (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;

    return (packet << 4) | checksum;
}

// =====================================================
// DSHOT300 TRANSMISSION
// =====================================================

void dshotISR() {

    uint16_t packet = makeDShotPacket(throttleCommand);

    for (int i = 15; i >= 0; i--) {

        bool bit = packet & (1U << i);

        uint32_t highTime =
            bit ? DSHOT_ONE_CYCLES : DSHOT_ZERO_CYCLES;

        digitalWriteFast(ESC_PIN, HIGH);

        waitCycles(highTime);

        digitalWriteFast(ESC_PIN, LOW);

        waitCycles(DSHOT_BIT_CYCLES - highTime);
    }
}

// =====================================================
// AS5047P FRAME HELPERS
// =====================================================

static inline uint16_t makeReadCommand(uint16_t address) {

    uint16_t command = 0x4000 | (address & 0x3FFF);

    // Even parity over the whole frame
    if (__builtin_parity(command)) {
        command |= 0x8000;
    }

    return command;
}

static inline bool parityOK(uint16_t frame) {
    return (__builtin_popcount(frame) & 1) == 0;
}

// One 16-bit SPI frame.
//
// The AS5047P is pipelined: the reply to a command arrives
// in the NEXT frame. Sending ANGLE_CMD continuously gives
// one angle per frame instead of two frames per angle.
uint16_t spiFrame(uint16_t command) {

    SPI.beginTransaction(encoderSPI);

    // Keep the DShot ISR out of the frame-time measurement.
    // The ISR is delayed by a few microseconds at most.
    __disable_irq();

    uint32_t start = getCycles();

    digitalWriteFast(AS5047_CS, LOW);
    delayNanoseconds(400);              // tL: CSn low to first SCK >= 350 ns

    uint16_t response = SPI.transfer16(command);

    delayNanoseconds(50);               // tH: last SCK to CSn high
    digitalWriteFast(AS5047_CS, HIGH);

    lastFrameCycles = getCycles() - start;

    __enable_irq();

    SPI.endTransaction();

    delayNanoseconds(400);              // tCSn: CSn high time >= 350 ns

    return response;
}

// Reads any register and re-primes the pipeline with an
// angle read, so the next spiFrame(ANGLE_CMD) returns angle.
bool readRegister(uint16_t address, uint16_t &value) {

    // Reply to this frame belongs to the previous command
    spiFrame(makeReadCommand(address));

    uint16_t response = spiFrame(ANGLE_CMD);

    value = response & 0x3FFF;

    return parityOK(response) && !(response & 0x4000);
}

// =====================================================
// CONFIGURATION
// =====================================================

void resetEncoderTracking() {

    firstReading = true;
    consecutiveRejects = 0;
}

void resetStats() {

    memset(&stats, 0, sizeof(stats));

    stats.frameCyclesMin = 0xFFFFFFFF;
    stats.minCounts = INT32_MAX;
    stats.maxCounts = INT32_MIN;
}

void setSpiClock(uint32_t hz) {

    spiClockHz = hz;

    encoderSPI = SPISettings(hz, MSBFIRST, SPI_MODE1);

    // Prime the pipeline at the new clock
    spiFrame(ANGLE_CMD);

    resetEncoderTracking();
}

void setSampleRate(uint32_t hz) {

    sampleRateHz = hz;

    samplePeriodCycles = F_CPU_ACTUAL / hz;

    jumpThresholdCounts =
        (int32_t)(MAX_PLAUSIBLE_RPM / 60.0f * 16384.0f / (float)hz) + 16;

    rpmWindowCycles =
        (uint32_t)((uint64_t)F_CPU_ACTUAL * RPM_WINDOW_US / 1000000ULL);

    nextSampleCycles = getCycles();

    resetEncoderTracking();
}

// =====================================================
// ANGLE PROCESSING
// =====================================================

void processAngleResponse(uint16_t response, uint32_t sampleCycles) {

    if (!parityOK(response)) {

        stats.parityErrors++;

        return;
    }

    if (response & 0x4000) {

        stats.errorFlags++;

        // Reading ERRFL clears the flag
        uint16_t errfl = 0;

        readRegister(REG_ERRFL, errfl);

        lastErrfl = errfl;

        return;
    }

    angle = response & 0x3FFF;

    if (firstReading) {

        previousAngle = angle;

        angleUnwrappedCounts = 0;

        rpmWindowStartCounts = 0;
        rpmWindowStartCycles = sampleCycles;

        firstReading = false;

        return;
    }

    int32_t delta =
        (int32_t)angle - (int32_t)previousAngle;

    // Correct 14-bit rollover
    if (delta > 8191) {
        delta -= 16384;
    }

    if (delta < -8192) {
        delta += 16384;
    }

    int32_t deltaMagnitude = delta < 0 ? -delta : delta;

    if (deltaMagnitude > jumpThresholdCounts) {

        stats.jumps++;

        // Drop isolated glitches. If it keeps happening,
        // accept the new angle so tracking can recover.
        if (++consecutiveRejects < 3) {
            return;
        }

        consecutiveRejects = 0;

        previousAngle = angle;

        return;
    }

    consecutiveRejects = 0;

    angleUnwrappedCounts += delta;

    previousAngle = angle;

    // Noise statistics
    stats.noiseN++;

    double x = (double)angleUnwrappedCounts;
    double d = x - stats.noiseMean;

    stats.noiseMean += d / stats.noiseN;
    stats.noiseM2 += d * (x - stats.noiseMean);

    if (angleUnwrappedCounts < stats.minCounts) {
        stats.minCounts = angleUnwrappedCounts;
    }

    if (angleUnwrappedCounts > stats.maxCounts) {
        stats.maxCounts = angleUnwrappedCounts;
    }

    // RPM over a fixed window (much less noisy than per sample)
    uint32_t windowCycles = sampleCycles - rpmWindowStartCycles;

    if (windowCycles >= rpmWindowCycles) {

        float dt = (float)windowCycles / (float)F_CPU_ACTUAL;

        rpm =
            (float)(angleUnwrappedCounts - rpmWindowStartCounts) * 60.0f /
            (16384.0f * dt);

        rpmWindowStartCounts = angleUnwrappedCounts;
        rpmWindowStartCycles = sampleCycles;
    }
}

// =====================================================
// FIXED-RATE ENCODER SAMPLING
// =====================================================

void serviceEncoder() {

    uint32_t now = getCycles();

    if ((int32_t)(now - nextSampleCycles) < 0) return;

    nextSampleCycles += samplePeriodCycles;

    // Fell behind by more than one period
    if ((int32_t)(now - nextSampleCycles) >= 0) {

        stats.overruns++;

        nextSampleCycles = now + samplePeriodCycles;
    }

    uint16_t response = spiFrame(ANGLE_CMD);

    // Pipelined: this reply is the angle requested one frame ago
    uint32_t sampleCycles = previousFrameCycles;

    previousFrameCycles = now;

    stats.frames++;
    stats.frameCyclesSum += lastFrameCycles;

    if (lastFrameCycles < stats.frameCyclesMin) {
        stats.frameCyclesMin = lastFrameCycles;
    }

    if (lastFrameCycles > stats.frameCyclesMax) {
        stats.frameCyclesMax = lastFrameCycles;
    }

    processAngleResponse(response, sampleCycles);
}

// =====================================================
// REFERENCE REGISTER CHECK
// =====================================================

// Registers that never change on their own. Reading them
// back many times catches bit errors that parity can miss.
const uint16_t REFERENCE_REGISTERS[4] = {
    REG_ZPOSM, REG_ZPOSL, REG_SETTINGS1, REG_SETTINGS2
};

bool readReferenceValues(uint16_t reference[4]) {

    for (int i = 0; i < 4; i++) {

        uint16_t a = 0;
        uint16_t b = 0;

        bool okA = readRegister(REFERENCE_REGISTERS[i], a);
        bool okB = readRegister(REFERENCE_REGISTERS[i], b);

        if (!okA || !okB || a != b) return false;

        reference[i] = a;
    }

    return true;
}

uint32_t checkReferenceValues(const uint16_t reference[4], uint32_t rounds) {

    uint32_t mismatches = 0;

    for (uint32_t r = 0; r < rounds; r++) {

        for (int i = 0; i < 4; i++) {

            uint16_t value = 0;

            bool ok = readRegister(REFERENCE_REGISTERS[i], value);

            if (!ok || value != reference[i]) {
                mismatches++;
            }
        }
    }

    return mismatches;
}

// =====================================================
// REPORTING
// =====================================================

void printTableHeader() {

    Serial.println();
    Serial.println(" Clock    | Frame us avg/max | Parity | ErrFlag | Jumps | RegsBad | Overrun |    RPM   | Noise (stationary)      | Result");
    Serial.println("----------+------------------+--------+---------+-------+---------+---------+----------+-------------------------+-------");
}

// registerMismatches < 0 means the register check was not run
void printStatsRow(int32_t registerMismatches) {

    float avgUs = 0.0f;

    if (stats.frames > 0) {
        avgUs = cyclesToUs((uint32_t)(stats.frameCyclesSum / stats.frames));
    }

    float maxUs = cyclesToUs(stats.frameCyclesMax);

    Serial.printf(
        " %4.1f MHz | %6.2f / %6.2f  | %6lu | %7lu | %5lu | ",
        spiClockHz / 1.0e6f,
        avgUs,
        maxUs,
        stats.parityErrors,
        stats.errorFlags,
        stats.jumps);

    if (registerMismatches >= 0) {
        Serial.printf("%7ld | ", registerMismatches);
    } else {
        Serial.print("      - | ");
    }

    Serial.printf("%7lu | %8.1f | ", stats.overruns, rpm);

    int32_t peakToPeak = stats.maxCounts - stats.minCounts;

    if (stats.noiseN > 1 && peakToPeak < 100) {

        float stdCounts = sqrt(stats.noiseM2 / (stats.noiseN - 1));

        Serial.printf("std %5.2f cnt, p-p %3ld  | ", stdCounts, peakToPeak);

    } else {

        Serial.print("rotor moving            | ");
    }

    bool pass =
        stats.frames > 0 &&
        stats.parityErrors == 0 &&
        stats.errorFlags == 0 &&
        stats.jumps == 0 &&
        registerMismatches <= 0;

    Serial.println(pass ? "PASS" : "FAIL");
}

void printDiagnostics() {

    uint16_t diaagc = 0;
    uint16_t mag = 0;
    uint16_t errfl = 0;
    uint16_t settings1 = 0;
    uint16_t settings2 = 0;
    uint16_t zposm = 0;
    uint16_t zposl = 0;

    bool ok = true;

    ok &= readRegister(REG_DIAAGC, diaagc);
    ok &= readRegister(REG_MAG, mag);
    ok &= readRegister(REG_ERRFL, errfl);
    ok &= readRegister(REG_SETTINGS1, settings1);
    ok &= readRegister(REG_SETTINGS2, settings2);
    ok &= readRegister(REG_ZPOSM, zposm);
    ok &= readRegister(REG_ZPOSL, zposl);

    Serial.println();
    Serial.println("========== AS5047P DIAGNOSTICS ==========");

    Serial.printf("SPI clock (requested): %.1f MHz\n", spiClockHz / 1.0e6f);

    if (!ok) {
        Serial.println("WARNING: parity/error flag on a register read");
    }

    Serial.printf("AGC: %u  (0 = field very strong, 255 = very weak; mid-range is ideal)\n",
                  diaagc & 0xFF);

    Serial.printf("LF  (offset loops ready): %s\n", (diaagc & (1 << 8)) ? "yes" : "NO");
    Serial.printf("COF (CORDIC overflow):    %s\n", (diaagc & (1 << 9)) ? "YES" : "no");
    Serial.printf("MAGH (field too strong):  %s\n", (diaagc & (1 << 10)) ? "YES" : "no");
    Serial.printf("MAGL (field too weak):    %s\n", (diaagc & (1 << 11)) ? "YES" : "no");

    Serial.printf("CORDIC magnitude: %u\n", mag);

    Serial.printf("ERRFL: 0x%04X (FRERR=%u INVCOMM=%u PARERR=%u)\n",
                  errfl,
                  errfl & 1,
                  (errfl >> 1) & 1,
                  (errfl >> 2) & 1);

    Serial.printf("SETTINGS1: 0x%04X  SETTINGS2: 0x%04X\n", settings1, settings2);
    Serial.printf("ZPOSM: 0x%04X  ZPOSL: 0x%04X\n", zposm, zposl);

    Serial.println("=========================================");

    resetEncoderTracking();
}

void printStatus() {

    Serial.println();
    Serial.println("========== STATUS ==========");

    Serial.printf("SPI clock (requested): %.1f MHz\n", spiClockHz / 1.0e6f);
    Serial.printf("Sample rate: %lu Hz\n", sampleRateHz);
    Serial.printf("Jump threshold: %ld counts/sample\n", jumpThresholdCounts);
    Serial.printf("Throttle command: %u\n", (uint16_t)throttleCommand);
    Serial.printf("Angle: %.3f deg  RPM: %.1f\n", angle * 360.0f / 16384.0f, rpm);
    Serial.printf("Last ERRFL: 0x%04X\n", lastErrfl);

    Serial.println("============================");
}

void printHelp() {

    Serial.println();
    Serial.println("COMMANDS:");
    Serial.println("diag         - Magnet / sensor diagnostics");
    Serial.println("sweep 3      - Test 1,2,4,6,8,10 MHz for N seconds each");
    Serial.println("field 5      - Watch magnet field + angle jumps for N seconds");
    Serial.println("clock 8      - Set SPI clock in MHz (0.5 - 10)");
    Serial.println("rate 10000   - Encoder sample rate in Hz (1000 - 20000)");
    Serial.println("stats        - Print error stats since last 'stats', then reset");
    Serial.println("stream on    - 50 Hz telemetry (Serial Plotter format)");
    Serial.println("stream off   - Stop telemetry");
    Serial.printf ("motor 200    - Constant throttle (48 - %u), for EMI test\n", MAX_TEST_THROTTLE);
    Serial.println("stop         - Motor off");
    Serial.println("status       - Show settings");
    Serial.println("help         - Show commands");
    Serial.println("Any key during a sweep aborts it and stops the motor.");
    Serial.println();
}

// =====================================================
// CLOCK SWEEP
// =====================================================

const uint32_t SWEEP_CLOCKS_HZ[] = {
    1000000, 2000000, 4000000, 6000000, 8000000, 10000000
};

bool abortRequested() {

    if (!Serial.available()) return false;

    throttleCommand = 0;

    while (Serial.available()) {
        Serial.read();
    }

    return true;
}

void runSweep(float seconds) {

    uint32_t originalClock = spiClockHz;

    uint32_t durationMs = (uint32_t)(seconds * 1000.0f);

    // Reference values are read at the slow, known-good clock
    setSpiClock(1000000);

    uint16_t reference[4];

    if (!readReferenceValues(reference)) {

        Serial.println("Could not read reference registers reliably at 1 MHz.");
        Serial.println("Fix wiring at 1 MHz before testing faster clocks.");

        setSpiClock(originalClock);

        return;
    }

    Serial.printf("\nSweep: %.1f s per clock, %lu Hz sample rate, throttle %u\n",
                  seconds, sampleRateHz, (uint16_t)throttleCommand);

    printTableHeader();

    for (uint32_t hz : SWEEP_CLOCKS_HZ) {

        setSpiClock(hz);

        // 500 rounds x 4 registers = 2000 readbacks
        int32_t registerMismatches =
            (int32_t)checkReferenceValues(reference, 500);

        resetStats();
        resetEncoderTracking();

        nextSampleCycles = getCycles();

        uint32_t start = millis();

        while ((uint32_t)(millis() - start) < durationMs) {

            serviceEncoder();

            if (abortRequested()) {

                Serial.println("\nSweep ABORTED - motor stopped");

                setSpiClock(originalClock);

                return;
            }
        }

        printStatsRow(registerMismatches);
    }

    Serial.println();

    setSpiClock(originalClock);

    resetStats();
}

// =====================================================
// MAGNETIC FIELD MONITOR
// =====================================================

// Watches the field strength (MAG, AGC) and the angle together for
// N seconds. If the motor's own field reaches the sensor, MAG and AGC
// swing when the motor carries current, and jumps appear with them.
void runFieldMonitor(float seconds) {

    uint32_t durationMs = (uint32_t)(seconds * 1000.0f);

    uint32_t magMin = 0xFFFF;
    uint32_t magMax = 0;
    uint64_t magSum = 0;
    uint32_t magN = 0;

    uint32_t agcMin = 255;
    uint32_t agcMax = 0;

    uint32_t cofCount = 0;
    uint32_t maghCount = 0;
    uint32_t maglCount = 0;
    uint32_t registerErrors = 0;

    resetStats();
    resetEncoderTracking();

    nextSampleCycles = getCycles();

    uint32_t tick = 0;
    uint32_t start = millis();

    while ((uint32_t)(millis() - start) < durationMs) {

        uint32_t framesBefore = stats.frames;

        serviceEncoder();

        // Every 10th angle sample, also read the field registers
        if (stats.frames != framesBefore && (++tick % 10) == 0) {

            uint16_t mag = 0;
            uint16_t diaagc = 0;

            bool ok = readRegister(REG_MAG, mag);
            ok &= readRegister(REG_DIAAGC, diaagc);

            if (!ok) {

                registerErrors++;

            } else {

                uint32_t agc = diaagc & 0xFF;

                if (mag < magMin) magMin = mag;
                if (mag > magMax) magMax = mag;

                magSum += mag;
                magN++;

                if (agc < agcMin) agcMin = agc;
                if (agc > agcMax) agcMax = agc;

                if (diaagc & (1 << 9)) cofCount++;
                if (diaagc & (1 << 10)) maghCount++;
                if (diaagc & (1 << 11)) maglCount++;
            }
        }

        if (abortRequested()) {

            Serial.println("\nField monitor ABORTED - motor stopped");

            return;
        }
    }

    Serial.println();
    Serial.printf("========== FIELD MONITOR (%.1f s, throttle %u) ==========\n",
                  seconds, (uint16_t)throttleCommand);

    if (magN == 0) {

        Serial.println("No valid field readings");

        return;
    }

    float magMean = (float)magSum / magN;
    float magSpread = 100.0f * (float)(magMax - magMin) / magMean;

    Serial.printf("MAG: min %lu   mean %.0f   max %lu   (spread %.1f%%)\n",
                  magMin, magMean, magMax, magSpread);

    Serial.printf("AGC: min %lu   max %lu   (swing %lu)\n",
                  agcMin, agcMax, agcMax - agcMin);

    Serial.printf("Flags in %lu reads: COF %lu   MAGH %lu   MAGL %lu   read errors %lu\n",
                  magN, cofCount, maghCount, maglCount, registerErrors);

    Serial.printf("Angle: %lu frames   parity %lu   error flag %lu   jumps %lu   RPM %.1f\n",
                  stats.frames, stats.parityErrors, stats.errorFlags, stats.jumps, rpm);

    if (magSpread > 5.0f || agcMax - agcMin > 10 || cofCount > 0) {
        Serial.println("Verdict: field at the sensor is DISTURBED");
    } else {
        Serial.println("Verdict: field at the sensor is steady");
    }

    Serial.println("==================================================");

    resetStats();
}

// =====================================================
// SERIAL COMMAND PROCESSOR
// =====================================================

void processCommand(char *cmd) {

    char *command = strtok(cmd, " ");
    char *argument = strtok(NULL, " ");

    if (command == NULL) return;

    if (strcmp(command, "diag") == 0) {

        printDiagnostics();
    }

    else if (strcmp(command, "sweep") == 0) {

        float seconds = argument != NULL ? atof(argument) : 3.0f;

        if (seconds < 0.5f || seconds > 30.0f) {
            Serial.println("Sweep time must be 0.5 - 30 s");
            return;
        }

        runSweep(seconds);
    }

    else if (strcmp(command, "field") == 0) {

        float seconds = argument != NULL ? atof(argument) : 5.0f;

        if (seconds < 0.5f || seconds > 30.0f) {
            Serial.println("Field time must be 0.5 - 30 s");
            return;
        }

        runFieldMonitor(seconds);
    }

    else if (strcmp(command, "clock") == 0 && argument != NULL) {

        float mhz = atof(argument);
        uint32_t hz = (uint32_t)(mhz * 1.0e6f);

        if (hz < 500000 || hz > AS5047_MAX_CLOCK_HZ) {
            Serial.println("Clock must be 0.5 - 10 MHz");
            return;
        }

        setSpiClock(hz);
        resetStats();

        Serial.printf("SPI clock set to %.1f MHz (stats reset)\n", mhz);
    }

    else if (strcmp(command, "rate") == 0 && argument != NULL) {

        uint32_t hz = (uint32_t)atol(argument);

        if (hz < 1000 || hz > 20000) {
            Serial.println("Rate must be 1000 - 20000 Hz");
            return;
        }

        setSampleRate(hz);
        resetStats();

        Serial.printf("Sample rate set to %lu Hz (stats reset)\n", hz);
    }

    else if (strcmp(command, "stats") == 0) {

        printTableHeader();
        printStatsRow(-1);

        if (lastErrfl != 0) {
            Serial.printf("Last ERRFL: 0x%04X\n", lastErrfl);
        }

        resetStats();
    }

    else if (strcmp(command, "stream") == 0 && argument != NULL) {

        if (strcmp(argument, "on") == 0) {

            streamEnabled = true;

            Serial.println("Stream enabled");
        }

        else if (strcmp(argument, "off") == 0) {

            streamEnabled = false;

            Serial.println("Stream disabled");
        }
    }

    else if (strcmp(command, "motor") == 0 && argument != NULL) {

        int value = atoi(argument);

        if (value == 0) {

            throttleCommand = 0;

            Serial.println("Motor STOPPED");
        }

        else if (value >= 48 && value <= MAX_TEST_THROTTLE) {

            throttleCommand = (uint16_t)value;

            Serial.printf("Throttle set to %d\n", value);
        }

        else {

            Serial.printf("Throttle must be 0 or 48 - %u\n", MAX_TEST_THROTTLE);
        }
    }

    else if (strcmp(command, "stop") == 0) {

        throttleCommand = 0;

        Serial.println("Motor STOPPED");
    }

    else if (strcmp(command, "status") == 0) {

        printStatus();
    }

    else if (strcmp(command, "help") == 0) {

        printHelp();
    }

    else {

        Serial.println("Unknown command. Type help.");
    }
}

// =====================================================
// SERIAL INPUT
// =====================================================

void readSerialCommands() {

    while (Serial.available()) {

        char c = Serial.read();

        if (c == '\n' || c == '\r') {

            if (inputIndex > 0) {

                inputBuffer[inputIndex] = '\0';

                processCommand(inputBuffer);

                inputIndex = 0;
            }
        }

        else if (inputIndex < sizeof(inputBuffer) - 1) {

            inputBuffer[inputIndex++] = c;
        }
    }
}

// =====================================================
// SETUP
// =====================================================

void setup() {

    // Enable ARM DWT cycle counter
    ARM_DEMCR |= ARM_DEMCR_TRCENA;
    ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA;

    pinMode(ESC_PIN, OUTPUT);
    digitalWriteFast(ESC_PIN, LOW);

    pinMode(AS5047_CS, OUTPUT);
    digitalWriteFast(AS5047_CS, HIGH);

    SPI.begin();

    Serial.begin(115200);

    // Send zero throttle during ESC initialization
    throttleCommand = 0;

    dshotTimer.begin(dshotISR, DSHOT_RATE_US);

    delay(3000);

    Serial.println("Teensy 4.1 AS5047P SPI speed test");

    setSampleRate(10000);
    setSpiClock(1000000);

    resetStats();

    printHelp();
    printDiagnostics();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

    readSerialCommands();

    serviceEncoder();

    uint32_t now = micros();

    if (streamEnabled &&
        (uint32_t)(now - lastPrint) >= PRINT_RATE_US) {

        lastPrint = now;

        Serial.print("Angle:");
        Serial.print(angle * 360.0f / 16384.0f, 3);

        Serial.print("\tRPM:");
        Serial.print(rpm, 1);

        Serial.print("\tParityErr:");
        Serial.print(stats.parityErrors);

        Serial.print("\tErrFlag:");
        Serial.print(stats.errorFlags);

        Serial.print("\tJumps:");
        Serial.println(stats.jumps);
    }
}
