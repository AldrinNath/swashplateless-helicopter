#include <Arduino.h>
#include <SPI.h>
#include <IntervalTimer.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// =====================================================
// DSHOT300 4 kHz FAST-LOOP TEST
//
// One timer ISR at 4 kHz does everything, in this order:
//   1. read AS5047P angle (8 MHz SPI, pipelined, ~2.8 us)
//   2. update angle / speed estimate
//   3. compute throttle (constant, time-sine or once-per-rev)
//   4. send the DShot300 frame (~53 us, interrupts off)
//
// 'measure' reports timing, speed steadiness and the
// once-per-rev throttle and speed ripple (amplitude + phase).
// =====================================================

// =====================================================
// PIN CONFIGURATION
// =====================================================

constexpr uint8_t ESC_PIN = 9;
constexpr uint8_t AS5047_CS = 10;

// =====================================================
// DSHOT300 CONFIGURATION
// =====================================================

#define DSHOT_BIT_CYCLES  (F_CPU_ACTUAL / 300000UL)
#define DSHOT_ZERO_CYCLES (DSHOT_BIT_CYCLES * 3 / 8)
#define DSHOT_ONE_CYCLES  (DSHOT_BIT_CYCLES * 3 / 4)

// Safety limit for this test only
constexpr uint16_t MAX_TEST_THROTTLE = 800;

// Base throttle slew rate (DShot units per second)
constexpr float THROTTLE_RAMP_PER_S = 400.0f;

// =====================================================
// AS5047P CONFIGURATION
// =====================================================

SPISettings encoderSPI(8000000, MSBFIRST, SPI_MODE1);

// Read command for ANGLECOM (0x3FFF): R bit + address + even parity
constexpr uint16_t ANGLE_CMD = 0xFFFF;

constexpr uint16_t REG_ERRFL = 0x0001;

// Motion faster than this between two samples is a glitch
constexpr float MAX_PLAUSIBLE_RPM = 12000.0f;

constexpr float COUNTS_TO_RAD = 2.0f * PI / 16384.0f;

// =====================================================
// LOOP CONFIGURATION
// =====================================================

IntervalTimer controlTimer;

volatile uint32_t loopRateHz = 4000;

constexpr uint32_t PRINT_RATE_US = 20000;   // 50 Hz

// =====================================================
// THROTTLE PARAMETERS (written by main, read by ISR)
// =====================================================

enum Mode : uint8_t {
    MODE_CONST,
    MODE_SINE,
    MODE_REV
};

volatile Mode mode = MODE_CONST;

volatile bool motorEnabled = false;

volatile float targetThrottle = 300.0f;
volatile float amplitude = 0.0f;
volatile float sineFrequency = 5.0f;
volatile float phaseRad = 0.0f;
volatile float leadUs = 0.0f;

// =====================================================
// ISR STATE
// =====================================================

float baseThrottle = 0.0f;
float sinePhase = 0.0f;

volatile uint16_t throttleCommand = 0;

uint32_t previousFrameCycles = 0;
uint32_t lastIsrStartCycles = 0;

// Encoder tracking
volatile uint16_t angle = 0;

uint16_t previousAngle = 0;
uint32_t previousSampleCycles = 0;

bool firstReading = true;
uint8_t consecutiveRejects = 0;

float lastGoodAngleCounts = 0.0f;
uint32_t lastGoodCycles = 0;

float omegaCountsPerCycle = 0.0f;

float speedRpm = 0.0f;
float thetaMidRad = 0.0f;

volatile float rpmFiltered = 0.0f;

// =====================================================
// MEASUREMENT ACCUMULATORS
// =====================================================

struct Measurement {
    uint32_t isrN;
    uint64_t isrCyclesSum;
    uint32_t isrCyclesMax;
    uint32_t periodCyclesMin;
    uint32_t periodCyclesMax;

    uint32_t encoderErrors;
    uint32_t jumps;

    // Throttle, every ISR
    uint32_t throttleN;
    double throttleSum;
    double throttleCos;
    double throttleSin;
    double throttleCosSum;
    double throttleSinSum;

    // Speed, every valid encoder sample
    uint32_t speedN;
    double speedSum;
    double speedSum2;
    double speedCos;
    double speedSin;
    double speedCosSum;
    double speedSinSum;
};

volatile bool measuring = false;

Measurement meas;

// 1/rev speed ripple measured with amp = 0 (motor/magnet signature).
// Subtracted from rev-mode results so only the modulation response remains.
bool baselineValid = false;
float baselineA = 0.0f;
float baselineB = 0.0f;
float baselineRpm = 0.0f;

// =====================================================
// MAIN LOOP STATE
// =====================================================

bool streamEnabled = false;

uint32_t lastPrint = 0;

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

static inline float cyclesToUs(float cycles) {
    return cycles / ((float)F_CPU_ACTUAL * 1.0e-6f);
}

// =====================================================
// DSHOT300 TRANSMISSION
// =====================================================

uint16_t makeDShotPacket(uint16_t value) {

    uint16_t packet = value << 1;

    uint16_t checksum =
        (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;

    return (packet << 4) | checksum;
}

void sendDShotFrame(uint16_t value) {

    uint16_t packet = makeDShotPacket(value);

    // A higher-priority interrupt (USB) stretching one bit
    // corrupts the frame and the ESC drops it.
    __disable_irq();

    for (int i = 15; i >= 0; i--) {

        bool bit = packet & (1U << i);

        uint32_t highTime =
            bit ? DSHOT_ONE_CYCLES : DSHOT_ZERO_CYCLES;

        digitalWriteFast(ESC_PIN, HIGH);

        waitCycles(highTime);

        digitalWriteFast(ESC_PIN, LOW);

        waitCycles(DSHOT_BIT_CYCLES - highTime);
    }

    __enable_irq();
}

// =====================================================
// AS5047P SPI
// =====================================================

static inline bool parityOK(uint16_t frame) {
    return (__builtin_popcount(frame) & 1) == 0;
}

static inline uint16_t makeReadCommand(uint16_t address) {

    uint16_t command = 0x4000 | (address & 0x3FFF);

    if (__builtin_parity(command)) {
        command |= 0x8000;
    }

    return command;
}

// Pipelined: the reply to a command arrives in the next frame
uint16_t spiFrame(uint16_t command) {

    SPI.beginTransaction(encoderSPI);

    digitalWriteFast(AS5047_CS, LOW);
    delayNanoseconds(400);              // tL >= 350 ns

    uint16_t response = SPI.transfer16(command);

    delayNanoseconds(50);               // tH
    digitalWriteFast(AS5047_CS, HIGH);

    SPI.endTransaction();

    delayNanoseconds(400);              // tCSn >= 350 ns

    return response;
}

// Reads a register and re-primes the pipeline with an angle read
uint16_t readRegister(uint16_t address) {

    spiFrame(makeReadCommand(address));

    return spiFrame(ANGLE_CMD) & 0x3FFF;
}

// =====================================================
// ENCODER UPDATE (ISR)
// =====================================================

// Returns true when a new valid speed sample is available
bool updateEncoder(uint16_t response, uint32_t sampleCycles) {

    if (!parityOK(response)) {

        meas.encoderErrors++;

        return false;
    }

    if (response & 0x4000) {

        meas.encoderErrors++;

        // Reading ERRFL clears the error flag
        readRegister(REG_ERRFL);

        return false;
    }

    uint16_t a = response & 0x3FFF;

    angle = a;

    if (firstReading) {

        previousAngle = a;
        previousSampleCycles = sampleCycles;

        lastGoodAngleCounts = a;
        lastGoodCycles = sampleCycles;

        omegaCountsPerCycle = 0.0f;

        firstReading = false;

        return false;
    }

    int32_t delta =
        (int32_t)a - (int32_t)previousAngle;

    // Correct 14-bit rollover
    if (delta > 8191) {
        delta -= 16384;
    }

    if (delta < -8192) {
        delta += 16384;
    }

    uint32_t dt = sampleCycles - previousSampleCycles;

    if (dt == 0) return false;

    // Largest physically possible move for this dt
    float maxCountsPerCycle =
        MAX_PLAUSIBLE_RPM / 60.0f * 16384.0f / (float)F_CPU_ACTUAL;

    int32_t jumpThreshold =
        (int32_t)(maxCountsPerCycle * (float)dt) + 16;

    int32_t deltaMagnitude = delta < 0 ? -delta : delta;

    if (deltaMagnitude > jumpThreshold) {

        meas.jumps++;

        // Drop isolated glitches, resync if it keeps happening
        if (++consecutiveRejects < 3) {
            return false;
        }

        consecutiveRejects = 0;

        previousAngle = a;
        previousSampleCycles = sampleCycles;

        lastGoodAngleCounts = a;
        lastGoodCycles = sampleCycles;

        return false;
    }

    consecutiveRejects = 0;

    omegaCountsPerCycle = (float)delta / (float)dt;

    speedRpm =
        omegaCountsPerCycle * (float)F_CPU_ACTUAL * 60.0f / 16384.0f;

    // Speed sample belongs to the middle of the interval
    thetaMidRad =
        ((float)previousAngle + 0.5f * (float)delta) * COUNTS_TO_RAD;

    previousAngle = a;
    previousSampleCycles = sampleCycles;

    lastGoodAngleCounts = a;
    lastGoodCycles = sampleCycles;

    rpmFiltered += 0.01f * (speedRpm - rpmFiltered);

    return true;
}

// Angle extrapolated from the last good sample to now + lead
float predictedAngleRad(uint32_t nowCycles) {

    float aheadCycles =
        (float)(nowCycles - lastGoodCycles) +
        leadUs * (float)F_CPU_ACTUAL * 1.0e-6f;

    return (lastGoodAngleCounts + omegaCountsPerCycle * aheadCycles) *
           COUNTS_TO_RAD;
}

// =====================================================
// CONTROL ISR (4 kHz)
// =====================================================

void controlISR() {

    uint32_t start = getCycles();

    uint32_t periodCycles = start - lastIsrStartCycles;

    lastIsrStartCycles = start;

    // 1. Encoder. This reply is the angle latched one frame ago.
    uint16_t response = spiFrame(ANGLE_CMD);

    uint32_t sampleCycles = previousFrameCycles;

    previousFrameCycles = start;

    bool speedValid = updateEncoder(response, sampleCycles);

    // 2. Base throttle ramp
    float target = motorEnabled ? targetThrottle : 0.0f;

    float step = THROTTLE_RAMP_PER_S / (float)loopRateHz;

    if (baseThrottle < target) {
        baseThrottle = fminf(baseThrottle + step, target);
    } else {
        baseThrottle = fmaxf(baseThrottle - step, target);
    }

    // 3. Throttle command
    float thetaCmd = predictedAngleRad(getCycles());

    uint16_t command = 0;

    if (motorEnabled) {

        float value = baseThrottle;

        if (mode == MODE_SINE) {

            sinePhase += 2.0f * PI * sineFrequency / (float)loopRateHz;

            if (sinePhase > 2.0f * PI) {
                sinePhase -= 2.0f * PI;
            }

            value += amplitude * sinf(sinePhase);
        }

        else if (mode == MODE_REV) {

            value += amplitude * cosf(thetaCmd - phaseRad);
        }

        value = constrain(value, 48.0f, (float)MAX_TEST_THROTTLE);

        command = (uint16_t)(value + 0.5f);
    }

    throttleCommand = command;

    // 4. DShot frame
    sendDShotFrame(command);

    // Measurement
    if (measuring) {

        float c = cosf(thetaCmd);
        float s = sinf(thetaCmd);

        meas.throttleN++;
        meas.throttleSum += command;
        meas.throttleCos += command * c;
        meas.throttleSin += command * s;
        meas.throttleCosSum += c;
        meas.throttleSinSum += s;

        if (speedValid) {

            c = cosf(thetaMidRad);
            s = sinf(thetaMidRad);

            meas.speedN++;
            meas.speedSum += speedRpm;
            meas.speedSum2 += (double)speedRpm * speedRpm;
            meas.speedCos += speedRpm * c;
            meas.speedSin += speedRpm * s;
            meas.speedCosSum += c;
            meas.speedSinSum += s;
        }

        if (meas.isrN > 0) {

            if (periodCycles < meas.periodCyclesMin) {
                meas.periodCyclesMin = periodCycles;
            }

            if (periodCycles > meas.periodCyclesMax) {
                meas.periodCyclesMax = periodCycles;
            }
        }

        uint32_t isrCycles = getCycles() - start;

        meas.isrN++;
        meas.isrCyclesSum += isrCycles;

        if (isrCycles > meas.isrCyclesMax) {
            meas.isrCyclesMax = isrCycles;
        }
    }
}

// =====================================================
// MEASUREMENT
// =====================================================

static inline float wrapDegrees(float deg) {

    while (deg >= 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;

    return deg;
}

const char *modeName(Mode m) {

    if (m == MODE_SINE) return "sine";
    if (m == MODE_REV) return "rev";

    return "const";
}

bool abortRequested() {

    if (!Serial.available()) return false;

    motorEnabled = false;

    while (Serial.available()) {
        Serial.read();
    }

    return true;
}

void runMeasurement(float seconds) {

    __disable_irq();

    memset(&meas, 0, sizeof(meas));

    meas.periodCyclesMin = 0xFFFFFFFF;

    measuring = true;

    __enable_irq();

    uint32_t start = millis();

    while ((uint32_t)(millis() - start) < (uint32_t)(seconds * 1000.0f)) {

        if (abortRequested()) {

            measuring = false;

            Serial.println("Measurement ABORTED - motor stopped");

            return;
        }
    }

    measuring = false;

    __disable_irq();

    Measurement m = meas;

    __enable_irq();

    Serial.println();
    Serial.printf("========== MEASUREMENT (%.1f s) ==========\n", seconds);

    Serial.printf("Loop rate: %lu Hz   mode: %s   base: %.0f   amp: %.0f   phase: %.0f deg   lead: %.0f us\n",
                  loopRateHz,
                  modeName(mode),
                  targetThrottle,
                  amplitude,
                  phaseRad * 180.0f / PI,
                  leadUs);

    if (m.isrN == 0) {
        Serial.println("No ISR samples");
        return;
    }

    float isrAvgUs = cyclesToUs((float)m.isrCyclesSum / m.isrN);
    float isrMaxUs = cyclesToUs((float)m.isrCyclesMax);
    float periodUs = 1.0e6f / (float)loopRateHz;

    Serial.printf("ISR time avg/max:   %.1f / %.1f us  (CPU load %.0f%%)\n",
                  isrAvgUs, isrMaxUs, 100.0f * isrAvgUs / periodUs);

    Serial.printf("ISR period min/max: %.1f / %.1f us  (target %.1f)\n",
                  cyclesToUs((float)m.periodCyclesMin),
                  cyclesToUs((float)m.periodCyclesMax),
                  periodUs);

    Serial.printf("Encoder errors: %lu   jumps: %lu\n",
                  m.encoderErrors, m.jumps);

    if (m.speedN < 2) {
        Serial.println("Not enough speed samples");
        return;
    }

    double meanRpm = m.speedSum / m.speedN;
    double varRpm = m.speedSum2 / m.speedN - meanRpm * meanRpm;
    double stdRpm = varRpm > 0.0 ? sqrt(varRpm) : 0.0;

    float direction = meanRpm >= 0.0 ? 1.0f : -1.0f;

    Serial.printf("Speed: mean %.1f RPM   std %.1f RPM   (raw per-sample, includes 1/rev ripple)\n",
                  meanRpm, stdRpm);

    // Once-per-rev components (Fourier coefficient against rotor angle).
    // The mean is removed first: the window is not a whole number of
    // revolutions, so a large mean would otherwise leak into 1/rev.
    double throttleMean = m.throttleSum / m.throttleN;
    float throttleA = 2.0 * (m.throttleCos - throttleMean * m.throttleCosSum) / m.throttleN;
    float throttleB = 2.0 * (m.throttleSin - throttleMean * m.throttleSinSum) / m.throttleN;
    float throttleAmp = sqrtf(throttleA * throttleA + throttleB * throttleB);
    float throttlePhase = atan2f(throttleB, throttleA) * 180.0f / PI;

    float speedA = 2.0 * (m.speedCos - meanRpm * m.speedCosSum) / m.speedN;
    float speedB = 2.0 * (m.speedSin - meanRpm * m.speedSinSum) / m.speedN;
    float speedAmp = sqrtf(speedA * speedA + speedB * speedB);
    float speedPhase = atan2f(speedB, speedA) * 180.0f / PI;

    Serial.printf("Throttle mean: %.1f\n", throttleMean);

    Serial.printf("1/rev throttle: amp %.1f   peak at %.1f deg rotor angle\n",
                  throttleAmp, throttlePhase);

    Serial.printf("1/rev speed:    amp %.2f RPM   peak at %.1f deg rotor angle\n",
                  speedAmp, speedPhase);

    if (amplitude == 0.0f) {

        baselineA = speedA;
        baselineB = speedB;
        baselineRpm = meanRpm;
        baselineValid = true;

        Serial.println("(stored as baseline for rev-mode measurements)");
    }

    else if (baselineValid) {

        speedA -= baselineA;
        speedB -= baselineB;

        speedAmp = sqrtf(speedA * speedA + speedB * speedB);
        speedPhase = atan2f(speedB, speedA) * 180.0f / PI;

        Serial.printf("1/rev speed minus baseline (%.0f RPM): amp %.2f RPM   peak at %.1f deg\n",
                      baselineRpm, speedAmp, speedPhase);
    }

    else {

        Serial.println("No baseline: run 'measure' once with amp 0 at this throttle first");
    }

    if (mode == MODE_REV && throttleAmp > 1.0f) {

        // Positive = speed peak comes after throttle peak in time
        float lagDeg = wrapDegrees(direction * (speedPhase - throttlePhase));

        float revPeriodMs = 60000.0f / fabsf((float)meanRpm);

        Serial.printf("Speed lags throttle by %.1f deg of rotation (%.2f ms)\n",
                      lagDeg, lagDeg / 360.0f * revPeriodMs);

        Serial.printf("Speed ripple per throttle unit: %.3f RPM\n",
                      speedAmp / throttleAmp);
    }

    Serial.println("==========================================");
}

// =====================================================
// STATUS AND HELP
// =====================================================

void printStatus() {

    Serial.println();
    Serial.println("========== STATUS ==========");

    Serial.printf("Motor: %s\n", motorEnabled ? "RUNNING" : "STOPPED");
    Serial.printf("Loop / DShot rate: %lu Hz\n", loopRateHz);
    Serial.printf("Mode: %s\n", modeName(mode));
    Serial.printf("Base throttle: %.0f (ramped: %.0f)\n", targetThrottle, baseThrottle);
    Serial.printf("Amplitude: %.0f\n", amplitude);
    Serial.printf("Sine frequency: %.1f Hz\n", sineFrequency);
    Serial.printf("Phase: %.0f deg   lead: %.0f us\n", phaseRad * 180.0f / PI, leadUs);
    Serial.printf("Throttle command: %u\n", (uint16_t)throttleCommand);
    Serial.printf("Angle: %.2f deg   RPM (filtered): %.1f\n",
                  angle * 360.0f / 16384.0f, rpmFiltered);

    Serial.println("============================");
}

void printHelp() {

    Serial.println();
    Serial.println("COMMANDS:");
    Serial.printf ("throttle 300  - Set base throttle and start (48 - %u)\n", MAX_TEST_THROTTLE);
    Serial.println("stop          - Motor off immediately");
    Serial.println("rate 4000     - Loop/DShot rate: 1000, 2000, 4000, 8000 Hz");
    Serial.println("mode const    - Constant throttle");
    Serial.println("mode sine     - Time sine at 'freq' Hz");
    Serial.println("mode rev      - Once-per-rev: base + amp*cos(angle - phase)");
    Serial.println("amp 30        - Modulation amplitude (DShot units)");
    Serial.println("freq 5        - Time-sine frequency (Hz)");
    Serial.println("phase 0       - Once-per-rev phase (deg)");
    Serial.println("lead 0        - Extra angle prediction (us)");
    Serial.println("measure 3     - Measure for N seconds and report");
    Serial.println("stream on/off - 50 Hz telemetry (Serial Plotter)");
    Serial.println("status        - Show settings");
    Serial.println("help          - Show commands");
    Serial.println("Any key during a measurement aborts it and stops the motor.");
    Serial.println();
}

// =====================================================
// PARAMETER VALIDATION
// =====================================================

bool throttleRangeOK(float base, float amp) {

    return base - amp >= 48.0f &&
           base + amp <= (float)MAX_TEST_THROTTLE &&
           amp >= 0.0f;
}

// =====================================================
// SERIAL COMMAND PROCESSOR
// =====================================================

void processCommand(char *cmd) {

    char *command = strtok(cmd, " ");
    char *argument = strtok(NULL, " ");

    if (command == NULL) return;

    if (strcmp(command, "throttle") == 0 && argument != NULL) {

        float value = atof(argument);

        if (!throttleRangeOK(value, amplitude)) {
            Serial.printf("Base +/- amp must stay within 48 - %u\n", MAX_TEST_THROTTLE);
            return;
        }

        if (!motorEnabled) {
            baseThrottle = 48.0f;
        }

        targetThrottle = value;
        motorEnabled = true;

        Serial.printf("Throttle -> %.0f (ramping)\n", value);
    }

    else if (strcmp(command, "stop") == 0) {

        motorEnabled = false;

        Serial.println("Motor STOPPED");
    }

    else if (strcmp(command, "rate") == 0 && argument != NULL) {

        uint32_t hz = (uint32_t)atol(argument);

        if (hz != 1000 && hz != 2000 && hz != 4000 && hz != 8000) {
            Serial.println("Rate must be 1000, 2000, 4000 or 8000");
            return;
        }

        loopRateHz = hz;

        controlTimer.update(1000000UL / hz);

        Serial.printf("Loop/DShot rate -> %lu Hz\n", hz);
    }

    else if (strcmp(command, "mode") == 0 && argument != NULL) {

        if (strcmp(argument, "const") == 0) mode = MODE_CONST;
        else if (strcmp(argument, "sine") == 0) mode = MODE_SINE;
        else if (strcmp(argument, "rev") == 0) mode = MODE_REV;
        else {
            Serial.println("Mode must be const, sine or rev");
            return;
        }

        Serial.printf("Mode -> %s\n", modeName(mode));
    }

    else if (strcmp(command, "amp") == 0 && argument != NULL) {

        float value = atof(argument);

        if (!throttleRangeOK(targetThrottle, value)) {
            Serial.printf("Base +/- amp must stay within 48 - %u\n", MAX_TEST_THROTTLE);
            return;
        }

        amplitude = value;

        Serial.printf("Amplitude -> %.0f\n", value);
    }

    else if (strcmp(command, "freq") == 0 && argument != NULL) {

        float value = atof(argument);

        if (value < 0.1f || value > 200.0f) {
            Serial.println("Frequency must be 0.1 - 200 Hz");
            return;
        }

        sineFrequency = value;

        Serial.printf("Sine frequency -> %.1f Hz\n", value);
    }

    else if (strcmp(command, "phase") == 0 && argument != NULL) {

        phaseRad = atof(argument) * PI / 180.0f;

        Serial.printf("Phase -> %.1f deg\n", phaseRad * 180.0f / PI);
    }

    else if (strcmp(command, "lead") == 0 && argument != NULL) {

        float value = atof(argument);

        if (value < 0.0f || value > 2000.0f) {
            Serial.println("Lead must be 0 - 2000 us");
            return;
        }

        leadUs = value;

        Serial.printf("Lead -> %.0f us\n", value);
    }

    else if (strcmp(command, "measure") == 0) {

        float seconds = argument != NULL ? atof(argument) : 3.0f;

        if (seconds < 0.5f || seconds > 30.0f) {
            Serial.println("Measure time must be 0.5 - 30 s");
            return;
        }

        runMeasurement(seconds);
    }

    else if (strcmp(command, "stream") == 0 && argument != NULL) {

        streamEnabled = strcmp(argument, "on") == 0;

        Serial.println(streamEnabled ? "Stream enabled" : "Stream disabled");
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

    // Prime the encoder pipeline before the ISR starts
    spiFrame(ANGLE_CMD);

    // SPI is used only inside the ISR from here on
    controlTimer.begin(controlISR, 1000000UL / loopRateHz);
    controlTimer.priority(32);

    // Zero throttle while the ESC arms
    delay(3000);

    Serial.println("Teensy 4.1 DShot300 4 kHz fast-loop test");

    printHelp();
    printStatus();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

    readSerialCommands();

    uint32_t now = micros();

    if (streamEnabled &&
        (uint32_t)(now - lastPrint) >= PRINT_RATE_US) {

        lastPrint = now;

        Serial.print("RPM:");
        Serial.print(rpmFiltered, 1);

        Serial.print("\tThrottle:");
        Serial.println((uint16_t)throttleCommand);
    }
}
