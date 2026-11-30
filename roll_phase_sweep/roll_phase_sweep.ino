#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <IntervalTimer.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// =====================================================
// ROLL MOMENT vs PHASE SWEEP
//
// 4 kHz ISR (unchanged structure from dshot_4khz_test):
//   encoder read -> throttle = base + amp*cos(angle - phase)
//   -> DShot300 frame
//
// New in this sketch:
//   - MPU6050 roll angle (complementary filter, 1 kHz)
//   - amplitude and phase ramps (no sudden steps)
//   - overspeed cutoff (2300 RPM) and roll-angle cutoff
//   - 'sweep': steps the phase 0..360, records the steady
//     roll angle at each step and fits a sine to find the
//     phase that gives maximum positive roll.
// =====================================================

// =====================================================
// PIN CONFIGURATION
// =====================================================

constexpr uint8_t ESC_PIN = 9;
constexpr uint8_t AS5047_CS = 10;

// MPU6050: SDA 18, SCL 19 (Wire), AD0 -> GND

// =====================================================
// SAFETY LIMITS
// =====================================================

constexpr uint16_t MAX_TEST_THROTTLE = 900;

// Blades are rated for 2500 RPM
constexpr float MAX_RPM = 2300.0f;

constexpr float ROLL_LIMIT_DEG = 30.0f;

constexpr float THROTTLE_RAMP_PER_S = 400.0f;
constexpr float AMP_RAMP_PER_S = 100.0f;
constexpr float PHASE_RAMP_DEG_PER_S = 180.0f;

// =====================================================
// DSHOT300 CONFIGURATION
// =====================================================

#define DSHOT_BIT_CYCLES  (F_CPU_ACTUAL / 300000UL)
#define DSHOT_ZERO_CYCLES (DSHOT_BIT_CYCLES * 3 / 8)
#define DSHOT_ONE_CYCLES  (DSHOT_BIT_CYCLES * 3 / 4)

constexpr uint32_t LOOP_RATE_HZ = 4000;

IntervalTimer controlTimer;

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
// MPU6050 CONFIGURATION
// =====================================================

constexpr uint8_t MPU_ADDR = 0x68;

constexpr uint32_t IMU_PERIOD_US = 1000;     // 1 kHz

constexpr float ACCEL_LSB_PER_G = 8192.0f;   // +/-4 g
constexpr float GYRO_LSB_PER_DPS = 65.5f;    // +/-500 dps

// Complementary filter: gyro short term, accel long term
// (time constant ~0.5 s at 1 kHz)
constexpr float ROLL_FILTER_ALPHA = 0.998f;

constexpr uint32_t PRINT_RATE_US = 20000;    // 50 Hz

// =====================================================
// THROTTLE PARAMETERS (written by main, read by ISR)
// =====================================================

enum Mode : uint8_t {
    MODE_CONST,
    MODE_REV
};

volatile Mode mode = MODE_CONST;

volatile bool motorEnabled = false;
volatile bool overspeedTrip = false;

volatile float targetThrottle = 300.0f;
volatile float targetAmplitude = 0.0f;
volatile float targetPhaseRad = 0.0f;

// Pulses per revolution: 1 = cos(angle - phase), 2 = cos(2*angle - phase)
volatile uint8_t harmonic = 1;

// =====================================================
// ISR STATE
// =====================================================

float baseThrottle = 0.0f;

volatile float amplitudeNow = 0.0f;
volatile float phaseNowRad = 0.0f;

volatile uint16_t throttleCommand = 0;

uint32_t previousFrameCycles = 0;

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

volatile uint32_t encoderErrors = 0;
volatile uint32_t encoderJumps = 0;

// =====================================================
// 1/rev SPEED MEASUREMENT (same as dshot_4khz_test)
// =====================================================

struct Measurement {
    uint32_t throttleN;
    double throttleSum;
    double throttleCos;
    double throttleSin;
    double throttleCosSum;
    double throttleSinSum;

    uint32_t speedN;
    double speedSum;
    double speedCos;
    double speedSin;
    double speedCosSum;
    double speedSinSum;
};

volatile bool measuring = false;

Measurement meas;

bool baselineValid = false;
float baselineA = 0.0f;
float baselineB = 0.0f;
float baselineRpm = 0.0f;

// =====================================================
// IMU STATE (main loop only)
// =====================================================

bool imuOk = false;

uint8_t rollAxis = 0;              // 0 = X, 1 = Y, 2 = Z (sensor axis along the rod)

float gravityRef[3] = {0.0f, 0.0f, 1.0f};
float gyroBias[3] = {0.0f, 0.0f, 0.0f};

float accel[3] = {0.0f, 0.0f, 0.0f};
float gyro[3] = {0.0f, 0.0f, 0.0f};

float rollDeg = 0.0f;
float rollRateDps = 0.0f;

bool rollFilterStarted = false;
bool newImuSample = false;

uint32_t lastImuUs = 0;
uint32_t imuErrors = 0;

// Running average of IMU samples while waiting
struct Average {
    uint32_t n;
    double rollSum;
    double rollSum2;
    double rpmSum;
};

// =====================================================
// MAIN LOOP STATE
// =====================================================

bool streamEnabled = false;

uint32_t lastPrint = 0;

char inputBuffer[64];
uint8_t inputIndex = 0;

// =====================================================
// HELPERS
// =====================================================

static inline uint32_t getCycles() {
    return ARM_DWT_CYCCNT;
}

static inline void waitCycles(uint32_t cycles) {

    uint32_t start = getCycles();

    while ((uint32_t)(getCycles() - start) < cycles) {}
}

static inline float wrapPi(float x) {

    while (x > PI) x -= 2.0f * PI;
    while (x < -PI) x += 2.0f * PI;

    return x;
}

static inline float wrapDegrees(float deg) {

    while (deg >= 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;

    return deg;
}

static inline float degToRad(float deg) {
    return deg * PI / 180.0f;
}

static inline float radToDeg(float rad) {
    return rad * 180.0f / PI;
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

        encoderErrors++;

        return false;
    }

    if (response & 0x4000) {

        encoderErrors++;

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

        encoderJumps++;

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

// Angle extrapolated from the last good sample to now
float predictedAngleRad(uint32_t nowCycles) {

    float aheadCycles = (float)(nowCycles - lastGoodCycles);

    return (lastGoodAngleCounts + omegaCountsPerCycle * aheadCycles) *
           COUNTS_TO_RAD;
}

// =====================================================
// CONTROL ISR (4 kHz)
// =====================================================

void controlISR() {

    uint32_t start = getCycles();

    // 1. Encoder. This reply is the angle latched one frame ago.
    uint16_t response = spiFrame(ANGLE_CMD);

    uint32_t sampleCycles = previousFrameCycles;

    previousFrameCycles = start;

    bool speedValid = updateEncoder(response, sampleCycles);

    // 2. Overspeed cutoff
    if (motorEnabled && fabsf(rpmFiltered) > MAX_RPM) {

        motorEnabled = false;
        overspeedTrip = true;
    }

    // 3. Ramps
    float throttleTarget = motorEnabled ? targetThrottle : 0.0f;
    float throttleStep = THROTTLE_RAMP_PER_S / (float)LOOP_RATE_HZ;

    if (baseThrottle < throttleTarget) {
        baseThrottle = fminf(baseThrottle + throttleStep, throttleTarget);
    } else {
        baseThrottle = fmaxf(baseThrottle - throttleStep, throttleTarget);
    }

    float ampTarget = (motorEnabled && mode == MODE_REV) ? targetAmplitude : 0.0f;
    float ampStep = AMP_RAMP_PER_S / (float)LOOP_RATE_HZ;

    float amp = amplitudeNow;

    if (!motorEnabled) {
        amp = 0.0f;
    } else if (amp < ampTarget) {
        amp = fminf(amp + ampStep, ampTarget);
    } else {
        amp = fmaxf(amp - ampStep, ampTarget);
    }

    amplitudeNow = amp;

    float phaseStep = degToRad(PHASE_RAMP_DEG_PER_S) / (float)LOOP_RATE_HZ;
    float phaseError = wrapPi(targetPhaseRad - phaseNowRad);

    if (fabsf(phaseError) <= phaseStep) {
        phaseNowRad = targetPhaseRad;
    } else {
        phaseNowRad = wrapPi(phaseNowRad + copysignf(phaseStep, phaseError));
    }

    // 4. Throttle command
    float thetaCmd = predictedAngleRad(getCycles());

    uint16_t command = 0;

    if (motorEnabled) {

        float value = baseThrottle + amp * cosf(harmonic * thetaCmd - phaseNowRad);

        value = constrain(value, 48.0f, (float)MAX_TEST_THROTTLE);

        command = (uint16_t)(value + 0.5f);
    }

    throttleCommand = command;

    // 5. DShot frame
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
            meas.speedCos += speedRpm * c;
            meas.speedSin += speedRpm * s;
            meas.speedCosSum += c;
            meas.speedSinSum += s;
        }
    }
}

// =====================================================
// MPU6050
// =====================================================

void mpuWrite(uint8_t reg, uint8_t value) {

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

bool mpuRead(uint8_t reg, uint8_t *buffer, uint8_t count) {

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0) return false;

    if (Wire.requestFrom(MPU_ADDR, count) != count) return false;

    for (uint8_t i = 0; i < count; i++) {
        buffer[i] = Wire.read();
    }

    return true;
}

bool mpuInit() {

    uint8_t whoAmI = 0;

    if (!mpuRead(0x75, &whoAmI, 1)) {

        Serial.println("MPU6050 not responding - check SDA 18 / SCL 19 / power");

        return false;
    }

    if (whoAmI != 0x68) {
        Serial.printf("MPU WHO_AM_I = 0x%02X (expected 0x68, continuing - may be a clone)\n", whoAmI);
    }

    mpuWrite(0x6B, 0x01);    // wake, clock from gyro X PLL
    delay(100);

    mpuWrite(0x1A, 0x04);    // DLPF ~20 Hz (rejects 1/rev vibration)
    mpuWrite(0x19, 0x00);    // sample rate 1 kHz
    mpuWrite(0x1B, 0x08);    // gyro +/-500 dps
    mpuWrite(0x1C, 0x08);    // accel +/-4 g

    delay(50);

    return true;
}

bool readImu() {

    uint8_t buffer[14];

    if (!mpuRead(0x3B, buffer, 14)) return false;

    int16_t raw[7];

    for (int i = 0; i < 7; i++) {
        raw[i] = (int16_t)((buffer[2 * i] << 8) | buffer[2 * i + 1]);
    }

    for (int i = 0; i < 3; i++) {

        accel[i] = raw[i] / ACCEL_LSB_PER_G;
        gyro[i] = raw[4 + i] / GYRO_LSB_PER_DPS - gyroBias[i];
    }

    return true;
}

// Roll from the accelerometer: angle between the current gravity
// vector and the reference ('level') vector, both projected onto
// the plane perpendicular to the rod. Works for any sensor mounting.
float accelRollDeg() {

    float ref[3] = {gravityRef[0], gravityRef[1], gravityRef[2]};
    float now[3] = {accel[0], accel[1], accel[2]};

    ref[rollAxis] = 0.0f;
    now[rollAxis] = 0.0f;

    float cross[3] = {
        ref[1] * now[2] - ref[2] * now[1],
        ref[2] * now[0] - ref[0] * now[2],
        ref[0] * now[1] - ref[1] * now[0]
    };

    float dot = ref[0] * now[0] + ref[1] * now[1] + ref[2] * now[2];

    // Gravity seen by the sensor rotates opposite to the body,
    // so the sign is flipped to match the gyro.
    return radToDeg(atan2f(-cross[rollAxis], dot));
}

void serviceImu() {

    if (!imuOk) return;

    uint32_t now = micros();

    uint32_t elapsed = now - lastImuUs;

    if (elapsed < IMU_PERIOD_US) return;

    lastImuUs = now;

    if (!readImu()) {

        imuErrors++;

        return;
    }

    float dt = elapsed * 1.0e-6f;

    if (dt > 0.01f) dt = 0.01f;

    rollRateDps = gyro[rollAxis];

    float accRoll = accelRollDeg();

    if (!rollFilterStarted) {

        rollDeg = accRoll;

        rollFilterStarted = true;

    } else {

        rollDeg =
            ROLL_FILTER_ALPHA * (rollDeg + rollRateDps * dt) +
            (1.0f - ROLL_FILTER_ALPHA) * accRoll;
    }

    newImuSample = true;
}

// Stores the current gravity direction as 'level' and the gyro bias.
// The rig must be still (motor off).
bool levelImu(float seconds) {

    if (!imuOk) return false;

    double accelSum[3] = {0, 0, 0};
    double gyroSum[3] = {0, 0, 0};
    uint32_t n = 0;

    float savedBias[3] = {gyroBias[0], gyroBias[1], gyroBias[2]};

    gyroBias[0] = gyroBias[1] = gyroBias[2] = 0.0f;

    uint32_t start = millis();

    while ((uint32_t)(millis() - start) < (uint32_t)(seconds * 1000.0f)) {

        if (readImu()) {

            for (int i = 0; i < 3; i++) {

                accelSum[i] += accel[i];
                gyroSum[i] += gyro[i];
            }

            n++;
        }

        delay(2);
    }

    if (n < 10) {

        for (int i = 0; i < 3; i++) gyroBias[i] = savedBias[i];

        return false;
    }

    for (int i = 0; i < 3; i++) {

        gravityRef[i] = accelSum[i] / n;
        gyroBias[i] = gyroSum[i] / n;
    }

    rollDeg = 0.0f;
    rollFilterStarted = false;

    return true;
}

// =====================================================
// SAFETY AND WAITING (main loop)
// =====================================================

bool checkSafety() {

    if (overspeedTrip) {

        overspeedTrip = false;

        Serial.printf("\n*** OVERSPEED > %.0f RPM - motor stopped ***\n", MAX_RPM);

        return false;
    }

    if (motorEnabled && imuOk && fabsf(rollDeg) > ROLL_LIMIT_DEG) {

        motorEnabled = false;

        Serial.printf("\n*** ROLL LIMIT %.1f deg exceeded - motor stopped ***\n", rollDeg);

        return false;
    }

    return true;
}

// Keeps the IMU and safety checks running while waiting.
// Optionally averages roll and RPM. Returns false if aborted.
bool waitServicing(float seconds, Average *average) {

    uint32_t start = millis();

    while ((uint32_t)(millis() - start) < (uint32_t)(seconds * 1000.0f)) {

        serviceImu();

        if (!checkSafety()) return false;

        if (Serial.available()) {

            motorEnabled = false;

            while (Serial.available()) {
                Serial.read();
            }

            Serial.println("\nABORTED - motor stopped");

            return false;
        }

        if (average != NULL && newImuSample) {

            newImuSample = false;

            average->n++;
            average->rollSum += rollDeg;
            average->rollSum2 += (double)rollDeg * rollDeg;
            average->rpmSum += rpmFiltered;
        }
    }

    return true;
}

float averageMean(const Average &a) {
    return a.n ? a.rollSum / a.n : 0.0f;
}

float averageStd(const Average &a) {

    if (a.n < 2) return 0.0f;

    double mean = a.rollSum / a.n;
    double var = a.rollSum2 / a.n - mean * mean;

    return var > 0.0 ? sqrt(var) : 0.0f;
}

float averageRpm(const Average &a) {
    return a.n ? a.rpmSum / a.n : 0.0f;
}

// =====================================================
// 1/rev SPEED MEASUREMENT
// =====================================================

void runMeasurement(float seconds) {

    __disable_irq();

    memset(&meas, 0, sizeof(meas));

    measuring = true;

    __enable_irq();

    Average rollAverage = {};

    bool completed = waitServicing(seconds, &rollAverage);

    measuring = false;

    if (!completed) return;

    __disable_irq();

    Measurement m = meas;

    __enable_irq();

    Serial.println();
    Serial.printf("========== MEASUREMENT (%.1f s) ==========\n", seconds);

    Serial.printf("Mode: %s   base: %.0f   amp: %.0f   phase: %.0f deg\n",
                  mode == MODE_REV ? "rev" : "const",
                  targetThrottle,
                  targetAmplitude,
                  radToDeg(targetPhaseRad));

    Serial.printf("Encoder errors: %lu   jumps: %lu\n", encoderErrors, encoderJumps);

    if (imuOk) {
        Serial.printf("Roll: mean %.2f deg   std %.2f deg\n",
                      averageMean(rollAverage), averageStd(rollAverage));
    }

    if (m.speedN < 2 || m.throttleN < 2) {
        Serial.println("Not enough samples");
        return;
    }

    double meanRpm = m.speedSum / m.speedN;
    double throttleMean = m.throttleSum / m.throttleN;

    float direction = meanRpm >= 0.0 ? 1.0f : -1.0f;

    // Mean removed first so it does not leak into 1/rev
    float throttleA = 2.0 * (m.throttleCos - throttleMean * m.throttleCosSum) / m.throttleN;
    float throttleB = 2.0 * (m.throttleSin - throttleMean * m.throttleSinSum) / m.throttleN;
    float throttleAmp = sqrtf(throttleA * throttleA + throttleB * throttleB);
    float throttlePhase = radToDeg(atan2f(throttleB, throttleA));

    float speedA = 2.0 * (m.speedCos - meanRpm * m.speedCosSum) / m.speedN;
    float speedB = 2.0 * (m.speedSin - meanRpm * m.speedSinSum) / m.speedN;

    Serial.printf("Speed: mean %.1f RPM   throttle mean %.1f\n", meanRpm, throttleMean);

    Serial.printf("1/rev throttle: amp %.1f   peak at %.1f deg rotor angle\n",
                  throttleAmp, throttlePhase);

    if (mode == MODE_CONST || targetAmplitude == 0.0f) {

        baselineA = speedA;
        baselineB = speedB;
        baselineRpm = meanRpm;
        baselineValid = true;

        Serial.printf("1/rev speed: amp %.2f RPM (stored as baseline)\n",
                      sqrtf(speedA * speedA + speedB * speedB));
    }

    else {

        if (baselineValid) {

            speedA -= baselineA;
            speedB -= baselineB;
        }

        float speedAmp = sqrtf(speedA * speedA + speedB * speedB);
        float speedPhase = radToDeg(atan2f(speedB, speedA));

        Serial.printf("1/rev speed%s: amp %.2f RPM   peak at %.1f deg\n",
                      baselineValid ? " minus baseline" : " (NO baseline)",
                      speedAmp, speedPhase);

        if (throttleAmp > 1.0f) {

            float lagDeg = wrapDegrees(direction * (speedPhase - throttlePhase));

            Serial.printf("Speed lags throttle by %.1f deg   ripple per unit %.3f RPM\n",
                          lagDeg, speedAmp / throttleAmp);
        }
    }

    Serial.println("==========================================");
}

// =====================================================
// PHASE SWEEP
// =====================================================

constexpr int MAX_SWEEP_STEPS = 36;

void runPhaseSweep(float amp, float stepDeg, float settleS, float holdS) {

    if (!imuOk) {
        Serial.println("IMU not available - cannot sweep");
        return;
    }

    if (!motorEnabled) {
        Serial.println("Start the motor first: 'throttle N' and wait for it to settle");
        return;
    }

    if (amp <= 0.0f ||
        targetThrottle - amp < 48.0f ||
        targetThrottle + amp > (float)MAX_TEST_THROTTLE) {

        Serial.printf("Base +/- amp must stay within 48 - %u\n", MAX_TEST_THROTTLE);
        return;
    }

    int steps = (int)roundf(360.0f / stepDeg);

    if (steps < 4 || steps > MAX_SWEEP_STEPS ||
        fabsf(steps * stepDeg - 360.0f) > 0.01f) {

        Serial.println("Step must divide 360 into 4 - 36 steps (e.g. 30, 45, 20)");
        return;
    }

    float rollMean[MAX_SWEEP_STEPS];
    float rollStd[MAX_SWEEP_STEPS];
    float rpmMean[MAX_SWEEP_STEPS];

    Serial.println();
    Serial.println("========== PHASE SWEEP ==========");
    Serial.printf("Base %.0f   amp %.0f   %u pulse(s)/rev   step %.0f deg   settle %.1f s   hold %.1f s\n",
                  targetThrottle, amp, harmonic, stepDeg, settleS, holdS);
    Serial.println("Any key aborts and stops the motor.");

    // Baseline with no modulation
    mode = MODE_REV;
    targetAmplitude = 0.0f;
    targetPhaseRad = 0.0f;

    Average before = {};

    if (!waitServicing(settleS, NULL)) return;
    if (!waitServicing(holdS, &before)) return;

    Serial.printf("\nBaseline (amp 0): roll %.2f deg   std %.2f   RPM %.0f\n\n",
                  averageMean(before), averageStd(before), averageRpm(before));

    Serial.println(" Phase | Roll mean | Roll std |  RPM");
    Serial.println("-------+-----------+----------+-------");

    targetAmplitude = amp;

    for (int k = 0; k < steps; k++) {

        float phaseDeg = k * stepDeg;

        targetPhaseRad = degToRad(wrapDegrees(phaseDeg));

        // First step also waits for the amplitude ramp
        float settle = settleS;

        if (k == 0) {
            settle += amp / AMP_RAMP_PER_S;
        }

        Average step = {};

        if (!waitServicing(settle, NULL)) return;
        if (!waitServicing(holdS, &step)) return;

        rollMean[k] = averageMean(step);
        rollStd[k] = averageStd(step);
        rpmMean[k] = averageRpm(step);

        Serial.printf(" %5.0f | %9.2f | %8.2f | %5.0f\n",
                      phaseDeg, rollMean[k], rollStd[k], rpmMean[k]);
    }

    // Baseline again, to detect drift during the sweep
    targetAmplitude = 0.0f;

    Average after = {};

    if (!waitServicing(settleS + amp / AMP_RAMP_PER_S, NULL)) return;
    if (!waitServicing(holdS, &after)) return;

    float baseBefore = averageMean(before);
    float baseAfter = averageMean(after);
    float drift = baseAfter - baseBefore;

    Serial.printf("\nBaseline after (amp 0): roll %.2f deg   drift %.2f deg\n",
                  baseAfter, drift);

    // Fit roll(phase) = c + a*cos(phase) + b*sin(phase),
    // after removing the baseline (linear drift correction)
    double sumC = 0.0;
    double sumA = 0.0;
    double sumB = 0.0;

    float corrected[MAX_SWEEP_STEPS];

    for (int k = 0; k < steps; k++) {

        float phi = degToRad(k * stepDeg);

        corrected[k] = rollMean[k] - (baseBefore + drift * (k + 0.5f) / steps);

        sumC += corrected[k];
        sumA += corrected[k] * cosf(phi);
        sumB += corrected[k] * sinf(phi);
    }

    float c = sumC / steps;
    float a = 2.0 * sumA / steps;
    float b = 2.0 * sumB / steps;

    float response = sqrtf(a * a + b * b);
    float bestPhase = wrapDegrees(radToDeg(atan2f(b, a)));

    double residual2 = 0.0;

    for (int k = 0; k < steps; k++) {

        float phi = degToRad(k * stepDeg);

        float r = corrected[k] - (c + a * cosf(phi) + b * sinf(phi));

        residual2 += r * r;
    }

    float residual = sqrt(residual2 / steps);

    Serial.println();
    Serial.println("========== SWEEP RESULT ==========");
    Serial.printf("1/rev roll response:   %.2f deg  (%.4f deg per throttle unit)\n",
                  response, response / amp);
    Serial.printf("Max POSITIVE roll at:  phase %.0f deg\n", bestPhase);
    Serial.printf("Max NEGATIVE roll at:  phase %.0f deg\n", wrapDegrees(bestPhase + 180.0f));
    Serial.printf("Offset (phase-independent): %.2f deg\n", c);
    Serial.printf("Fit residual RMS:      %.2f deg\n", residual);

    if (response > 3.0f * residual && response > 0.3f) {
        Serial.println("Verdict: CLEAR roll response that follows the phase");
    } else if (response > 1.5f * residual) {
        Serial.println("Verdict: WEAK response - repeat with larger amp or longer hold");
    } else {
        Serial.println("Verdict: NO clear response - check hinges / amp / rig friction");
    }

    Serial.println("==================================");
}

// =====================================================
// AXIS DETECTION
// =====================================================

void findRollAxis(float seconds) {

    if (!imuOk) {
        Serial.println("IMU not available");
        return;
    }

    if (motorEnabled) {
        Serial.println("Stop the motor first");
        return;
    }

    Serial.printf("Rock the rig gently about the rod for %.0f s...\n", seconds);

    double energy[3] = {0, 0, 0};

    uint32_t start = millis();

    while ((uint32_t)(millis() - start) < (uint32_t)(seconds * 1000.0f)) {

        if (readImu()) {

            for (int i = 0; i < 3; i++) {
                energy[i] += (double)gyro[i] * gyro[i];
            }
        }

        delay(2);
    }

    uint8_t best = 0;

    for (uint8_t i = 1; i < 3; i++) {

        if (energy[i] > energy[best]) best = i;
    }

    double total = energy[0] + energy[1] + energy[2];

    rollAxis = best;

    rollFilterStarted = false;

    Serial.printf("Roll axis = sensor %c  (%.0f%% of rotation)\n",
                  "XYZ"[best], total > 0 ? 100.0 * energy[best] / total : 0.0);

    Serial.println("Now hold the rig level and type 'level'.");
}

// =====================================================
// STATUS AND HELP
// =====================================================

void printStatus() {

    Serial.println();
    Serial.println("========== STATUS ==========");

    Serial.printf("Motor: %s   mode: %s\n",
                  motorEnabled ? "RUNNING" : "STOPPED",
                  mode == MODE_REV ? "rev" : "const");

    Serial.printf("Base throttle: %.0f (ramped %.0f)   limit %u\n",
                  targetThrottle, baseThrottle, MAX_TEST_THROTTLE);

    Serial.printf("Pulses per rev: %u\n", harmonic);

    Serial.printf("Amp: %.0f (now %.0f)   phase: %.0f deg (now %.0f)\n",
                  targetAmplitude, amplitudeNow,
                  radToDeg(targetPhaseRad), radToDeg(phaseNowRad));

    Serial.printf("RPM: %.1f   cutoff %.0f\n", rpmFiltered, MAX_RPM);
    Serial.printf("Encoder errors: %lu   jumps: %lu\n", encoderErrors, encoderJumps);

    if (imuOk) {
        Serial.printf("Roll: %.2f deg   rate %.2f deg/s   axis %c   IMU errors %lu\n",
                      rollDeg, rollRateDps, "XYZ"[rollAxis], imuErrors);
    } else {
        Serial.println("IMU: NOT AVAILABLE");
    }

    Serial.println("============================");
}

void printHelp() {

    Serial.println();
    Serial.println("COMMANDS:");
    Serial.printf ("throttle 600        - Base throttle, starts motor (48 - %u)\n", MAX_TEST_THROTTLE);
    Serial.println("stop                - Motor off immediately");
    Serial.println("mode const | rev    - Constant / once-per-rev throttle");
    Serial.println("amp 80              - Once-per-rev amplitude (ramped 100/s)");
    Serial.println("phase 90            - Once-per-rev phase in deg (ramped 180 deg/s)");
    Serial.println("harm 1 | harm 2     - Throttle pulses per revolution (default 1)");
    Serial.println("measure 3           - 1/rev speed + roll average for N s");
    Serial.println("sweep 120 30 3 3    - Phase sweep: amp, step deg, settle s, hold s");
    Serial.println("roll 3              - Average roll angle over N s");
    Serial.println("findaxis            - Detect which sensor axis is the rod (motor off)");
    Serial.println("level               - Set current attitude as 0 deg (motor off, rig still)");
    Serial.println("stream on/off       - 50 Hz telemetry");
    Serial.println("status / help");
    Serial.printf ("Safety: motor stops above %.0f RPM or %.0f deg roll.\n", MAX_RPM, ROLL_LIMIT_DEG);
    Serial.println();
}

// =====================================================
// SERIAL COMMAND PROCESSOR
// =====================================================

void processCommand(char *cmd) {

    char *command = strtok(cmd, " ");

    char *args[4] = {NULL, NULL, NULL, NULL};

    for (int i = 0; i < 4; i++) {
        args[i] = strtok(NULL, " ");
    }

    if (command == NULL) return;

    if (strcmp(command, "throttle") == 0 && args[0] != NULL) {

        float value = atof(args[0]);

        if (value - targetAmplitude < 48.0f ||
            value + targetAmplitude > (float)MAX_TEST_THROTTLE) {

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

    else if (strcmp(command, "mode") == 0 && args[0] != NULL) {

        if (strcmp(args[0], "const") == 0) mode = MODE_CONST;
        else if (strcmp(args[0], "rev") == 0) mode = MODE_REV;
        else {
            Serial.println("Mode must be const or rev");
            return;
        }

        Serial.printf("Mode -> %s\n", args[0]);
    }

    else if (strcmp(command, "amp") == 0 && args[0] != NULL) {

        float value = atof(args[0]);

        if (value < 0.0f ||
            targetThrottle - value < 48.0f ||
            targetThrottle + value > (float)MAX_TEST_THROTTLE) {

            Serial.printf("Base +/- amp must stay within 48 - %u\n", MAX_TEST_THROTTLE);
            return;
        }

        targetAmplitude = value;

        Serial.printf("Amplitude -> %.0f (ramping)\n", value);
    }

    else if (strcmp(command, "harm") == 0 && args[0] != NULL) {

        int value = atoi(args[0]);

        if (value != 1 && value != 2) {
            Serial.println("harm must be 1 or 2");
            return;
        }

        harmonic = (uint8_t)value;

        Serial.printf("Throttle pulses per revolution -> %d\n", value);
    }

    else if (strcmp(command, "phase") == 0 && args[0] != NULL) {

        targetPhaseRad = degToRad(wrapDegrees(atof(args[0])));

        Serial.printf("Phase -> %.1f deg (ramping)\n", radToDeg(targetPhaseRad));
    }

    else if (strcmp(command, "measure") == 0) {

        float seconds = args[0] != NULL ? atof(args[0]) : 3.0f;

        if (seconds < 0.5f || seconds > 30.0f) {
            Serial.println("Measure time must be 0.5 - 30 s");
            return;
        }

        runMeasurement(seconds);
    }

    else if (strcmp(command, "sweep") == 0) {

        float amp = args[0] != NULL ? atof(args[0]) : 120.0f;
        float step = args[1] != NULL ? atof(args[1]) : 30.0f;
        float settle = args[2] != NULL ? atof(args[2]) : 3.0f;
        float hold = args[3] != NULL ? atof(args[3]) : 3.0f;

        if (settle < 0.5f || settle > 20.0f || hold < 0.5f || hold > 20.0f) {
            Serial.println("Settle and hold must be 0.5 - 20 s");
            return;
        }

        runPhaseSweep(amp, step, settle, hold);
    }

    else if (strcmp(command, "roll") == 0) {

        float seconds = args[0] != NULL ? atof(args[0]) : 3.0f;

        if (seconds < 0.5f || seconds > 30.0f) {
            Serial.println("Time must be 0.5 - 30 s");
            return;
        }

        Average average = {};

        if (waitServicing(seconds, &average)) {

            Serial.printf("Roll: mean %.2f deg   std %.2f deg   (%lu samples)\n",
                          averageMean(average), averageStd(average), average.n);
        }
    }

    else if (strcmp(command, "findaxis") == 0) {

        findRollAxis(4.0f);
    }

    else if (strcmp(command, "level") == 0) {

        if (motorEnabled) {
            Serial.println("Stop the motor first");
            return;
        }

        Serial.println("Hold still...");

        if (levelImu(2.0f)) {
            Serial.println("Level set: roll = 0 deg, gyro bias stored");
        } else {
            Serial.println("Level FAILED - IMU not reading");
        }
    }

    else if (strcmp(command, "stream") == 0 && args[0] != NULL) {

        streamEnabled = strcmp(args[0], "on") == 0;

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

    Wire.begin();
    Wire.setClock(400000);

    Serial.begin(115200);

    // Prime the encoder pipeline before the ISR starts
    spiFrame(ANGLE_CMD);

    // SPI is used only inside the ISR from here on
    controlTimer.begin(controlISR, 1000000UL / LOOP_RATE_HZ);
    controlTimer.priority(32);

    // Zero throttle while the ESC arms
    delay(3000);

    Serial.println("Teensy 4.1 roll phase sweep");

    imuOk = mpuInit();

    if (imuOk) {

        Serial.println("Levelling IMU - keep the rig still and level...");

        levelImu(2.0f);

        lastImuUs = micros();
    }

    printHelp();
    printStatus();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

    readSerialCommands();

    serviceImu();

    checkSafety();

    uint32_t now = micros();

    if (streamEnabled &&
        (uint32_t)(now - lastPrint) >= PRINT_RATE_US) {

        lastPrint = now;

        Serial.print("Roll:");
        Serial.print(rollDeg, 2);

        Serial.print("\tRollRate:");
        Serial.print(rollRateDps, 1);

        Serial.print("\tRPM:");
        Serial.print(rpmFiltered, 0);

        Serial.print("\tThrottle:");
        Serial.println((uint16_t)throttleCommand);
    }
}
