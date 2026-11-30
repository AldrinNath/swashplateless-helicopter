#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <IntervalTimer.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// =====================================================
// CLOSED-LOOP ROLL CONTROL - SWASHPLATELESS ROTOR
//
// 4 kHz ISR (motor side):
//   AS5047P angle -> throttle = base + amp * cos(angle - phase0)
//   -> DShot300
//
// 1 kHz main loop (MPU6050 data-ready on pin 2):
//   complementary filter roll -> PID -> amp (signed)
//   Negative amp = moment in the opposite direction
//   (same as phase0 + 180 deg).
//
// MPU6050 setup and roll estimate as specified:
//   1 kHz, DLPF 3, gyro +/-250 dps, accel +/-2 g,
//   roll = atan2(ay, az), gyro X, alpha 0.98 (ranges and alpha can be
//   changed at run time: arange / grange / alpha),
//   2000-sample gyro bias calibration, data-ready INT on pin 2.
//
// IMU fixes in this version:
//   - readMPU6050() reads 10 bytes (accel 6 + temp 2 + gyro X 2).
//     The old 8-byte read left gyro X at -1, so rate was always 0
//     and the D term did nothing.
//   - median of the last 3 raw samples removes single bad I2C reads
//   - accelerometer only used when |a| is close to 1 g, so shocks
//     and vibration bursts cannot shift the angle
//   - counters for errors / saturation ('imudiag'), gyro self-check
//
// PC GUI: rotor_gui.py ('gui on' stream, 'params', step test).
// =====================================================

// =====================================================
// PIN CONFIGURATION
// =====================================================

constexpr uint8_t ESC_PIN = 9;
constexpr uint8_t AS5047_CS = 10;
constexpr uint8_t MPU_INT_PIN = 2;

// MPU6050: SDA 18, SCL 19, AD0 -> GND

// =====================================================
// SAFETY LIMITS
// =====================================================

// Peak throttle (base + amp). 2047 = DShot maximum. The RPM cutoff
// below is the real protection for the blades.
constexpr uint16_t MAX_THROTTLE = 2047;

// Overspeed cutoff for the 3000-5000 RPM tests. The original blades
// were rated for 2500 RPM: only run above that with blades and hinges
// designed / tested for it.
constexpr float MAX_RPM = 5000.0f;

// Largest roll setpoint accepted by 'target'
constexpr float MAX_TARGET_DEG = 40.0f;

// Motor stops beyond this roll (target + margin for overshoot)
constexpr float ROLL_LIMIT_DEG = 50.0f;

// No cyclic below this speed (ESC may desync at low RPM)
constexpr float MIN_RPM_FOR_CYCLIC = 300.0f;

// Motor stops if the IMU stops delivering samples
constexpr uint32_t IMU_TIMEOUT_US = 50000;

// Cyclic is disabled if the encoder has no good angle for this long
constexpr float ENCODER_TIMEOUT_S = 0.01f;

constexpr float THROTTLE_RAMP_PER_S = 400.0f;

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

constexpr uint16_t ANGLE_CMD = 0xFFFF;     // read 0x3FFF with parity
constexpr uint16_t ERRFL_CMD = 0x4001;     // read 0x0001 with parity

constexpr float MAX_PLAUSIBLE_RPM = 12000.0f;

constexpr float COUNTS_TO_RAD = 2.0f * PI / 16384.0f;

// =====================================================
// MPU6050 CONFIGURATION (as specified)
// =====================================================

constexpr uint8_t MPU_ADDR = 0x68;

// Defaults as specified (+/-250 deg/s, +/-2 g, alpha 0.98). At high RPM the
// vibration can clip the accelerometer and drag the angle off: then use
// 'arange 8', 'grange 500' and 'alpha 0.995' (gyro trusted for longer).
float gyroScale = 131.0f;       // LSB per deg/s
float accelScale = 16384.0f;    // LSB per g
uint16_t gyroRangeDps = 250;
uint8_t accelRangeG = 2;

float complementaryAlpha = 0.98f;

// Raw readings at or beyond this are treated as saturated
constexpr int16_t RAW_SATURATION = 32000;

// =====================================================
// FILTERS
// =====================================================

// Second-order (biquad) filter, used as notch or low-pass
struct Biquad {
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
};

constexpr float NOTCH_Q = 2.0f;
constexpr float BUTTERWORTH_Q = 0.7071f;
constexpr float IMU_RATE_HZ = 1000.0f;

// Notches on the gyro rate for the D term at 1x and 2x the rotor
// frequency (the main vibration lines)
Biquad notch1x = {1, 0, 0, 0, 0, 0, 0, 0, 0};
Biquad notch2x = {1, 0, 0, 0, 0, 0, 0, 0, 0};

// Low-pass filters against vibration (2nd-order Butterworth).
// Lower cutoff = smoother but more delay in the control loop.
float accelCutoffHz = 5.0f;     // ax, ay, az before atan2 (accel path only)
float angleCutoffHz = 10.0f;    // roll angle used by the controller
float rateCutoffHz = 20.0f;     // roll rate used by the D term

Biquad lpfAx = {1, 0, 0, 0, 0, 0, 0, 0, 0};
Biquad lpfAy = {1, 0, 0, 0, 0, 0, 0, 0, 0};
Biquad lpfAz = {1, 0, 0, 0, 0, 0, 0, 0, 0};
Biquad lpfAngle = {1, 0, 0, 0, 0, 0, 0, 0, 0};
Biquad lpfRate = {1, 0, 0, 0, 0, 0, 0, 0, 0};

// =====================================================
// SHARED MOTOR STATE (main writes, ISR reads)
// =====================================================

volatile bool motorEnabled = false;
volatile bool overspeedTrip = false;

volatile float targetThrottle = 0.0f;

// Signed cyclic amplitude in DShot units
volatile float ampCommand = 0.0f;

// Phase where positive amp gives positive roll (from the sweep)
volatile float phase0Rad = 103.0f * PI / 180.0f;

volatile float rpmFiltered = 0.0f;

volatile uint16_t throttleCommand = 0;

volatile bool encoderLost = false;

volatile uint32_t encoderErrors = 0;
volatile uint32_t encoderJumps = 0;

// =====================================================
// ISR-ONLY STATE
// =====================================================

float baseThrottle = 0.0f;

uint32_t previousFrameCycles = 0;

uint16_t previousAngle = 0;
uint32_t previousSampleCycles = 0;

bool firstReading = true;
uint8_t consecutiveRejects = 0;

float lastGoodAngleCounts = 0.0f;
uint32_t lastGoodCycles = 0;

float omegaCountsPerCycle = 0.0f;

// =====================================================
// CONTROLLER STATE (main loop)
// =====================================================

bool controlEnabled = false;

// Control sign: flip if positive amp rolls the rig the wrong way
float controlSign = 1.0f;

float targetRollDeg = 0.0f;

// Default gains and limits (set from the GUI tuning session)
float kp = 20.0f;       // DShot units per deg
float ki = 100.0f;      // DShot units per deg*s
float kd = 10.0f;       // DShot units per deg/s
float integralLimit = 800.0f;
float ampLimit = 800.0f;

// Separate, higher limit for the open-loop 'open' command
float openAmpLimit = 800.0f;

// true : closed-loop amp limited only by amax; the throttle peaks are
//        flattened at 48 / MAX_THROTTLE when base +/- amp goes past them
// false: closed-loop amp limited to the throttle headroom ('clip off')
bool allowClipping = true;

float integral = 0.0f;

float pTerm = 0.0f;
float iTerm = 0.0f;
float dTerm = 0.0f;

// =====================================================
// STEP TEST (open-loop amp step, recorded at 1 kHz)
// =====================================================

struct StepSample {
    uint32_t tUs;
    float amp;
    float roll;
    float rate;
    float rpm;
};

constexpr uint32_t STEP_MAX_SAMPLES = 20000;     // 20 s at 1 kHz

// RAM2, so the 400 KB buffer does not use fast RAM1
DMAMEM StepSample stepBuffer[STEP_MAX_SAMPLES];

enum StepState : uint8_t {
    STEP_IDLE,
    STEP_PRE,
    STEP_ON,
    STEP_POST,
    STEP_DUMP
};

StepState stepState = STEP_IDLE;

float stepAmp = 0.0f;

uint32_t stepPreUs = 0;
uint32_t stepHoldUs = 0;
uint32_t stepPostUs = 0;
uint32_t stepStartUs = 0;

uint32_t stepCount = 0;
uint32_t stepDumpIndex = 0;

uint8_t dlpfSetting = 3;

// =====================================================
// IMU STATE (main loop)
// =====================================================

volatile bool imuDataReady = false;

float gyroBiasX = 0.0f;
float rollAngle = 0.0f;
float rollOffset = 0.0f;
float gyroRollRate = 0.0f;
float gyroRateFiltered = 0.0f;

// Roll after the angle low-pass, relative to 'level'
float rollFiltered = 0.0f;

uint32_t previousImuTime = 0;
uint32_t lastImuSampleUs = 0;

bool imuOk = false;
bool gyroLooksDead = false;

// Use the accelerometer only when |a| is within this fraction of 1 g
float accelGate = 0.25f;

bool accelUsed = true;

// Last 3 raw samples for the median filter
int16_t historyAx[3], historyAy[3], historyAz[3], historyGx[3];
uint8_t historyIndex = 0;
uint8_t historyCount = 0;

// Diagnostics since the last 'imudiag'
uint32_t imuSamples = 0;
uint32_t imuErrors = 0;
uint32_t gyroSaturations = 0;
uint32_t accelSaturations = 0;
uint32_t accelGated = 0;
uint32_t medianFixes = 0;

// =====================================================
// MAIN LOOP STATE
// =====================================================

bool plotEnabled = false;

// Machine-readable 100 Hz stream for the PC GUI ('gui on')
bool guiStreamEnabled = false;

uint32_t lastPrintUs = 0;
uint32_t lastGuiUs = 0;
uint32_t lastNotchUpdateUs = 0;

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

static inline float wrapDegrees(float deg) {

    while (deg >= 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;

    return deg;
}

static inline int16_t median3(int16_t a, int16_t b, int16_t c) {

    if (a > b) {
        int16_t t = a;
        a = b;
        b = t;
    }

    if (b > c) b = c;

    return a > b ? a : b;
}

// Largest |amp| the controller may command.
// Default: keep base +/- amp inside 48 .. MAX_THROTTLE (no clipping).
// 'clip on': allow up to amax; the ISR then flattens the throttle peaks at
// MAX_THROTTLE - more moment, but less than amax suggests, more vibration
// and a small drop in mean throttle / RPM.
float maxAllowedAmp() {

    if (allowClipping) {
        return fmaxf(0.0f, ampLimit);
    }

    float headroom = fminf(targetThrottle - 48.0f, (float)MAX_THROTTLE - targetThrottle);

    return fmaxf(0.0f, fminf(ampLimit, headroom));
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

    // A higher-priority interrupt stretching one bit would
    // corrupt the frame and the ESC would drop it.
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
// AS5047P
// =====================================================

static inline bool parityOK(uint16_t frame) {
    return (__builtin_popcount(frame) & 1) == 0;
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

// Returns false for a corrupted frame
bool decodeAngle(uint16_t response, uint16_t &a) {

    if (!parityOK(response)) {

        encoderErrors++;

        return false;
    }

    if (response & 0x4000) {

        // Error flag: read ERRFL to clear it
        encoderErrors++;

        spiFrame(ERRFL_CMD);
        spiFrame(ANGLE_CMD);

        return false;
    }

    a = response & 0x3FFF;

    return true;
}

// Unwraps the angle, rejects impossible jumps, estimates speed
void updateTracking(uint16_t a, uint32_t sampleCycles) {

    if (firstReading) {

        previousAngle = a;
        previousSampleCycles = sampleCycles;

        lastGoodAngleCounts = a;
        lastGoodCycles = sampleCycles;

        omegaCountsPerCycle = 0.0f;

        firstReading = false;

        return;
    }

    int32_t delta = (int32_t)a - (int32_t)previousAngle;

    if (delta > 8191) delta -= 16384;
    if (delta < -8192) delta += 16384;

    uint32_t dt = sampleCycles - previousSampleCycles;

    if (dt == 0) return;

    // Largest physically possible move for this dt
    float maxCountsPerCycle =
        MAX_PLAUSIBLE_RPM / 60.0f * 16384.0f / (float)F_CPU_ACTUAL;

    int32_t limit = (int32_t)(maxCountsPerCycle * (float)dt) + 16;

    int32_t magnitude = delta < 0 ? -delta : delta;

    if (magnitude > limit) {

        encoderJumps++;

        // Drop isolated glitches, resync if it keeps happening
        if (++consecutiveRejects < 3) return;

        consecutiveRejects = 0;

        previousAngle = a;
        previousSampleCycles = sampleCycles;

        lastGoodAngleCounts = a;
        lastGoodCycles = sampleCycles;

        return;
    }

    consecutiveRejects = 0;

    omegaCountsPerCycle = (float)delta / (float)dt;

    float speedRpm =
        omegaCountsPerCycle * (float)F_CPU_ACTUAL * 60.0f / 16384.0f;

    rpmFiltered += 0.01f * (speedRpm - rpmFiltered);

    previousAngle = a;
    previousSampleCycles = sampleCycles;

    lastGoodAngleCounts = a;
    lastGoodCycles = sampleCycles;
}

// =====================================================
// CONTROL ISR (4 kHz)
// =====================================================

void controlISR() {

    uint32_t start = getCycles();

    // 1. Encoder. The reply is the angle latched at the last frame.
    uint32_t sampleCycles = previousFrameCycles;

    uint16_t a = 0;

    bool valid = decodeAngle(spiFrame(ANGLE_CMD), a);

    // One immediate retry on a corrupted frame
    if (!valid) {

        valid = decodeAngle(spiFrame(ANGLE_CMD), a);

        sampleCycles = start;
    }

    previousFrameCycles = getCycles();

    if (valid) {
        updateTracking(a, sampleCycles);
    }

    uint32_t now = getCycles();

    float sinceGood = (float)(now - lastGoodCycles) / (float)F_CPU_ACTUAL;

    encoderLost = firstReading || sinceGood > ENCODER_TIMEOUT_S;

    // 2. Overspeed cutoff
    if (motorEnabled && fabsf(rpmFiltered) > MAX_RPM) {

        motorEnabled = false;
        overspeedTrip = true;
    }

    // 3. Base throttle ramp
    float throttleTarget = motorEnabled ? targetThrottle : 0.0f;
    float throttleStep = THROTTLE_RAMP_PER_S / (float)LOOP_RATE_HZ;

    if (baseThrottle < throttleTarget) {
        baseThrottle = fminf(baseThrottle + throttleStep, throttleTarget);
    } else {
        baseThrottle = fmaxf(baseThrottle - throttleStep, throttleTarget);
    }

    // 4. Throttle = base + amp * cos(predicted angle - phase0)
    uint16_t command = 0;

    if (motorEnabled) {

        float value = baseThrottle;

        bool cyclicAllowed =
            !encoderLost && fabsf(rpmFiltered) > MIN_RPM_FOR_CYCLIC;

        if (cyclicAllowed) {

            float theta =
                (lastGoodAngleCounts + omegaCountsPerCycle * (float)(now - lastGoodCycles)) *
                COUNTS_TO_RAD;

            value += ampCommand * cosf(theta - phase0Rad);
        }

        value = constrain(value, 48.0f, (float)MAX_THROTTLE);

        command = (uint16_t)(value + 0.5f);
    }

    throttleCommand = command;

    // 5. DShot frame
    sendDShotFrame(command);
}

// =====================================================
// BIQUAD FILTERS (notch and low-pass)
// =====================================================

static inline void biquadPassThrough(Biquad &n) {

    n.b0 = 1.0f;
    n.b1 = n.b2 = n.a1 = n.a2 = 0.0f;
}

void notchSet(Biquad &n, float f0, float fs, float q) {

    // Pass-through when the frequency is out of a sensible range
    if (f0 < 5.0f || f0 > 0.45f * fs) {

        biquadPassThrough(n);

        return;
    }

    float w0 = 2.0f * PI * f0 / fs;
    float alpha = sinf(w0) / (2.0f * q);
    float c = cosf(w0);
    float a0 = 1.0f + alpha;

    n.b0 = 1.0f / a0;
    n.b1 = -2.0f * c / a0;
    n.b2 = 1.0f / a0;
    n.a1 = -2.0f * c / a0;
    n.a2 = (1.0f - alpha) / a0;
}

// Cutoff 0 (or out of range) = filter off
void lowpassSet(Biquad &n, float f0, float fs) {

    if (f0 <= 0.0f || f0 > 0.45f * fs) {

        biquadPassThrough(n);

        return;
    }

    float w0 = 2.0f * PI * f0 / fs;
    float alpha = sinf(w0) / (2.0f * BUTTERWORTH_Q);
    float c = cosf(w0);
    float a0 = 1.0f + alpha;

    n.b0 = (1.0f - c) * 0.5f / a0;
    n.b1 = (1.0f - c) / a0;
    n.b2 = (1.0f - c) * 0.5f / a0;
    n.a1 = -2.0f * c / a0;
    n.a2 = (1.0f - alpha) / a0;
}

// Starts the filter at a steady value (no start-up transient)
void biquadPrime(Biquad &n, float value) {

    n.x1 = n.x2 = value;
    n.y1 = n.y2 = value;
}

float biquadApply(Biquad &n, float x) {

    float y = n.b0 * x + n.b1 * n.x1 + n.b2 * n.x2 - n.a1 * n.y1 - n.a2 * n.y2;

    n.x2 = n.x1;
    n.x1 = x;
    n.y2 = n.y1;
    n.y1 = y;

    return y;
}

void updateLowpassFilters() {

    lowpassSet(lpfAx, accelCutoffHz, IMU_RATE_HZ);
    lowpassSet(lpfAy, accelCutoffHz, IMU_RATE_HZ);
    lowpassSet(lpfAz, accelCutoffHz, IMU_RATE_HZ);
    lowpassSet(lpfAngle, angleCutoffHz, IMU_RATE_HZ);
    lowpassSet(lpfRate, rateCutoffHz, IMU_RATE_HZ);
}

// Retunes both notches to the current rotor frequency
void updateNotches() {

    float rotorHz = fabsf(rpmFiltered) / 60.0f;

    notchSet(notch1x, rotorHz, IMU_RATE_HZ, NOTCH_Q);
    notchSet(notch2x, 2.0f * rotorHz, IMU_RATE_HZ, NOTCH_Q);
}

// =====================================================
// MPU6050 (configuration as specified)
// =====================================================

void writeRegister(uint8_t reg, uint8_t value) {

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

// Registers 0x3B..0x44: accel X/Y/Z (6), temperature (2), gyro X (2)
bool readMPU6050(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx) {

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);

    if (Wire.endTransmission(false) != 0) return false;

    // 10 bytes, not 8: gyro X is bytes 9-10
    if (Wire.requestFrom(MPU_ADDR, (uint8_t)10) != 10) return false;

    ax = (Wire.read() << 8) | Wire.read();
    ay = (Wire.read() << 8) | Wire.read();
    az = (Wire.read() << 8) | Wire.read();

    Wire.read();    // temperature high byte
    Wire.read();    // temperature low byte

    gx = (Wire.read() << 8) | Wire.read();

    return true;
}

void imuISR() {
    imuDataReady = true;
}

bool calibrateGyro() {

    Serial.println("Keep the rig still - calibrating gyro...");

    delay(1000);

    const int samples = 2000;

    float sum = 0.0f;
    int count = 0;

    int16_t gxMin = INT16_MAX;
    int16_t gxMax = INT16_MIN;

    uint32_t start = millis();

    while (count < samples) {

        // Do not hang forever if the INT line is not connected
        if (millis() - start > 5000) {

            Serial.println("Gyro calibration TIMEOUT - check MPU INT on pin 2");

            return false;
        }

        if (!imuDataReady) continue;

        noInterrupts();
        imuDataReady = false;
        interrupts();

        int16_t ax, ay, az, gx;

        if (readMPU6050(ax, ay, az, gx)) {

            sum += (float)gx / gyroScale;
            count++;

            if (gx < gxMin) gxMin = gx;
            if (gx > gxMax) gxMax = gx;
        }
    }

    gyroBiasX = sum / samples;

    // A working gyro always shows some noise; a constant value means
    // the register is not being read (or the gyro is dead)
    gyroLooksDead = (gxMax == gxMin);

    Serial.printf("Gyro X bias: %.4f deg/s   (raw noise %d..%d)\n", gyroBiasX, gxMin, gxMax);

    if (gyroLooksDead) {
        Serial.println("*** WARNING: gyro X reads a constant value - check the MPU6050 ***");
    }

    return true;
}

bool imuInit() {

    pinMode(MPU_INT_PIN, INPUT);

    writeRegister(0x6B, 0x01);    // wake, PLL clock
    writeRegister(0x19, 0x00);    // 1 kHz sample rate
    writeRegister(0x1A, 0x03);    // DLPF 3
    writeRegister(0x1B, 0x00);    // gyro +/-250 deg/s
    writeRegister(0x1C, 0x00);    // accel +/-2 g
    writeRegister(0x37, 0x00);    // INT active high
    writeRegister(0x38, 0x01);    // data-ready interrupt

    dlpfSetting = 3;

    attachInterrupt(digitalPinToInterrupt(MPU_INT_PIN), imuISR, RISING);

    delay(100);

    if (!calibrateGyro()) return false;

    updateLowpassFilters();

    int16_t ax, ay, az, gx;

    if (readMPU6050(ax, ay, az, gx)) {

        float axG = (float)ax / accelScale;
        float ayG = (float)ay / accelScale;
        float azG = (float)az / accelScale;

        rollAngle = atan2f(ayG, azG) * 180.0f / PI;

        // Start every filter at the current value
        biquadPrime(lpfAx, axG);
        biquadPrime(lpfAy, ayG);
        biquadPrime(lpfAz, azG);
        biquadPrime(lpfAngle, rollAngle - rollOffset);
        biquadPrime(lpfRate, 0.0f);

        rollFiltered = rollAngle - rollOffset;
    }

    previousImuTime = micros();
    lastImuSampleUs = previousImuTime;

    return true;
}

// =====================================================
// ROLL ESTIMATE + CONTROLLER (1 kHz, main loop)
// =====================================================

void stopMotor(const char *reason) {

    motorEnabled = false;
    controlEnabled = false;
    ampCommand = 0.0f;
    integral = 0.0f;

    Serial.printf("\n*** %s - motor stopped ***\n", reason);
}

void serviceImu() {

    if (!imuDataReady) return;

    noInterrupts();
    imuDataReady = false;
    interrupts();

    int16_t ax, ay, az, gx;

    if (!readMPU6050(ax, ay, az, gx)) {

        imuErrors++;

        return;
    }

    imuSamples++;

    if (abs(gx) >= RAW_SATURATION) gyroSaturations++;

    if (abs(ax) >= RAW_SATURATION || abs(ay) >= RAW_SATURATION || abs(az) >= RAW_SATURATION) {
        accelSaturations++;
    }

    // Median of the last 3 raw samples: a single bad read is replaced
    // by its neighbours (1 ms extra delay)
    historyAx[historyIndex] = ax;
    historyAy[historyIndex] = ay;
    historyAz[historyIndex] = az;
    historyGx[historyIndex] = gx;

    historyIndex = (historyIndex + 1) % 3;

    if (historyCount < 3) historyCount++;

    if (historyCount == 3) {

        int16_t mAx = median3(historyAx[0], historyAx[1], historyAx[2]);
        int16_t mAy = median3(historyAy[0], historyAy[1], historyAy[2]);
        int16_t mAz = median3(historyAz[0], historyAz[1], historyAz[2]);
        int16_t mGx = median3(historyGx[0], historyGx[1], historyGx[2]);

        // Count a fix when the median moved a sample by > 5 deg/s or > 0.1 g
        int32_t gyroStep = (int32_t)(5.0f * gyroScale);
        int32_t accelStep = (int32_t)(0.1f * accelScale);

        if (abs(mGx - gx) > gyroStep || abs(mAy - ay) > accelStep || abs(mAz - az) > accelStep) {
            medianFixes++;
        }

        ax = mAx;
        ay = mAy;
        az = mAz;
        gx = mGx;
    }

    uint32_t now = micros();

    float dt = (now - previousImuTime) * 1.0e-6f;

    previousImuTime = now;
    lastImuSampleUs = now;

    if (dt <= 0.0f || dt > 0.01f) return;

    // Accelerometer, low-passed so rotor vibration does not shake it
    float axG = biquadApply(lpfAx, (float)ax / accelScale);
    float ayG = biquadApply(lpfAy, (float)ay / accelScale);
    float azG = biquadApply(lpfAz, (float)az / accelScale);

    float accelRoll = atan2f(ayG, azG) * 180.0f / PI;

    // Only trust the accelerometer when it measures about 1 g; during a
    // shock it measures the shock, not gravity
    float accelMagnitude = sqrtf(axG * axG + ayG * ayG + azG * azG);

    accelUsed = fabsf(accelMagnitude - 1.0f) <= accelGate;

    if (!accelUsed) accelGated++;

    gyroRollRate = (float)gx / gyroScale - gyroBiasX;

    // Complementary filter (as specified), gyro only while gated
    float gyroPrediction = rollAngle + gyroRollRate * dt;

    if (accelUsed) {
        rollAngle = complementaryAlpha * gyroPrediction + (1.0f - complementaryAlpha) * accelRoll;
    } else {
        rollAngle = gyroPrediction;
    }

    // Angle for the controller, low-passed against vibration
    rollFiltered = biquadApply(lpfAngle, rollAngle - rollOffset);

    // Rate for the D term: 1x and 2x rotor lines removed, then low-passed
    gyroRateFiltered =
        biquadApply(lpfRate, biquadApply(notch2x, biquadApply(notch1x, gyroRollRate)));

    // Step test: record the unfiltered roll (the plant output)
    if ((stepState == STEP_PRE || stepState == STEP_ON || stepState == STEP_POST) &&
        stepCount < STEP_MAX_SAMPLES) {

        StepSample &s = stepBuffer[stepCount++];

        s.tUs = now - stepStartUs;
        s.amp = ampCommand;
        s.roll = rollAngle - rollOffset;
        s.rate = gyroRollRate;
        s.rpm = rpmFiltered;
    }

    // ---------------- PID ----------------

    float error = targetRollDeg - rollFiltered;

    if (!(controlEnabled && motorEnabled)) {

        integral = 0.0f;
        pTerm = iTerm = dTerm = 0.0f;

        return;
    }

    float limit = maxAllowedAmp();

    pTerm = kp * error;

    // Derivative on measurement: no kick when the target changes
    dTerm = -kd * gyroRateFiltered;

    float unsaturated = pTerm + integral + dTerm;

    // Anti-windup: only integrate when not pushing further into saturation
    bool saturated = fabsf(unsaturated) >= limit;
    bool reducesSaturation = (unsaturated > 0.0f) != (error > 0.0f);

    if (!saturated || reducesSaturation) {

        integral += ki * error * dt;

        integral = constrain(integral, -integralLimit, integralLimit);
    }

    iTerm = integral;

    float output = constrain(pTerm + iTerm + dTerm, -limit, limit);

    ampCommand = controlSign * output;
}

// =====================================================
// SAFETY
// =====================================================

void checkSafety() {

    if (overspeedTrip) {

        overspeedTrip = false;

        stopMotor("OVERSPEED");
    }

    if (!motorEnabled) return;

    if (fabsf(rollFiltered) > ROLL_LIMIT_DEG) {
        stopMotor("ROLL LIMIT");
    }

    if ((uint32_t)(micros() - lastImuSampleUs) > IMU_TIMEOUT_US) {
        stopMotor("IMU TIMEOUT");
    }
}

// =====================================================
// STEP TEST STATE MACHINE
// =====================================================

void abortStepTest(const char *reason) {

    if (stepState == STEP_IDLE) return;

    stepState = STEP_IDLE;
    ampCommand = 0.0f;

    Serial.printf("\nSTEP_ABORTED (%s)\n", reason);
}

void startStepTest(float amp, float holdS, float preS, float postS) {

    if (!motorEnabled) {
        Serial.println("Start the motor first: 'throttle N'");
        return;
    }

    if (encoderLost || fabsf(rpmFiltered) < MIN_RPM_FOR_CYCLIC) {
        Serial.println("Rotor not up to speed / encoder not tracking");
        return;
    }

    if (fabsf(amp) > openAmpLimit) {
        Serial.printf("Step amp must be within +/-%.0f (omax)\n", openAmpLimit);
        return;
    }

    float total = preS + holdS + postS;

    if (preS < 0.2f || holdS < 0.5f || postS < 0.5f ||
        total * 1000.0f > (float)STEP_MAX_SAMPLES * 0.95f) {

        Serial.printf("Need pre >= 0.2, hold >= 0.5, post >= 0.5 s, total <= %.0f s\n",
                      STEP_MAX_SAMPLES * 0.95f / 1000.0f);
        return;
    }

    controlEnabled = false;
    integral = 0.0f;
    ampCommand = 0.0f;

    stepAmp = amp;
    stepPreUs = (uint32_t)(preS * 1e6f);
    stepHoldUs = (uint32_t)(holdS * 1e6f);
    stepPostUs = (uint32_t)(postS * 1e6f);

    stepCount = 0;
    stepStartUs = micros();
    stepState = STEP_PRE;

    Serial.printf("Step test: amp %.0f, pre %.1f s, hold %.1f s, post %.1f s (control OFF)\n",
                  amp, preS, holdS, postS);
}

void updateStepTest() {

    if (stepState == STEP_IDLE) return;

    if (stepState != STEP_DUMP && !motorEnabled) {
        abortStepTest("motor stopped");
        return;
    }

    uint32_t t = micros() - stepStartUs;

    if (stepState == STEP_PRE) {

        ampCommand = 0.0f;

        if (t >= stepPreUs) {

            ampCommand = stepAmp;
            stepState = STEP_ON;
        }
    }

    else if (stepState == STEP_ON) {

        if (t >= stepPreUs + stepHoldUs) {

            ampCommand = 0.0f;
            stepState = STEP_POST;
        }
    }

    else if (stepState == STEP_POST) {

        if (t >= stepPreUs + stepHoldUs + stepPostUs) {

            ampCommand = 0.0f;
            stepState = STEP_DUMP;
            stepDumpIndex = 0;

            Serial.printf("\nSTEP_BEGIN,amp=%.1f,base=%.0f,phase0=%.1f,rpm=%.0f,"
                          "dlpf=%u,acclpf=%.1f,anglpf=%.1f,ratelpf=%.1f,"
                          "kp=%.4f,ki=%.4f,kd=%.4f,amax=%.0f,sign=%.0f,maxthr=%u,samples=%lu\n",
                          stepAmp, targetThrottle, phase0Rad * 180.0f / PI, rpmFiltered,
                          dlpfSetting, accelCutoffHz, angleCutoffHz, rateCutoffHz,
                          kp, ki, kd, ampLimit, controlSign, MAX_THROTTLE, stepCount);

            Serial.println("t_s,amp,roll_deg,rate_dps,rpm");
        }
    }

    else if (stepState == STEP_DUMP) {

        // A few rows per pass so the IMU and safety keep running
        for (int i = 0; i < 25 && stepDumpIndex < stepCount; i++, stepDumpIndex++) {

            const StepSample &s = stepBuffer[stepDumpIndex];

            Serial.printf("%.4f,%.1f,%.4f,%.3f,%.0f\n",
                          s.tUs * 1e-6f, s.amp, s.roll, s.rate, s.rpm);
        }

        if (stepDumpIndex >= stepCount) {

            Serial.println("STEP_END");

            stepState = STEP_IDLE;
        }
    }
}

// =====================================================
// IMU DIAGNOSTICS
// =====================================================

void printImuDiagnostics() {

    // Machine-readable line for the GUI, then a readable one
    Serial.printf("I,%lu,%lu,%lu,%lu,%lu,%lu,%.4f,%d\n",
                  imuSamples, imuErrors, gyroSaturations, accelSaturations,
                  accelGated, medianFixes, gyroBiasX, gyroLooksDead ? 1 : 0);

    Serial.printf("IMU since last check: %lu samples, %lu I2C errors, %lu gyro saturated, "
                  "%lu accel saturated, %lu accel gated, %lu median fixes, gyro bias %.4f%s\n",
                  imuSamples, imuErrors, gyroSaturations, accelSaturations,
                  accelGated, medianFixes, gyroBiasX,
                  gyroLooksDead ? "  GYRO LOOKS DEAD" : "");

    imuSamples = imuErrors = gyroSaturations = accelSaturations = 0;
    accelGated = medianFixes = 0;
}

// =====================================================
// STATUS AND HELP
// =====================================================

void printStatus() {

    Serial.println();
    Serial.println("========== STATUS ==========");

    Serial.printf("Motor: %s   control: %s   sign: %+.0f\n",
                  motorEnabled ? "RUNNING" : "STOPPED",
                  controlEnabled ? "ON" : "OFF",
                  controlSign);

    Serial.printf("Base: %.0f   RPM: %.0f   phase0: %.1f deg\n",
                  targetThrottle, rpmFiltered, phase0Rad * 180.0f / PI);

    Serial.printf("Roll: %.2f deg (raw %.2f)   target: %.2f   rate: %.1f deg/s\n",
                  rollFiltered, rollAngle - rollOffset, targetRollDeg, gyroRateFiltered);

    Serial.printf("Low-pass: accel %.1f Hz   angle %.1f Hz   rate %.1f Hz   (0 = off)   DLPF %u\n",
                  accelCutoffHz, angleCutoffHz, rateCutoffHz, dlpfSetting);

    Serial.printf("Accel gate: +/-%.2f g   accel used now: %s\n",
                  accelGate, accelUsed ? "yes" : "no");

    Serial.printf("IMU: alpha %.4f   accel +/-%u g   gyro +/-%u deg/s\n",
                  complementaryAlpha, accelRangeG, gyroRangeDps);

    Serial.printf("Amp: %.1f   (closed-loop limit %.0f, allowed now %.0f, open-loop limit %.0f, clipping %s)\n",
                  ampCommand, ampLimit, maxAllowedAmp(), openAmpLimit,
                  allowClipping ? "ALLOWED" : "off");

    Serial.printf("Gains: kp %.3f   ki %.3f   kd %.3f   ilim %.0f\n",
                  kp, ki, kd, integralLimit);

    Serial.printf("P %.1f   I %.1f   D %.1f\n", pTerm, iTerm, dTerm);

    Serial.printf("Encoder errors %lu   jumps %lu   lost: %s\n",
                  encoderErrors, encoderJumps, encoderLost ? "YES" : "no");

    Serial.println("============================");
}

void printHelp() {

    Serial.println();
    Serial.println("COMMANDS:");
    Serial.printf ("throttle 600   - Base throttle, starts motor (48 - %u)\n", MAX_THROTTLE);
    Serial.println("stop           - Motor off immediately");
    Serial.println("open 150       - Open-loop amp (control off), for the sign check");
    Serial.println("omax 800       - Open-loop amp limit (default 800)");
    Serial.println("step 150 3 1 3 - Open-loop step: amp, hold s, pre s, post s; prints CSV");
    Serial.println("ctrl on | off  - Closed-loop roll control");
    Serial.printf ("target 5       - Roll setpoint in deg (+/-%.0f)\n", MAX_TARGET_DEG);
    Serial.println("phase0 103     - Phase for positive roll (from the sweep)");
    Serial.println("flip           - Reverse control direction");
    Serial.println("kp 20 | ki 100 | kd 10");
    Serial.println("ilim 800       - Integral limit (DShot units)");
    Serial.println("amax 800       - Max cyclic amplitude (closed loop)");
    Serial.println("clip on | off  - on (default): amp up to amax, throttle peaks clipped;");
    Serial.println("                 off: amp limited to the throttle headroom");
    Serial.println("level          - Set current roll as 0 deg (motor off)");
    Serial.println("gyrocal        - Recalibrate gyro bias (motor off, rig still)");
    Serial.println("imudiag        - IMU error / saturation counters (then reset)");
    Serial.println("agate 0.25     - Use accel only within +/- this many g of 1 g (0 = always)");
    Serial.println("alpha 0.98     - Complementary filter gyro weight (0.995 for high vibration)");
    Serial.println("arange 2       - Accel range 2 / 4 / 8 / 16 g");
    Serial.println("grange 250     - Gyro range 250 / 500 / 1000 / 2000 deg/s");
    Serial.println("acclpf 5       - Accel low-pass cutoff Hz (0 = off)");
    Serial.println("anglpf 10      - Roll angle low-pass cutoff Hz (0 = off)");
    Serial.println("ratelpf 20     - Roll rate (D term) low-pass cutoff Hz (0 = off)");
    Serial.println("dlpf 3         - MPU6050 hardware filter 1-6 (default 3 = 42 Hz)");
    Serial.println("plot on | off  - Roll, target, amp/10, RPM/100 to the plotter");
    Serial.println("gui on | off   - 100 Hz data stream for the PC GUI");
    Serial.println("params         - Print all settings on one line (for the GUI)");
    Serial.println("status / help");
    Serial.printf ("Safety: stops above %.0f RPM, %.0f deg roll, or IMU timeout.\n",
                   MAX_RPM, ROLL_LIMIT_DEG);
    Serial.println();
}

// =====================================================
// SERIAL COMMAND PROCESSOR
// =====================================================

void processCommand(char *cmd) {

    char *command = strtok(cmd, " ");
    char *argument = strtok(NULL, " ");

    if (command == NULL) return;

    float value = argument != NULL ? atof(argument) : 0.0f;

    // Any command during a running step test cancels the test,
    // except the read-only / display ones
    bool readOnly =
        strcmp(command, "params") == 0 || strcmp(command, "status") == 0 ||
        strcmp(command, "gui") == 0 || strcmp(command, "plot") == 0 ||
        strcmp(command, "help") == 0 || strcmp(command, "imudiag") == 0;

    if (!readOnly &&
        (stepState == STEP_PRE || stepState == STEP_ON || stepState == STEP_POST)) {
        abortStepTest("command received");
    }

    if (strcmp(command, "step") == 0 && argument != NULL) {

        char *holdArg = strtok(NULL, " ");
        char *preArg = strtok(NULL, " ");
        char *postArg = strtok(NULL, " ");

        float holdS = holdArg != NULL ? atof(holdArg) : 3.0f;
        float preS = preArg != NULL ? atof(preArg) : 1.0f;
        float postS = postArg != NULL ? atof(postArg) : 3.0f;

        startStepTest(value, holdS, preS, postS);
    }

    else if (strcmp(command, "throttle") == 0 && argument != NULL) {

        if (value < 48.0f || value > (float)MAX_THROTTLE) {
            Serial.printf("Throttle must be 48 - %u\n", MAX_THROTTLE);
            return;
        }

        if (!imuOk) {
            Serial.println("IMU not ready - refusing to start");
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
        controlEnabled = false;
        ampCommand = 0.0f;
        integral = 0.0f;

        Serial.println("Motor STOPPED");
    }

    else if (strcmp(command, "open") == 0 && argument != NULL) {

        controlEnabled = false;

        ampCommand = constrain(value, -openAmpLimit, openAmpLimit);

        Serial.printf("Open-loop amp -> %.0f (control OFF)\n", ampCommand);

        // The ISR clamps to 48 .. MAX_THROTTLE, so a too-large amp is safe
        // but the wave is clipped flat (less moment, more vibration)
        float amp = fabsf(ampCommand);

        if (targetThrottle - amp < 48.0f || targetThrottle + amp > (float)MAX_THROTTLE) {

            float lowBase = 48.0f + amp;
            float highBase = (float)MAX_THROTTLE - amp;

            if (lowBase <= highBase) {
                Serial.printf("Note: wave clips at this base. Unclipped needs base %.0f - %.0f\n",
                              lowBase, highBase);
            } else {
                Serial.println("Note: wave clips at any base with this amp");
            }
        }
    }

    else if (strcmp(command, "omax") == 0 && argument != NULL) {

        openAmpLimit = constrain(value, 0.0f, (float)MAX_THROTTLE);

        Serial.printf("Open-loop amp limit -> %.0f\n", openAmpLimit);
    }

    else if (strcmp(command, "ctrl") == 0 && argument != NULL) {

        if (strcmp(argument, "on") == 0) {

            if (!motorEnabled) {
                Serial.println("Start the motor first");
                return;
            }

            integral = 0.0f;
            controlEnabled = true;

            Serial.println("Closed-loop control ON");

        } else {

            controlEnabled = false;
            ampCommand = 0.0f;
            integral = 0.0f;

            Serial.println("Closed-loop control OFF (amp 0)");
        }
    }

    else if (strcmp(command, "target") == 0 && argument != NULL) {

        targetRollDeg = constrain(value, -MAX_TARGET_DEG, MAX_TARGET_DEG);

        Serial.printf("Target roll -> %.1f deg\n", targetRollDeg);
    }

    else if (strcmp(command, "phase0") == 0 && argument != NULL) {

        phase0Rad = wrapDegrees(value) * PI / 180.0f;

        Serial.printf("phase0 -> %.1f deg\n", phase0Rad * 180.0f / PI);
    }

    else if (strcmp(command, "flip") == 0) {

        controlSign = -controlSign;
        integral = 0.0f;

        Serial.printf("Control sign -> %+.0f\n", controlSign);
    }

    else if (strcmp(command, "kp") == 0 && argument != NULL) {

        kp = fmaxf(0.0f, value);

        Serial.printf("kp -> %.3f\n", kp);
    }

    else if (strcmp(command, "ki") == 0 && argument != NULL) {

        ki = fmaxf(0.0f, value);
        integral = 0.0f;

        Serial.printf("ki -> %.3f (integral reset)\n", ki);
    }

    else if (strcmp(command, "kd") == 0 && argument != NULL) {

        kd = fmaxf(0.0f, value);

        Serial.printf("kd -> %.3f\n", kd);
    }

    else if (strcmp(command, "ilim") == 0 && argument != NULL) {

        integralLimit = fmaxf(0.0f, value);

        Serial.printf("Integral limit -> %.0f\n", integralLimit);
    }

    else if (strcmp(command, "amax") == 0 && argument != NULL) {

        ampLimit = fmaxf(0.0f, value);

        Serial.printf("Max amp -> %.0f (allowed now %.0f)\n", ampLimit, maxAllowedAmp());
    }

    else if (strcmp(command, "clip") == 0 && argument != NULL) {

        allowClipping = strcmp(argument, "on") == 0;

        float headroom = fminf(targetThrottle - 48.0f, (float)MAX_THROTTLE - targetThrottle);

        Serial.printf("Clipping %s: closed-loop amp limit now %.0f (headroom at base %.0f is %.0f)\n",
                      allowClipping ? "ALLOWED" : "off", maxAllowedAmp(), targetThrottle,
                      fmaxf(0.0f, headroom));
    }

    else if (strcmp(command, "level") == 0) {

        if (motorEnabled) {
            Serial.println("Stop the motor first");
            return;
        }

        rollOffset = rollAngle;

        biquadPrime(lpfAngle, 0.0f);
        rollFiltered = 0.0f;

        Serial.printf("Level set (offset %.2f deg)\n", rollOffset);
    }

    else if (strcmp(command, "gyrocal") == 0) {

        if (motorEnabled) {
            Serial.println("Stop the motor first");
            return;
        }

        if (calibrateGyro()) {
            Serial.println("Gyro recalibrated");
        }
    }

    else if (strcmp(command, "imudiag") == 0) {

        printImuDiagnostics();
    }

    else if (strcmp(command, "alpha") == 0 && argument != NULL) {

        // Complementary filter weight on the gyro. Higher = the accelerometer
        // corrects more slowly (time constant ~ 1 ms / (1 - alpha)).
        if (value < 0.9f || value > 0.9999f) {
            Serial.println("alpha must be 0.9 - 0.9999 (0.98 = 50 ms, 0.995 = 0.2 s, 0.998 = 0.5 s)");
            return;
        }

        complementaryAlpha = value;

        Serial.printf("alpha -> %.4f (accel correction time constant %.2f s)\n",
                      complementaryAlpha, 0.001f / (1.0f - complementaryAlpha));
    }

    else if (strcmp(command, "arange") == 0 && argument != NULL) {

        int g = atoi(argument);

        uint8_t reg;
        float scale;

        if (g == 2)       { reg = 0x00; scale = 16384.0f; }
        else if (g == 4)  { reg = 0x08; scale = 8192.0f; }
        else if (g == 8)  { reg = 0x10; scale = 4096.0f; }
        else if (g == 16) { reg = 0x18; scale = 2048.0f; }
        else {
            Serial.println("arange must be 2, 4, 8 or 16 (g)");
            return;
        }

        writeRegister(0x1C, reg);

        accelScale = scale;
        accelRangeG = (uint8_t)g;

        Serial.printf("Accel range -> +/-%d g\n", g);
    }

    else if (strcmp(command, "grange") == 0 && argument != NULL) {

        int dps = atoi(argument);

        uint8_t reg;
        float scale;

        if (dps == 250)       { reg = 0x00; scale = 131.0f; }
        else if (dps == 500)  { reg = 0x08; scale = 65.5f; }
        else if (dps == 1000) { reg = 0x10; scale = 32.8f; }
        else if (dps == 2000) { reg = 0x18; scale = 16.4f; }
        else {
            Serial.println("grange must be 250, 500, 1000 or 2000 (deg/s)");
            return;
        }

        writeRegister(0x1B, reg);

        // The bias is stored in deg/s, so it stays valid across ranges
        gyroScale = scale;
        gyroRangeDps = (uint16_t)dps;

        Serial.printf("Gyro range -> +/-%d deg/s\n", dps);
    }

    else if (strcmp(command, "agate") == 0 && argument != NULL) {

        // 0 = always use the accelerometer (no gating)
        accelGate = value <= 0.0f ? 100.0f : constrain(value, 0.05f, 2.0f);

        Serial.printf("Accel gate -> %s\n",
                      value <= 0.0f ? "off (always use accel)" : argument);
    }

    else if ((strcmp(command, "acclpf") == 0 ||
              strcmp(command, "anglpf") == 0 ||
              strcmp(command, "ratelpf") == 0) && argument != NULL) {

        float cutoff = constrain(value, 0.0f, 0.45f * IMU_RATE_HZ);

        if (strcmp(command, "acclpf") == 0) accelCutoffHz = cutoff;
        else if (strcmp(command, "anglpf") == 0) angleCutoffHz = cutoff;
        else rateCutoffHz = cutoff;

        updateLowpassFilters();

        Serial.printf("Low-pass: accel %.1f Hz   angle %.1f Hz   rate %.1f Hz   (0 = off)\n",
                      accelCutoffHz, angleCutoffHz, rateCutoffHz);
    }

    else if (strcmp(command, "dlpf") == 0 && argument != NULL) {

        // MPU6050 hardware filter (register 0x1A). 0 and 7 are not
        // allowed: they switch the gyro to 8 kHz output.
        int setting = atoi(argument);

        if (setting < 1 || setting > 6) {
            Serial.println("dlpf must be 1 - 6 (1=188 Hz, 2=98, 3=42, 4=20, 5=10, 6=5)");
            return;
        }

        writeRegister(0x1A, (uint8_t)setting);

        dlpfSetting = (uint8_t)setting;

        static const char *bandwidth[] = {"", "188", "98", "42", "20", "10", "5"};

        Serial.printf("MPU6050 DLPF -> %d (gyro ~%s Hz)\n", setting, bandwidth[setting]);
    }

    else if (strcmp(command, "plot") == 0 && argument != NULL) {

        plotEnabled = strcmp(argument, "on") == 0;
    }

    else if (strcmp(command, "gui") == 0 && argument != NULL) {

        guiStreamEnabled = strcmp(argument, "on") == 0;
    }

    else if (strcmp(command, "params") == 0) {

        // One line with every setting, for the PC GUI
        Serial.printf("P,%.4f,%.4f,%.4f,%.1f,%.1f,%.1f,%.2f,%.2f,%.1f,%.1f,%.1f,%u,%.0f,%.0f,%d,%d,%u,%.2f,%d,%.4f,%u,%u,%d\n",
                      kp, ki, kd, integralLimit, ampLimit, openAmpLimit,
                      phase0Rad * 180.0f / PI, targetRollDeg,
                      accelCutoffHz, angleCutoffHz, rateCutoffHz, dlpfSetting,
                      controlSign, targetThrottle,
                      motorEnabled ? 1 : 0, controlEnabled ? 1 : 0, MAX_THROTTLE,
                      accelGate > 10.0f ? 0.0f : accelGate, gyroLooksDead ? 1 : 0,
                      complementaryAlpha, accelRangeG, gyroRangeDps, allowClipping ? 1 : 0);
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

    // Motor ISR starts first so the ESC sees zero throttle and arms
    controlTimer.begin(controlISR, 1000000UL / LOOP_RATE_HZ);
    controlTimer.priority(32);

    delay(3000);

    Serial.println("Teensy 4.1 closed-loop roll control (gyro read fixed: 10 bytes)");

    imuOk = imuInit();

    if (!imuOk) {
        Serial.println("IMU init FAILED - motor will not start");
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

    updateStepTest();

    uint32_t now = micros();

    // Retune the notches to the rotor speed every 50 ms
    if ((uint32_t)(now - lastNotchUpdateUs) >= 50000) {

        lastNotchUpdateUs = now;

        updateNotches();
    }

    // GUI stream: D,ms,roll,rollRaw,target,amp,rpm,rate,motor,ctrl,accelUsed
    // (paused while a step test is being printed)
    if (guiStreamEnabled && stepState != STEP_DUMP &&
        (uint32_t)(now - lastGuiUs) >= 10000) {

        lastGuiUs = now;

        Serial.printf("D,%lu,%.3f,%.3f,%.2f,%.1f,%.0f,%.2f,%d,%d,%d\n",
                      millis(), rollFiltered, rollAngle - rollOffset, targetRollDeg,
                      ampCommand, rpmFiltered, gyroRateFiltered,
                      motorEnabled ? 1 : 0, controlEnabled ? 1 : 0, accelUsed ? 1 : 0);
    }

    if (plotEnabled && (uint32_t)(now - lastPrintUs) >= 20000) {

        lastPrintUs = now;

        Serial.print("Roll:");
        Serial.print(rollFiltered, 2);

        Serial.print("\tRollRaw:");
        Serial.print(rollAngle - rollOffset, 2);

        Serial.print("\tTarget:");
        Serial.print(targetRollDeg, 1);

        Serial.print("\tAmp/10:");
        Serial.print(ampCommand / 10.0f, 1);

        Serial.print("\tRate:");
        Serial.print(gyroRateFiltered, 1);

        Serial.print("\tRPM/100:");
        Serial.println(rpmFiltered / 100.0f, 1);
    }
}
