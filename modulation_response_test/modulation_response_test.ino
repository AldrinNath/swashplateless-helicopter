#include <Arduino.h>
#include <SPI.h>
#include <IntervalTimer.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// =====================================================
// MODULATION RESPONSE TEST
//
// Answers: "if we command a throttle sine of amplitude A,
// does the motor follow it, and how does that change with
// A and with frequency?"  Everything is measured with the
// AS5047P encoder.
//
//   ampsweep  - once-per-rev modulation (the swashplateless
//               signal) at increasing amplitude:
//               threshold, linearity, saturation, distortion
//   bode      - time-based sine at fixed amplitude, stepped
//               frequency: how fast the motor can follow
//
// For every point it reports the speed ripple, the phase
// lag, the hub angle wobble (what swings the blades) and
// the hub acceleration per throttle unit (= torque gain).
// =====================================================

// =====================================================
// PIN CONFIGURATION
// =====================================================

constexpr uint8_t ESC_PIN = 9;
constexpr uint8_t AS5047_CS = 10;

// =====================================================
// SAFETY LIMITS
// =====================================================

constexpr uint16_t MAX_TEST_THROTTLE = 900;

// Blades are rated for 2500 RPM
constexpr float MAX_RPM = 2300.0f;

constexpr float THROTTLE_RAMP_PER_S = 400.0f;
constexpr float AMP_RAMP_PER_S = 200.0f;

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

constexpr uint32_t PRINT_RATE_US = 20000;   // 50 Hz

// =====================================================
// THROTTLE PARAMETERS (written by main, read by ISR)
// =====================================================

enum Mode : uint8_t {
    MODE_CONST,
    MODE_REV,     // base + amp * cos(rotor angle - phase)
    MODE_SINE     // base + amp * cos(2*pi*f*t)
};

volatile Mode mode = MODE_CONST;

volatile bool motorEnabled = false;
volatile bool overspeedTrip = false;

volatile float targetThrottle = 300.0f;
volatile float targetAmplitude = 0.0f;
volatile float phaseRad = 0.0f;
volatile float sineFrequency = 10.0f;

// =====================================================
// ISR STATE
// =====================================================

float baseThrottle = 0.0f;
float sinePhase = 0.0f;

volatile float amplitudeNow = 0.0f;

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
uint32_t speedMidCycles = 0;

volatile float rpmFiltered = 0.0f;

volatile uint32_t encoderErrors = 0;
volatile uint32_t encoderJumps = 0;

// =====================================================
// MEASUREMENT ACCUMULATORS
// =====================================================

// Every signal is correlated against a reference phase:
//   REV / CONST: rotor angle      SINE: sine generator phase
struct Measurement {
    uint32_t throttleN;
    uint32_t clampN;
    double throttleSum;
    double throttleCos;
    double throttleSin;
    double throttleRefCos;
    double throttleRefSin;

    uint32_t speedN;
    double speedSum;
    double speedCos;
    double speedSin;
    double speedRefCos;
    double speedRefSin;

    // Second harmonic, for distortion
    double speedCos2;
    double speedSin2;
    double speedRefCos2;
    double speedRefSin2;
};

volatile bool measuring = false;

Measurement meas;

// One measured point
struct Result {
    float meanRpm;
    float throttleAmp;
    float throttlePhase;   // deg
    float speedA;          // 1st harmonic cos, RPM
    float speedB;          // 1st harmonic sin, RPM
    float speed2Amp;       // 2nd harmonic, RPM
    float clampPercent;
};

// Derived quantities for one point, after baseline removal
struct Response {
    float rippleRpm;        // 1st harmonic speed amplitude
    float lagDeg;           // speed peak after throttle peak
    float lagMs;
    float gainRpm;          // RPM ripple per throttle unit
    float hubDeg;           // hub angle wobble, +/- deg
    float accelGain;        // hub acceleration per throttle unit, rad/s^2
    float distortion;       // 2nd / 1st harmonic, %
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

static inline float wrapDegrees(float deg) {

    while (deg >= 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;

    return deg;
}

static inline float radToDeg(float rad) {
    return rad * 180.0f / PI;
}

const char *modeName(Mode m) {

    if (m == MODE_REV) return "rev";
    if (m == MODE_SINE) return "sine";

    return "const";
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

    speedMidCycles = previousSampleCycles + dt / 2;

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

    float ampTarget = (motorEnabled && mode != MODE_CONST) ? targetAmplitude : 0.0f;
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

    // 4. Reference phase
    uint32_t commandCycles = getCycles();

    float thetaCmd = predictedAngleRad(commandCycles);

    float sineStep = 2.0f * PI * sineFrequency / (float)LOOP_RATE_HZ;

    sinePhase += sineStep;

    if (sinePhase > 2.0f * PI) {
        sinePhase -= 2.0f * PI;
    }

    float throttleRef;

    if (mode == MODE_SINE) {
        throttleRef = sinePhase;
    } else {
        throttleRef = thetaCmd - (mode == MODE_REV ? phaseRad : 0.0f);
    }

    // 5. Throttle command
    uint16_t command = 0;
    bool clamped = false;

    if (motorEnabled) {

        float value = baseThrottle;

        if (mode != MODE_CONST) {
            value += amp * cosf(throttleRef);
        }

        if (value < 48.0f || value > (float)MAX_TEST_THROTTLE) {
            clamped = true;
        }

        value = constrain(value, 48.0f, (float)MAX_TEST_THROTTLE);

        command = (uint16_t)(value + 0.5f);
    }

    throttleCommand = command;

    // 6. DShot frame
    sendDShotFrame(command);

    // Measurement
    if (measuring) {

        float c = cosf(throttleRef);
        float s = sinf(throttleRef);

        meas.throttleN++;
        meas.throttleSum += command;
        meas.throttleCos += command * c;
        meas.throttleSin += command * s;
        meas.throttleRefCos += c;
        meas.throttleRefSin += s;

        if (clamped) {
            meas.clampN++;
        }

        if (speedValid) {

            // Reference phase at the moment the speed sample was taken
            float speedRef;

            if (mode == MODE_SINE) {

                float back = (float)(commandCycles - speedMidCycles) / (float)F_CPU_ACTUAL;

                speedRef = sinePhase - 2.0f * PI * sineFrequency * back;

            } else {

                speedRef = thetaMidRad - (mode == MODE_REV ? phaseRad : 0.0f);
            }

            c = cosf(speedRef);
            s = sinf(speedRef);

            float c2 = cosf(2.0f * speedRef);
            float s2 = sinf(2.0f * speedRef);

            meas.speedN++;
            meas.speedSum += speedRpm;
            meas.speedCos += speedRpm * c;
            meas.speedSin += speedRpm * s;
            meas.speedRefCos += c;
            meas.speedRefSin += s;
            meas.speedCos2 += speedRpm * c2;
            meas.speedSin2 += speedRpm * s2;
            meas.speedRefCos2 += c2;
            meas.speedRefSin2 += s2;
        }
    }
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

    return true;
}

// Returns false if aborted (key press or overspeed)
bool waitServicing(float seconds) {

    uint32_t start = millis();

    while ((uint32_t)(millis() - start) < (uint32_t)(seconds * 1000.0f)) {

        if (!checkSafety()) return false;

        if (Serial.available()) {

            motorEnabled = false;

            while (Serial.available()) {
                Serial.read();
            }

            Serial.println("\nABORTED - motor stopped");

            return false;
        }
    }

    return checkSafety();
}

// =====================================================
// MEASUREMENT
// =====================================================

// Measures for N seconds and extracts mean, 1st and 2nd harmonic.
// The mean is removed before correlating so it cannot leak.
bool measurePoint(float seconds, Result &r) {

    __disable_irq();

    memset(&meas, 0, sizeof(meas));

    measuring = true;

    __enable_irq();

    bool completed = waitServicing(seconds);

    measuring = false;

    if (!completed) return false;

    __disable_irq();

    Measurement m = meas;

    __enable_irq();

    if (m.throttleN < 10 || m.speedN < 10) {

        Serial.println("Not enough samples");

        return false;
    }

    double throttleMean = m.throttleSum / m.throttleN;

    float ta = 2.0 * (m.throttleCos - throttleMean * m.throttleRefCos) / m.throttleN;
    float tb = 2.0 * (m.throttleSin - throttleMean * m.throttleRefSin) / m.throttleN;

    double speedMean = m.speedSum / m.speedN;

    float sa = 2.0 * (m.speedCos - speedMean * m.speedRefCos) / m.speedN;
    float sb = 2.0 * (m.speedSin - speedMean * m.speedRefSin) / m.speedN;

    float sa2 = 2.0 * (m.speedCos2 - speedMean * m.speedRefCos2) / m.speedN;
    float sb2 = 2.0 * (m.speedSin2 - speedMean * m.speedRefSin2) / m.speedN;

    r.meanRpm = speedMean;
    r.throttleAmp = sqrtf(ta * ta + tb * tb);
    r.throttlePhase = radToDeg(atan2f(tb, ta));
    r.speedA = sa;
    r.speedB = sb;
    r.speed2Amp = sqrtf(sa2 * sa2 + sb2 * sb2);
    r.clampPercent = 100.0f * m.clampN / m.throttleN;

    return true;
}

Response computeResponse(const Result &r, float baseA, float baseB, float modFrequencyHz) {

    Response out = {};

    float a = r.speedA - baseA;
    float b = r.speedB - baseB;

    out.rippleRpm = sqrtf(a * a + b * b);

    float speedPhase = radToDeg(atan2f(b, a));

    // Reference phase advances with time when the rotor turns positive.
    // In sine mode it always advances.
    float direction = (mode == MODE_SINE || r.meanRpm >= 0.0f) ? 1.0f : -1.0f;

    out.lagDeg = wrapDegrees(direction * (speedPhase - r.throttlePhase));

    out.lagMs = modFrequencyHz > 0.0f ? out.lagDeg / 360.0f * 1000.0f / modFrequencyHz : 0.0f;

    out.gainRpm = r.throttleAmp > 0.5f ? out.rippleRpm / r.throttleAmp : 0.0f;

    float rippleRadS = out.rippleRpm * 2.0f * PI / 60.0f;
    float omegaMod = 2.0f * PI * modFrequencyHz;

    out.hubDeg = omegaMod > 0.0f ? radToDeg(rippleRadS / omegaMod) : 0.0f;

    out.accelGain = r.throttleAmp > 0.5f ? rippleRadS * omegaMod / r.throttleAmp : 0.0f;

    out.distortion = out.rippleRpm > 0.01f ? 100.0f * r.speed2Amp / out.rippleRpm : 0.0f;

    return out;
}

// =====================================================
// AMPLITUDE SWEEP (once-per-rev modulation)
// =====================================================

constexpr int MAX_POINTS = 20;

void runAmpSweep(float maxAmp, int steps, float settleS, float holdS) {

    if (!motorEnabled) {
        Serial.println("Start the motor first: 'throttle N' and wait for it to settle");
        return;
    }

    float base = targetThrottle;

    if (base - maxAmp < 48.0f || base + maxAmp > (float)MAX_TEST_THROTTLE) {
        Serial.printf("Base %.0f +/- %.0f leaves 48 - %u. Max amp here: %.0f\n",
                      base, maxAmp, MAX_TEST_THROTTLE,
                      fminf(base - 48.0f, (float)MAX_TEST_THROTTLE - base));
        return;
    }

    if (steps < 2 || steps > MAX_POINTS) {
        Serial.printf("Steps must be 2 - %d\n", MAX_POINTS);
        return;
    }

    Serial.println();
    Serial.println("========== AMPLITUDE SWEEP (once-per-rev) ==========");
    Serial.printf("Base %.0f   amp 0 -> %.0f in %d steps   settle %.1f s   hold %.1f s\n",
                  base, maxAmp, steps, settleS, holdS);
    Serial.println("Any key aborts and stops the motor.");

    mode = MODE_REV;
    phaseRad = 0.0f;
    targetAmplitude = 0.0f;

    // Baseline 1 (amp 0)
    Result base1;

    if (!waitServicing(settleS)) return;
    if (!measurePoint(holdS, base1)) return;

    float ampList[MAX_POINTS];
    Result results[MAX_POINTS];

    float previousAmp = 0.0f;

    for (int k = 0; k < steps; k++) {

        float amp = maxAmp * (k + 1) / steps;

        targetAmplitude = amp;

        if (!waitServicing(settleS + fabsf(amp - previousAmp) / AMP_RAMP_PER_S)) return;
        if (!measurePoint(holdS, results[k])) return;

        ampList[k] = amp;
        previousAmp = amp;

        Serial.printf("  measured amp %.0f\n", amp);
    }

    // Baseline 2 (amp 0) - the difference from baseline 1 is the noise floor
    targetAmplitude = 0.0f;

    Result base2;

    if (!waitServicing(settleS + maxAmp / AMP_RAMP_PER_S)) return;
    if (!measurePoint(holdS, base2)) return;

    float baseA = 0.5f * (base1.speedA + base2.speedA);
    float baseB = 0.5f * (base1.speedB + base2.speedB);

    float noiseA = base1.speedA - base2.speedA;
    float noiseB = base1.speedB - base2.speedB;

    // Small floor so a lucky repeat does not give zero
    float noiseFloor = fmaxf(sqrtf(noiseA * noiseA + noiseB * noiseB), 0.2f);

    Serial.println();
    Serial.printf("Baseline 1/rev ripple: %.2f RPM   noise floor: %.2f RPM   rotor %.1f Hz\n",
                  sqrtf(baseA * baseA + baseB * baseB), noiseFloor, base1.meanRpm / 60.0f);
    Serial.println();
    Serial.println("  Amp | Thr amp | Ripple RPM | RPM/unit |  Lag deg | Hub +/-deg | Accel/unit | 2/rev % | Mean RPM | Clamp % | Follows?");
    Serial.println("------+---------+------------+----------+----------+------------+------------+---------+----------+---------+---------");

    float firstDetectedAmp = -1.0f;
    float firstDetectedGain = 0.0f;
    float lastGain = 0.0f;

    for (int k = 0; k < steps; k++) {

        const Result &r = results[k];

        Response p = computeResponse(r, baseA, baseB, fabsf(r.meanRpm) / 60.0f);

        bool detected = p.rippleRpm > 3.0f * noiseFloor;

        const char *verdict;

        if (!detected) {
            verdict = "no (noise)";
        } else if (r.clampPercent > 1.0f) {
            verdict = "CLAMPED";
        } else if (p.distortion > 20.0f) {
            verdict = "distorted";
        } else {
            verdict = "YES";
        }

        if (detected && firstDetectedAmp < 0.0f) {
            firstDetectedAmp = ampList[k];
            firstDetectedGain = p.gainRpm;
        }

        if (detected) {
            lastGain = p.gainRpm;
        }

        Serial.printf(" %4.0f | %7.1f | %10.2f | %8.3f | %8.1f | %10.2f | %10.2f | %7.1f | %8.1f | %7.1f | %s\n",
                      ampList[k],
                      r.throttleAmp,
                      p.rippleRpm,
                      p.gainRpm,
                      p.lagDeg,
                      p.hubDeg,
                      p.accelGain,
                      p.distortion,
                      r.meanRpm,
                      r.clampPercent,
                      verdict);
    }

    Serial.println();
    Serial.println("========== SUMMARY ==========");

    if (firstDetectedAmp < 0.0f) {

        Serial.println("No amplitude produced a response above 3x the noise floor.");

    } else {

        Serial.printf("Smallest amp with a clear response: %.0f\n", firstDetectedAmp);

        if (firstDetectedGain > 0.0f) {

            Serial.printf("Estimated minimum detectable amp:   %.0f  (3 x noise / gain)\n",
                          3.0f * noiseFloor / lastGain);

            Serial.printf("Linearity: gain at max amp is %.0f%% of gain at first detected amp\n",
                          100.0f * lastGain / firstDetectedGain);
        }
    }

    Serial.printf("Mean RPM shift at max amp: %+.1f RPM\n",
                  results[steps - 1].meanRpm - 0.5f * (base1.meanRpm + base2.meanRpm));

    Serial.println("Hub +/-deg is the hub wobble per rev; with free hinges the blade");
    Serial.println("pitch change is about this angle x tan(45 deg).");
    Serial.println("=============================");

    // CSV for plotting
    Serial.println();
    Serial.println("CSV:amp,thr_amp,ripple_rpm,rpm_per_unit,lag_deg,hub_deg,accel_per_unit,dist_pct,mean_rpm,clamp_pct");

    for (int k = 0; k < steps; k++) {

        const Result &r = results[k];

        Response p = computeResponse(r, baseA, baseB, fabsf(r.meanRpm) / 60.0f);

        Serial.printf("CSV:%.0f,%.2f,%.3f,%.4f,%.2f,%.3f,%.3f,%.2f,%.1f,%.2f\n",
                      ampList[k], r.throttleAmp, p.rippleRpm, p.gainRpm, p.lagDeg,
                      p.hubDeg, p.accelGain, p.distortion, r.meanRpm, r.clampPercent);
    }
}

// =====================================================
// FREQUENCY SWEEP (time-based sine)
// =====================================================

void runBode(float amp, float fMin, float fMax, int points, float settleS, float holdS) {

    if (!motorEnabled) {
        Serial.println("Start the motor first: 'throttle N' and wait for it to settle");
        return;
    }

    float base = targetThrottle;

    if (base - amp < 48.0f || base + amp > (float)MAX_TEST_THROTTLE) {
        Serial.printf("Base +/- amp must stay within 48 - %u\n", MAX_TEST_THROTTLE);
        return;
    }

    if (points < 2 || points > MAX_POINTS || fMin < 0.5f || fMax > 200.0f || fMin >= fMax) {
        Serial.printf("Need 2 - %d points, 0.5 <= fmin < fmax <= 200 Hz\n", MAX_POINTS);
        return;
    }

    Serial.println();
    Serial.println("========== FREQUENCY SWEEP (time sine) ==========");
    Serial.printf("Base %.0f   amp %.0f   %.1f -> %.1f Hz, %d points\n",
                  base, amp, fMin, fMax, points);
    Serial.println("Any key aborts and stops the motor.");

    // Baseline for the noise floor
    mode = MODE_CONST;
    targetAmplitude = 0.0f;

    if (!waitServicing(settleS)) return;

    float rotorHz = fabsf(rpmFiltered) / 60.0f;

    Serial.printf("Rotor frequency: %.1f Hz (points within 15%% are marked *, the\n", rotorHz);
    Serial.println("motor's own 1/rev ripple can bias those)");
    Serial.println();
    Serial.println("    Freq | Thr amp | Ripple RPM | RPM/unit |  Lag deg |  Lag ms | Hub +/-deg | Accel/unit | Mean RPM");
    Serial.println("---------+---------+------------+----------+----------+---------+------------+------------+---------");

    mode = MODE_SINE;
    targetAmplitude = amp;

    float firstAccelGain = 0.0f;
    float bandwidth = -1.0f;

    for (int k = 0; k < points; k++) {

        float f = fMin * powf(fMax / fMin, (float)k / (points - 1));

        sineFrequency = f;

        // At least 20 cycles per measurement
        float hold = fmaxf(holdS, 20.0f / f);

        float settle = settleS + (k == 0 ? amp / AMP_RAMP_PER_S : 0.0f);

        Result r;

        if (!waitServicing(settle)) return;
        if (!measurePoint(hold, r)) return;

        Response p = computeResponse(r, 0.0f, 0.0f, f);

        bool nearRotor = fabsf(f - fabsf(r.meanRpm) / 60.0f) < 0.15f * f;

        if (k == 0) {
            firstAccelGain = p.accelGain;
        }

        if (bandwidth < 0.0f && firstAccelGain > 0.0f &&
            p.accelGain < 0.707f * firstAccelGain) {
            bandwidth = f;
        }

        Serial.printf(" %6.1f%s | %7.1f | %10.2f | %8.3f | %8.1f | %7.2f | %10.2f | %10.2f | %8.1f\n",
                      f, nearRotor ? "*" : " ",
                      r.throttleAmp, p.rippleRpm, p.gainRpm, p.lagDeg, p.lagMs,
                      p.hubDeg, p.accelGain, r.meanRpm);
    }

    targetAmplitude = 0.0f;
    mode = MODE_CONST;

    Serial.println();
    Serial.println("========== SUMMARY ==========");
    Serial.println("Accel/unit is the torque the motor delivers per throttle unit.");
    Serial.println("If it stays flat with frequency, the motor follows the reference.");

    if (bandwidth > 0.0f) {
        Serial.printf("Accel gain falls below 70%% of the low-frequency value at %.1f Hz\n", bandwidth);
    } else {
        Serial.printf("Accel gain stays above 70%% up to %.1f Hz\n", fMax);
    }

    Serial.println("=============================");
}

// =====================================================
// STATUS AND HELP
// =====================================================

void printStatus() {

    Serial.println();
    Serial.println("========== STATUS ==========");

    Serial.printf("Motor: %s   mode: %s\n",
                  motorEnabled ? "RUNNING" : "STOPPED", modeName(mode));

    Serial.printf("Base throttle: %.0f (ramped %.0f)   limit %u\n",
                  targetThrottle, baseThrottle, MAX_TEST_THROTTLE);

    Serial.printf("Amp: %.0f (now %.0f)   phase %.0f deg   sine freq %.1f Hz\n",
                  targetAmplitude, amplitudeNow, radToDeg(phaseRad), sineFrequency);

    Serial.printf("RPM: %.1f (%.1f Hz)   cutoff %.0f\n",
                  rpmFiltered, rpmFiltered / 60.0f, MAX_RPM);

    Serial.printf("Encoder errors: %lu   jumps: %lu\n", encoderErrors, encoderJumps);

    Serial.println("============================");
}

void printHelp() {

    Serial.println();
    Serial.println("COMMANDS:");
    Serial.printf ("throttle 600              - Base throttle, starts motor (48 - %u)\n", MAX_TEST_THROTTLE);
    Serial.println("stop                      - Motor off immediately");
    Serial.println("mode const | rev | sine   - Constant / once-per-rev / time sine");
    Serial.println("amp 100                   - Modulation amplitude (ramped 200/s)");
    Serial.println("freq 20                   - Time-sine frequency in Hz");
    Serial.println("phase 0                   - Once-per-rev phase in deg");
    Serial.println("measure 3                 - Measure the current setting once");
    Serial.println("ampsweep 300 6 2 3        - Once-per-rev: max amp, steps, settle s, hold s");
    Serial.println("bode 100 2 60 8 2 3       - Time sine: amp, fmin, fmax, points, settle s, hold s");
    Serial.println("stream on/off             - 50 Hz telemetry");
    Serial.println("status / help");
    Serial.printf ("Safety: motor stops above %.0f RPM. Any key aborts a sweep.\n", MAX_RPM);
    Serial.println();
}

// =====================================================
// SERIAL COMMAND PROCESSOR
// =====================================================

bool ampRangeOK(float base, float amp) {

    return amp >= 0.0f &&
           base - amp >= 48.0f &&
           base + amp <= (float)MAX_TEST_THROTTLE;
}

void processCommand(char *cmd) {

    char *command = strtok(cmd, " ");

    char *args[6] = {NULL, NULL, NULL, NULL, NULL, NULL};

    for (int i = 0; i < 6; i++) {
        args[i] = strtok(NULL, " ");
    }

    if (command == NULL) return;

    if (strcmp(command, "throttle") == 0 && args[0] != NULL) {

        float value = atof(args[0]);

        if (!ampRangeOK(value, targetAmplitude)) {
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
        else if (strcmp(args[0], "sine") == 0) mode = MODE_SINE;
        else {
            Serial.println("Mode must be const, rev or sine");
            return;
        }

        Serial.printf("Mode -> %s\n", modeName(mode));
    }

    else if (strcmp(command, "amp") == 0 && args[0] != NULL) {

        float value = atof(args[0]);

        if (!ampRangeOK(targetThrottle, value)) {
            Serial.printf("Base +/- amp must stay within 48 - %u\n", MAX_TEST_THROTTLE);
            return;
        }

        targetAmplitude = value;

        Serial.printf("Amplitude -> %.0f (ramping)\n", value);
    }

    else if (strcmp(command, "freq") == 0 && args[0] != NULL) {

        float value = atof(args[0]);

        if (value < 0.5f || value > 200.0f) {
            Serial.println("Frequency must be 0.5 - 200 Hz");
            return;
        }

        sineFrequency = value;

        Serial.printf("Sine frequency -> %.1f Hz\n", value);
    }

    else if (strcmp(command, "phase") == 0 && args[0] != NULL) {

        phaseRad = wrapDegrees(atof(args[0])) * PI / 180.0f;

        Serial.printf("Phase -> %.1f deg\n", radToDeg(phaseRad));
    }

    else if (strcmp(command, "measure") == 0) {

        float seconds = args[0] != NULL ? atof(args[0]) : 3.0f;

        if (seconds < 0.5f || seconds > 30.0f) {
            Serial.println("Measure time must be 0.5 - 30 s");
            return;
        }

        Result r;

        if (!measurePoint(seconds, r)) return;

        float modHz = mode == MODE_SINE ? sineFrequency : fabsf(r.meanRpm) / 60.0f;

        Response p = computeResponse(r, 0.0f, 0.0f, modHz);

        Serial.println();
        Serial.printf("Mode %s   base %.0f   amp %.0f   mod freq %.1f Hz\n",
                      modeName(mode), targetThrottle, targetAmplitude, modHz);
        Serial.printf("Mean RPM %.1f   throttle amp %.1f   clamp %.1f%%\n",
                      r.meanRpm, r.throttleAmp, r.clampPercent);
        Serial.printf("Speed ripple %.2f RPM   lag %.1f deg (%.2f ms)   %.3f RPM/unit\n",
                      p.rippleRpm, p.lagDeg, p.lagMs, p.gainRpm);
        Serial.printf("Hub +/- %.2f deg   accel/unit %.2f rad/s^2   2nd harmonic %.1f%%\n",
                      p.hubDeg, p.accelGain, p.distortion);
        Serial.println("(no baseline removed - use ampsweep for baseline-corrected numbers)");
    }

    else if (strcmp(command, "ampsweep") == 0) {

        float maxAmp = args[0] != NULL ? atof(args[0]) : 300.0f;
        int steps = args[1] != NULL ? atoi(args[1]) : 6;
        float settle = args[2] != NULL ? atof(args[2]) : 2.0f;
        float hold = args[3] != NULL ? atof(args[3]) : 3.0f;

        if (settle < 0.5f || settle > 20.0f || hold < 0.5f || hold > 20.0f) {
            Serial.println("Settle and hold must be 0.5 - 20 s");
            return;
        }

        runAmpSweep(maxAmp, steps, settle, hold);
    }

    else if (strcmp(command, "bode") == 0) {

        float amp = args[0] != NULL ? atof(args[0]) : 100.0f;
        float fMin = args[1] != NULL ? atof(args[1]) : 2.0f;
        float fMax = args[2] != NULL ? atof(args[2]) : 60.0f;
        int points = args[3] != NULL ? atoi(args[3]) : 8;
        float settle = args[4] != NULL ? atof(args[4]) : 2.0f;
        float hold = args[5] != NULL ? atof(args[5]) : 3.0f;

        if (settle < 0.5f || settle > 20.0f || hold < 0.5f || hold > 20.0f) {
            Serial.println("Settle and hold must be 0.5 - 20 s");
            return;
        }

        runBode(amp, fMin, fMax, points, settle, hold);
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

    Serial.begin(115200);

    // Prime the encoder pipeline before the ISR starts
    spiFrame(ANGLE_CMD);

    // SPI is used only inside the ISR from here on
    controlTimer.begin(controlISR, 1000000UL / LOOP_RATE_HZ);
    controlTimer.priority(32);

    // Zero throttle while the ESC arms
    delay(3000);

    Serial.println("Teensy 4.1 modulation response test");

    printHelp();
    printStatus();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

    readSerialCommands();

    checkSafety();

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
