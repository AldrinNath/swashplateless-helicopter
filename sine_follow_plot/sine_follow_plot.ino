#include <Arduino.h>
#include <SPI.h>
#include <IntervalTimer.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// =====================================================
// BARE SINE FOLLOW TEST
//
// throttle = base + amp * sin(2*pi*f*t), sent at 4 kHz
// Encoder RPM is printed to the Serial Plotter at 100 Hz.
//
// Commands:
//   t 600      base throttle (starts motor)
//   a 100      sine amplitude
//   f 5        sine frequency in Hz
//   stop       motor off
//   plot dev   plot deviations: throttle - base, RPM - mean (default)
//   plot raw   plot absolute throttle and RPM
//   plot diag  plot RPM and encoder errors per 10 ms (x50 to be visible)
// =====================================================

// =====================================================
// PIN CONFIGURATION
// =====================================================

constexpr uint8_t ESC_PIN = 9;
constexpr uint8_t AS5047_CS = 10;

// =====================================================
// CONFIGURATION
// =====================================================

constexpr uint32_t LOOP_RATE_HZ = 4000;
constexpr uint32_t PRINT_PERIOD_US = 10000;    // 100 Hz

#define DSHOT_BIT_CYCLES  (F_CPU_ACTUAL / 300000UL)
#define DSHOT_ZERO_CYCLES (DSHOT_BIT_CYCLES * 3 / 8)
#define DSHOT_ONE_CYCLES  (DSHOT_BIT_CYCLES * 3 / 4)

SPISettings encoderSPI(8000000, MSBFIRST, SPI_MODE1);

constexpr uint16_t ANGLE_CMD = 0xFFFF;     // read 0x3FFF with parity
constexpr uint16_t ERRFL_CMD = 0x4001;     // read 0x0001 with parity

IntervalTimer controlTimer;

// =====================================================
// SHARED STATE
// =====================================================

volatile bool motorOn = false;

volatile float baseThrottle = 0.0f;
volatile float amplitude = 0.0f;
volatile float frequencyHz = 1.0f;

volatile uint16_t throttleCommand = 0;

// Unwrapped encoder angle in counts (16384 per rev)
volatile int32_t angleCounts = 0;

// Encoder health: frames with bad parity / error flag, and frames
// that read exactly 0x0000 (what a disconnected MISO line returns)
volatile uint32_t badFrames = 0;
volatile uint32_t zeroFrames = 0;

float sinePhase = 0.0f;

uint16_t previousAngle = 0;
bool firstReading = true;

enum PlotMode : uint8_t {
    PLOT_DEV,
    PLOT_RAW,
    PLOT_DIAG
};

PlotMode plotMode = PLOT_DEV;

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

// =====================================================
// DSHOT300
// =====================================================

uint16_t makeDShotPacket(uint16_t value) {

    uint16_t packet = value << 1;

    uint16_t checksum =
        (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;

    return (packet << 4) | checksum;
}

void sendDShotFrame(uint16_t value) {

    uint16_t packet = makeDShotPacket(value);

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

uint16_t spiFrame(uint16_t command) {

    SPI.beginTransaction(encoderSPI);

    digitalWriteFast(AS5047_CS, LOW);
    delayNanoseconds(400);

    uint16_t response = SPI.transfer16(command);

    delayNanoseconds(50);
    digitalWriteFast(AS5047_CS, HIGH);

    SPI.endTransaction();

    delayNanoseconds(400);

    return response;
}

static inline bool parityOK(uint16_t frame) {
    return (__builtin_popcount(frame) & 1) == 0;
}

// Largest possible move in one 250 us sample (12000 RPM) plus margin
constexpr int32_t MAX_COUNTS_PER_SAMPLE = 12000 / 60 * 16384 / LOOP_RATE_HZ + 16;

uint8_t missedSamples = 0;

// Decodes one encoder reply. Returns false for a corrupted frame.
bool decodeAngle(uint16_t response, uint16_t &a) {

    if (response == 0x0000) {
        zeroFrames++;
    }

    if (!parityOK(response)) {

        badFrames++;

        return false;
    }

    if (response & 0x4000) {

        // Error flag: read ERRFL to clear it
        badFrames++;

        spiFrame(ERRFL_CMD);
        spiFrame(ANGLE_CMD);

        return false;
    }

    a = response & 0x3FFF;

    return true;
}

// =====================================================
// 4 kHz ISR: encoder -> sine throttle -> DShot
// =====================================================

void controlISR() {

    // Encoder (pipelined: reply is the previous frame's angle)
    uint16_t a = 0;

    bool valid = decodeAngle(spiFrame(ANGLE_CMD), a);

    // One immediate retry on a corrupted frame
    if (!valid) {
        valid = decodeAngle(spiFrame(ANGLE_CMD), a);
    }

    if (valid) {

        if (firstReading) {

            previousAngle = a;
            firstReading = false;
        }

        int32_t delta = (int32_t)a - (int32_t)previousAngle;

        if (delta > 8191) delta -= 16384;
        if (delta < -8192) delta += 16384;

        // Reject angles the rotor cannot physically have reached.
        // This also catches 0x0000 frames from a dropped MISO line.
        // The allowed move grows with every missed sample, so
        // tracking always recovers.
        int32_t limit = MAX_COUNTS_PER_SAMPLE * (missedSamples + 1);

        int32_t magnitude = delta < 0 ? -delta : delta;

        if (magnitude > limit) {

            badFrames++;

            if (missedSamples < 255) missedSamples++;

        } else {

            angleCounts += delta;

            previousAngle = a;

            missedSamples = 0;
        }

    } else if (missedSamples < 255) {

        missedSamples++;
    }

    // Sine reference
    sinePhase += 2.0f * PI * frequencyHz / (float)LOOP_RATE_HZ;

    if (sinePhase > 2.0f * PI) {
        sinePhase -= 2.0f * PI;
    }

    uint16_t command = 0;

    if (motorOn) {

        float value = baseThrottle + amplitude * sinf(sinePhase);

        // DShot throttle range. 0 - 47 are ESC commands, not throttle.
        value = constrain(value, 48.0f, 2047.0f);

        command = (uint16_t)(value + 0.5f);
    }

    throttleCommand = command;

    sendDShotFrame(command);
}

// =====================================================
// SERIAL COMMANDS
// =====================================================

void processCommand(char *cmd) {

    char *command = strtok(cmd, " ");
    char *argument = strtok(NULL, " ");

    if (command == NULL) return;

    if (strcmp(command, "t") == 0 && argument != NULL) {

        baseThrottle = atof(argument);
        motorOn = true;
    }

    else if (strcmp(command, "a") == 0 && argument != NULL) {

        amplitude = atof(argument);
    }

    else if (strcmp(command, "f") == 0 && argument != NULL) {

        frequencyHz = atof(argument);
    }

    else if (strcmp(command, "stop") == 0) {

        motorOn = false;
    }

    else if (strcmp(command, "plot") == 0 && argument != NULL) {

        if (strcmp(argument, "raw") == 0) plotMode = PLOT_RAW;
        else if (strcmp(argument, "diag") == 0) plotMode = PLOT_DIAG;
        else plotMode = PLOT_DEV;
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

    Serial.begin(115200);

    // Prime the encoder pipeline
    spiFrame(ANGLE_CMD);

    controlTimer.begin(controlISR, 1000000UL / LOOP_RATE_HZ);
    controlTimer.priority(32);

    // Zero throttle while the ESC arms
    delay(3000);
}

// =====================================================
// MAIN LOOP: RPM over each 10 ms print interval
// =====================================================

uint32_t lastPrintUs = 0;
int32_t lastCounts = 0;

float rpmMean = 0.0f;

void loop() {

    readSerialCommands();

    uint32_t now = micros();

    uint32_t elapsed = now - lastPrintUs;

    if (elapsed < PRINT_PERIOD_US) return;

    lastPrintUs = now;

    int32_t counts = angleCounts;

    float rpm =
        (float)(counts - lastCounts) * 60.0e6f / (16384.0f * (float)elapsed);

    lastCounts = counts;

    // Slow average (time constant ~2 s) to show RPM deviation
    rpmMean += 0.005f * (rpm - rpmMean);

    uint16_t throttle = throttleCommand;

    // Encoder errors during this 10 ms interval (40 frames)
    static uint32_t lastBad = 0;
    static uint32_t lastZero = 0;

    uint32_t bad = badFrames;
    uint32_t zero = zeroFrames;

    uint32_t badNow = bad - lastBad;
    uint32_t zeroNow = zero - lastZero;

    lastBad = bad;
    lastZero = zero;

    if (plotMode == PLOT_DEV) {

        Serial.print("ThrottleRef:");
        Serial.print(motorOn ? (float)throttle - baseThrottle : 0.0f, 1);

        Serial.print("\tRPMdev:");
        Serial.println(rpm - rpmMean, 1);

    } else if (plotMode == PLOT_DIAG) {

        Serial.print("RPM:");
        Serial.print(rpm, 1);

        Serial.print("\tBadFramesx50:");
        Serial.print(badNow * 50);

        Serial.print("\tZeroFramesx50:");
        Serial.println(zeroNow * 50);

    } else {

        Serial.print("Throttle:");
        Serial.print(throttle);

        Serial.print("\tRPM:");
        Serial.println(rpm, 1);
    }
}
