// =====================================================
// dshot_pin_test.ino - minimal DShot300 check for both ESCs
//
// Nothing else runs: no IMU, SD, RC, buzzer. Same frame code that drove
// the main motor on the roll rig. Main ESC pin 9, tail ESC pin 8.
//
// Serial (115200):
//   m <value>   main throttle   (0 = stop, 48..2047)
//   t <value>   tail throttle
//   s           stop both
//   b           ESC beacon beep on both (motors stopped)
//   p           pulse test: pin 9 and 8 toggled at 1 Hz for a multimeter/LED
//                (only while both throttles are 0; 'p' again to stop)
// =====================================================

#include <Arduino.h>

constexpr uint8_t PIN_MAIN = 9;
constexpr uint8_t PIN_TAIL = 8;

IntervalTimer frameTimer;

volatile uint16_t mainValue = 0;
volatile uint16_t tailValue = 0;
volatile uint16_t beaconFrames = 0;
volatile uint32_t frames = 0;
volatile bool pulseMode = false;

uint32_t bitCycles, zeroCycles, oneCycles;

static inline uint32_t cyc() { return ARM_DWT_CYCCNT; }

uint16_t packet(uint16_t value) {
    uint16_t p = value << 1;
    uint16_t c = (p ^ (p >> 4) ^ (p >> 8)) & 0x0F;
    return (p << 4) | c;
}

void sendFrame(uint8_t pin, uint16_t value) {
    uint16_t p = packet(value);
    __disable_irq();
    for (int i = 15; i >= 0; i--) {
        uint32_t high = (p & (1U << i)) ? oneCycles : zeroCycles;
        uint32_t t0 = cyc();
        digitalWriteFast(pin, HIGH);
        while (cyc() - t0 < high) {}
        digitalWriteFast(pin, LOW);
        while (cyc() - t0 < bitCycles) {}
    }
    __enable_irq();
}

void frameISR() {
    if (pulseMode) return;
    uint16_t m = mainValue, t = tailValue;
    if (beaconFrames) {
        m = (m == 0) ? 1 : m;          // DShot command 1 = beacon beep
        t = (t == 0) ? 1 : t;
        beaconFrames--;
    }
    sendFrame(PIN_MAIN, m);
    sendFrame(PIN_TAIL, t);
    frames++;
}

void setup() {
    ARM_DEMCR |= ARM_DEMCR_TRCENA;
    ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA;

    bitCycles = F_CPU_ACTUAL / 300000;
    zeroCycles = bitCycles * 3 / 8;
    oneCycles = bitCycles * 3 / 4;

    pinMode(PIN_MAIN, OUTPUT);
    pinMode(PIN_TAIL, OUTPUT);
    digitalWriteFast(PIN_MAIN, LOW);
    digitalWriteFast(PIN_TAIL, LOW);

    frameTimer.begin(frameISR, 1000);      // 1 kHz, zero throttle -> ESCs arm
    Serial.begin(115200);
    delay(1500);
    Serial.printf("dshot_pin_test: DShot300, CPU %lu MHz, bit %lu cycles\n", F_CPU_ACTUAL / 1000000, bitCycles);
    Serial.println("m <v> | t <v> | s | b | p      (sending zero throttle now: ESCs should play arming tones)");
}

void loop() {
    static char buf[32];
    static uint8_t n = 0;
    static uint32_t lastPrint = 0, lastToggle = 0;

    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            buf[n] = 0;
            if (n) {
                int v = atoi(buf + 1);
                if (v != 0) v = constrain(v, 48, 2047);
                switch (buf[0]) {
                    case 'm': mainValue = v; Serial.printf("main %d\n", v); break;
                    case 't': tailValue = v; Serial.printf("tail %d\n", v); break;
                    case 's': mainValue = tailValue = 0; Serial.println("stop"); break;
                    case 'b': beaconFrames = 20; Serial.println("beacon sent to both ESCs"); break;
                    case 'p':
                        if (mainValue || tailValue) { Serial.println("stop motors first"); break; }
                        pulseMode = !pulseMode;
                        Serial.println(pulseMode ? "pulse mode ON: pins 9/8 toggle at 1 Hz" : "pulse mode off, DShot again");
                        break;
                }
            }
            n = 0;
        } else if (n < sizeof(buf) - 1) {
            buf[n++] = c;
        }
    }

    if (pulseMode && millis() - lastToggle >= 500) {
        lastToggle = millis();
        digitalToggleFast(PIN_MAIN);
        digitalToggleFast(PIN_TAIL);
    }

    if (millis() - lastPrint >= 1000) {
        lastPrint = millis();
        Serial.printf("frames/s %lu  main %u  tail %u%s\n", frames, mainValue, tailValue, pulseMode ? "  [pulse mode]" : "");
        frames = 0;
    }
}
