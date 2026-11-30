// =====================================================
// params.h - tunable parameters, stored in EEPROM
//
//   set <name> <value>   change one (applied immediately)
//   params               list all (GUI builds its table from this)
//   save                 write to EEPROM
//   defaults             restore defaults (not saved until 'save')
// =====================================================
#pragma once

#include <EEPROM.h>

struct Params {
    // motors
    float mainMax;      // highest main DShot value (RC and GUI tests)
    float tailMax;      // highest tail DShot value (2300KV: keep low on 5-6S)
    float rpmLimit;     // main overspeed cut
    float rampPerS;     // main throttle ramp, DShot units per second
    float tailRatio;    // RC mode: tail = tailRatio * main + yaw * tailYaw
    float tailYaw;
    float dshotMode;    // 0 = main then tail frame (proven), 1 = both pins together
    float dshotHz;      // frame rate of the motor ISR
    // RC
    float chRoll, chPitch, chThr, chYaw, chArm, chMode;
    float rcMin, rcMax;
    float armThrPct;    // throttle stick must be below this to arm
    // IMU
    float imuRot;       // chip X arrow: 0 = nose, 1 = right, 2 = tail, 3 = left
    float imuFlip;      // 1 = chip mounted upside down
    float trimRoll, trimPitch;
    float mahonyKp;
    float mahonyKpSpin; // accel correction gain while the rotor turns
    float accLpfHz;     // low-pass on the accel used for attitude
    float accelGate;    // ignore accel when |a| is off 1 g by more than this
    float dlpf;         // MPU6050 DLPF setting 0..6
    float accelRange;   // 2, 4, 8, 16 g
    float gyroRange;    // 250, 500, 1000, 2000 deg/s
    float accOffX, accOffY, accOffZ;    // accel offsets (g, chip axes) from 'acccal'
    float accGainX, accGainY, accGainZ; // accel gains from 'acccal'
    // indication / logging
    float buzzerHz;
    float buzzerOn;
    float ledInvert;    // 1 = common-anode LED (active low)
    float logHz;
    float logAuto;      // 1 = SD log starts on arming, stops on disarm
    float rcFlightModes;  // 1 = RC arming forces yaw heading hold + cyclic angle mode
    float encDir;      // +1 / -1: sign of the displayed main RPM
    // yaw control (yaw.h)
    float yawMode, yawModeSw, tailDir;
    float yawKp, yawKi, yawKd, yawIntMax, yawMaxOut, yawLpfHz;
    float hdgKp, yawRateMax, yawRunaway;
    float yawFFMode, yawFFk, yawFF0;   // tail feed-forward from main rotor RPM
    float yawFFacc, yawAccHz, yawSchedRpm;   // dynamic feed-forward + RPM gain scheduling
    // cyclic roll / pitch (cyclic.h)
    float cycMode, cycPhase, cycPitchSign, cycPhaseSlope, cycRefRpm, cycOnRpm, cycOffRpm, cycMax;
    float rollAngKp, rollRateKp, rollRateKi, rollRateKd;
    float pitchAngKp, pitchRateKp, pitchRateKi, pitchRateKd;
    float cycIntMax, cycMaxAngle, cycMaxRate, cycLpfHz, cycNotch, cycNotchQ, tiltLimit;
    float cycBaseFrac;  // cyclic amplitude limit as a fraction of the throttle above the ESC minimum
    float cycDeadFrac, cycDeadW;   // rotor dead-zone compensation
    // optical flow + rangefinder (flow.h)
    float flowOn, flowM11, flowM12, flowM21, flowM22, flowDelayMs, flowMinQual, flowMinHgt, flowMaxHgt, flowLpfHz;
    float posMode, posSwCh, posKp, posMaxVel, posStickVel, velKp, velKi, velIntMax, posMaxTilt, posMinHgt;
    float flowEst, ekfAccNoise, ekfBiasNoise, ekfFlowNoise, ekfRngNoise, ekfDrag, ekfGate;
    float tofOn;        // VL53L1X on Wire1 (tof.h)
    // altitude hold (althold.h)
    float altMode, altSwCh, altVzMax, altDeadzone, altKv, altKi, altKh, altMaxHgt, altMinHgt;
    // RPM governor + RC flight (governor.h)
    float govOn, rpmMaxStick, govMinRpm, govRamp, govFF, govFF0, govKp, govKi, govIntMax, fsLandS;
    float thrCurve, rpmHover, thrHoverPct, thrFlat;   // throttle curve flattened around hover
};

struct ParamDef {
    const char *name;
    float *ptr;
    float def;
    float minV;
    float maxV;
    const char *group;
    const char *help;
};

Params P;

// Called after any change (defined in the main sketch)
void onParamChanged(const char *name);

#define PD(field, def, lo, hi, grp, help) { #field, &P.field, def, lo, hi, grp, help }

ParamDef PARAM_TABLE[] = {
    PD(mainMax,    1800,  48, 2047, "Motors", "Max main DShot value"),
    PD(tailMax,     500,  48, 2047, "Motors", "Max tail DShot value"),
    PD(rpmLimit,   3900, 500, 6000, "Motors", "Main overspeed cut (RPM)"),
    PD(rampPerS,    400,  50, 4000, "Motors", "Main ramp (DShot/s)"),
    PD(dshotMode,      0,   0,    1, "Motors", "DShot: 0 one pin at a time 1 both pins together"),
    PD(dshotHz,     1000, 500, 4000, "Motors", "DShot frame rate (Hz)"),
    PD(tailRatio,   0.0,   0,    3, "Motors", "RC: tail = ratio*main + yaw*tailYaw"),
    PD(tailYaw,     300, -1000, 1000, "Motors", "RC: tail DShot per full right yaw (sign = direction)"),
    PD(chRoll,        1,   1,    8, "RC", "Roll channel"),
    PD(chPitch,       2,   1,    8, "RC", "Pitch channel"),
    PD(chThr,         3,   1,    8, "RC", "Throttle channel"),
    PD(chYaw,         4,   1,    8, "RC", "Yaw channel"),
    PD(chArm,         5,   1,    8, "RC", "Arm switch channel"),
    PD(chMode,        6,   1,    8, "RC", "Mode switch channel"),
    PD(rcMin,      1000, 800, 1500, "RC", "Stick minimum (us)"),
    PD(rcMax,      2000, 1500, 2200, "RC", "Stick maximum (us)"),
    PD(armThrPct,     5,   0,   30, "RC", "Arm only below this throttle %"),
    PD(imuRot,        0,   0,    3, "IMU", "Chip X arrow: 0 nose 1 right 2 tail 3 left"),
    PD(imuFlip,       0,   0,    1, "IMU", "1 = chip upside down"),
    PD(trimRoll,      0, -20,   20, "IMU", "Level trim roll (deg)"),
    PD(trimPitch,     0, -20,   20, "IMU", "Level trim pitch (deg)"),
    PD(mahonyKp,    0.5, 0.0,   10, "IMU", "Accel correction gain (rotor stopped)"),
    PD(mahonyKpSpin, 0.05, 0.0,  10, "IMU", "Accel correction gain while the rotor turns"),
    PD(accLpfHz,      5, 0.5,   50, "IMU", "Low-pass on accel for attitude (Hz)"),
    PD(accelGate,  0.25, 0.0,    2, "IMU", "Accel gate (g)"),
    PD(dlpf,          3,   0,    6, "IMU", "MPU DLPF 0..6"),
    PD(accelRange,    8,   2,   16, "IMU", "Accel range (g)"),
    PD(gyroRange,   500, 250, 2000, "IMU", "Gyro range (deg/s)"),
    PD(accOffX,       0, -0.5, 0.5, "IMU", "Accel offset X (g) - set by 6-side calibration"),
    PD(accOffY,       0, -0.5, 0.5, "IMU", "Accel offset Y (g)"),
    PD(accOffZ,       0, -0.5, 0.5, "IMU", "Accel offset Z (g)"),
    PD(accGainX,      1,  0.5, 1.5, "IMU", "Accel gain X"),
    PD(accGainY,      1,  0.5, 1.5, "IMU", "Accel gain Y"),
    PD(accGainZ,      1,  0.5, 1.5, "IMU", "Accel gain Z"),
    PD(buzzerHz,   2500, 500, 6000, "Indication", "Buzzer frequency (Hz)"),
    PD(buzzerOn,      1,   0,    1, "Indication", "Buzzer enabled"),
    PD(ledInvert,     0,   0,    1, "Indication", "1 = LED active low"),
    PD(logHz,       100,   1,  500, "Logging", "SD log rate (Hz)"),
    PD(rcFlightModes, 1,   0,    1, "RC","1 = arming on the RC always flies yaw HEADING HOLD + cyclic ANGLE (params/CH6 only for GUI bench)"),
    PD(logAuto,      1,   0,    1, "Logging", "1 = record to SD from arming until disarm (new LOGnnn.CSV per flight)"),
    PD(encDir,        1,  -1,    1, "Motors", "Main RPM sign"),
    PD(yawMode,       0,   0,    2, "Yaw", "0 open loop 1 rate 2 heading hold"),
    PD(yawModeSw,     0,   0,    1, "Yaw", "1 = RC mode switch selects yawMode"),
    PD(tailDir,       1,  -1,    1, "Yaw", "+1 if more tail thrust turns the nose LEFT"),
    PD(yawKp,       1.5,   0,   50, "Yaw", "Rate P (tail DShot per deg/s)"),
    PD(yawKi,       2.0,   0,  100, "Yaw", "Rate I (tail DShot per deg)"),
    PD(yawKd,      0.02,   0,    5, "Yaw", "Rate D (tail DShot per deg/s^2)"),
    PD(yawIntMax,   200,   0, 1000, "Yaw", "Integral limit (DShot)"),
    PD(yawMaxOut,   300,   0, 1000, "Yaw", "PID output limit (DShot)"),
    PD(yawLpfHz,     30,   2,  200, "Yaw", "Yaw rate low-pass (Hz)"),
    PD(hdgKp,         3,   0,   20, "Yaw", "Heading P (deg/s per deg)"),
    PD(yawRateMax,  180,  10,  720, "Yaw", "Max yaw rate command (deg/s)"),
    PD(yawRunaway,  360,  60, 2000, "Yaw", "Failsafe if |r| exceeds this for 0.3 s"),
    PD(yawFFMode,     0,   0,    1, "Yaw", "Feed-forward: 0 tailRatio*main DShot 1 yawFFk*rpm+yawFF0"),
    PD(yawFFk,     0.18,   0,    2, "Yaw", "Tail DShot per main rpm (yawFFMode 1)"),
    PD(yawFF0,        0, -500, 500, "Yaw", "Tail DShot offset (yawFFMode 1)"),
    PD(yawFFacc,      0,   0, 10000, "Yaw", "Spin-up FF A (rpm*s): tail = FF0 + FFk*sqrt(rpm^2 + A*dRPM/dt); 0 = off"),
    PD(yawAccHz,      8,   1,   30, "Yaw", "Low-pass on dRPM/dt for the spin-up FF (Hz)"),
    PD(yawSchedRpm,   0,   0, 6000, "Yaw", "Gains tuned at this rpm; scaled by yawSchedRpm/rpm (0 = fixed gains)"),
    PD(cycMode,       0,   0,    3, "Cyclic", "0 off 1 open loop 2 rate 3 angle"),
    PD(cycPhase,    103, -360, 360, "Cyclic", "Rotor angle of max +roll moment at cycRefRpm (deg)"),
    PD(cycPitchSign,  1,  -1,    1, "Cyclic", "Pitch phase = roll phase + sign*90 deg"),
    PD(cycPhaseSlope, 0, -200,  200, "Cyclic", "Phase change per 1000 rpm (deg)"),
    PD(cycRefRpm,  3000,   0, 6000, "Cyclic", "RPM the phase was measured at"),
    PD(cycOnRpm,   2000, 100, 4000, "Cyclic", "Cyclic switches ON above this RPM (fades in over 0.5 s)"),
    PD(cycOffRpm,  1500, 100, 4000, "Cyclic", "Once on, cyclic stays on until RPM drops below this (descent / landing)"),
    PD(cycMax,      800,   0, 1000, "Cyclic", "Max cyclic amplitude (DShot)"),
    PD(cycBaseFrac, 0.8,   0,    1, "Cyclic", "Amplitude also limited to this fraction of (main throttle - ESC minimum); 0 = off"),
    PD(cycDeadFrac,   0,   0,  0.5, "Cyclic", "Dead-zone compensation: amplitude added = this fraction of (main throttle - ESC minimum); 0 = off"),
    PD(cycDeadW,     40,   5,  300, "Cyclic", "Dead-zone compensation is blended in over this amplitude around zero (smaller = sharper)"),
    PD(rollAngKp,     4,   0,   20, "Cyclic", "Roll angle P (deg/s per deg)"),
    PD(rollRateKp,    3,   0,  100, "Cyclic", "Roll rate P (amp per deg/s)"),
    PD(rollRateKi,    5,   0,  500, "Cyclic", "Roll rate I (amp per deg)"),
    PD(rollRateKd, 0.05,   0,   10, "Cyclic", "Roll rate D (amp per deg/s^2)"),
    PD(pitchAngKp,    4,   0,   20, "Cyclic", "Pitch angle P (deg/s per deg)"),
    PD(pitchRateKp,   3,   0,  100, "Cyclic", "Pitch rate P (amp per deg/s)"),
    PD(pitchRateKi,   5,   0,  500, "Cyclic", "Pitch rate I (amp per deg)"),
    PD(pitchRateKd, 0.05,  0,   10, "Cyclic", "Pitch rate D (amp per deg/s^2)"),
    PD(cycIntMax,   200,   0, 1000, "Cyclic", "Integral limit per axis (amp)"),
    PD(cycMaxAngle,  15,   1,   45, "Cyclic", "Max angle command / full stick (deg)"),
    PD(cycMaxRate,  120,  10,  500, "Cyclic", "Max rate command (deg/s)"),
    PD(cycLpfHz,     40,   5,  200, "Cyclic", "Roll/pitch rate low-pass (Hz)"),
    PD(cycNotch,      1,   0,    1, "Cyclic", "1 = notch gyro at 1x and 2x rotor speed"),
    PD(cycNotchQ,     3, 0.5,   20, "Cyclic", "Notch Q (higher = narrower)"),
    PD(tiltLimit,    50,  10,   90, "Cyclic", "Failsafe beyond this roll/pitch (deg)"),
    PD(govOn,         1,   0,    1, "Governor", "1 = throttle stick sets rotor RPM"),
    PD(rpmMaxStick, 3500, 500, 5000, "Governor", "RPM at full throttle stick"),
    PD(govMinRpm,   800, 200, 3000, "Governor", "RPM just above the stick off point"),
    PD(govRamp,     600,  50, 5000, "Governor", "Setpoint ramp (rpm/s)"),
    PD(govFF,      0.55,   0,    2, "Governor", "Feed-forward DShot per rpm"),
    PD(govFF0,     -300, -1000, 1000, "Governor", "Feed-forward offset (DShot)"),
    PD(govKp,       0.3,   0,   10, "Governor", "P (DShot per rpm error)"),
    PD(govKi,       1.0,   0,   50, "Governor", "I (DShot per rpm*s)"),
    PD(govIntMax,   400,   0, 1500, "Governor", "Integral limit (DShot)"),
    PD(fsLandS,       5,   0,   30, "Governor", "RC lost in flight: spool-down time (s) 0 = cut"),
    PD(thrCurve,      1,   0,    1, "Governor", "1 = throttle curve through the hover point (0 = straight line)"),
    PD(rpmHover,   3080, 500, 5000, "Governor", "Hover RPM (curve passes through it)"),
    PD(thrHoverPct,  50,  15,   85, "Governor", "Throttle stick % that gives rpmHover"),
    PD(thrFlat,     0.5,   0,  0.9, "Governor", "Flattening around hover: 0 = straight segments, 0.9 = very fine near hover"),
    PD(flowOn,        1,   0,    1, "Flow", "1 = read the MechFlow module on Serial1 (RX1 = pin 0)"),
    // defaults = first flowcal on the real module (M12 -0.158, M21 -0.162, 20 ms, fit 89 %)
    PD(flowM11,       0,   -1,   1, "Flow", "Pitch-rate flow (rad/s) per motionX count - set by flowcal"),
    PD(flowM12,   -0.16,   -1,   1, "Flow", "Pitch-rate flow (rad/s) per motionY count - set by flowcal"),
    PD(flowM21,   -0.16,   -1,   1, "Flow", "Roll-rate flow (rad/s) per motionX count - set by flowcal"),
    PD(flowM22,       0,   -1,   1, "Flow", "Roll-rate flow (rad/s) per motionY count - set by flowcal"),
    PD(flowDelayMs,  20,   0,   60, "Flow", "Gyro delay matching the flow frames (ms) - set by flowcal"),
    PD(flowMinQual,  40,   0,  255, "Flow", "Lowest flow quality (0..255) used for the velocity"),
    PD(flowMinHgt, 0.08,   0,    1, "Flow", "Lowest height for the flow velocity (m)"),
    PD(flowMaxHgt,  3.0, 0.5,    4, "Flow", "Highest height for the flow velocity (m; rangefinder ~4 m indoors)"),
    PD(flowLpfHz,     5, 0.5,   30, "Flow", "Low-pass on the flow velocity (Hz)"),
    PD(posMode,       0,   0,    2, "PosHold", "0 off / 1 velocity hold only / 2 velocity + position hold"),
    PD(posSwCh,       6,   1,    8, "PosHold", "Switch channel: low = off / mid = velocity hold / high = position hold"),
    PD(posKp,       0.4,   0,    3, "PosHold", "Position P (m/s per m)"),
    PD(posMaxVel,   0.5, 0.1,    3, "PosHold", "Max speed the position loop asks for (m/s)"),
    PD(posStickVel, 1.0, 0.1,    3, "PosHold", "Speed at full stick in velocity / position hold (m/s)"),
    PD(velKp,       3.0,   0,   20, "PosHold", "Velocity P (deg tilt per m/s)"),
    PD(velKi,       1.0,   0,   20, "PosHold", "Velocity I (deg tilt per m)"),
    PD(velIntMax,     4,   0,   15, "PosHold", "Velocity integral limit (deg)"),
    PD(posMaxTilt,    8,   1,   20, "PosHold", "Max tilt the hold may command (deg)"),
    PD(posMinHgt,   0.3, 0.1,    2, "PosHold", "Hold engages only above this height (m)"),
    PD(flowEst,      1,   0,    1, "Flow", "Position estimator: 0 = low-pass + integrate, 1 = EKF (flow_ekf.h)"),
    PD(ekfAccNoise, 0.6, 0.05,  10, "Flow", "EKF: tilt-model acceleration error (m/s^2) - higher = trusts the flow more"),
    PD(ekfBiasNoise, 0.05, 0.001, 1, "Flow", "EKF: how fast the hover trim may change (m/s^2/sqrt s)"),
    PD(ekfFlowNoise, 0.3, 0.01,  2, "Flow", "EKF: flow noise (rad/s) - higher = smoother, slower"),
    PD(ekfRngNoise, 0.03, 0.005, 0.5, "Flow", "EKF: rangefinder noise (m), +2 % of range"),
    PD(ekfDrag,     0.3,   0,    3, "Flow", "EKF: velocity drag (1/s)"),
    PD(ekfGate,       5,   2,   20, "Flow", "EKF: reject flow / range frames further than this many sigmas off"),
    PD(altMode,       0,   0,    1, "AltHold", "1 = altitude hold on altSwCh: throttle stick = climb rate, centre = hold height"),
    PD(altSwCh,       6,   1,    8, "AltHold", "Switch channel: above 1300 us (mid / high) = altitude hold"),
    PD(altVzMax,    1.5, 0.2,    3, "AltHold", "Climb / descent rate at full stick (m/s)"),
    PD(altDeadzone, 0.2,   0,  0.5, "AltHold", "Stick dead zone around centre (fraction of half travel): 0.2 = 40..60 %"),
    PD(altKv,       2.0,   0,   10, "AltHold", "Climb-rate P (m/s^2 per m/s)"),
    PD(altKi,       0.5,   0,    5, "AltHold", "Climb-rate I (m/s^2 per m): learns the hover RPM"),
    PD(altKh,       0.8,   0,    5, "AltHold", "Height P (m/s per m)"),
    PD(altMaxHgt,   1.5, 0.5,  1.5, "AltHold", "Ceiling (m above the floor, at most 1.5): it will not climb above this"),
    PD(altMinHgt,   0.3, 0.1,    2, "AltHold", "Engages only above this height (m)"),
    PD(tofOn,         1,   0,    1, "Flow", "Height from: 1 = VL53L1X on Wire1 (SDA 17, SCL 16, XSHUT 15), 0 = MechFlow module. Reboot after changing"),
};

constexpr int PARAM_COUNT = sizeof(PARAM_TABLE) / sizeof(PARAM_TABLE[0]);

// ---------- EEPROM image
// Stored as (name hash, value) pairs, so adding or removing a parameter
// keeps every other saved value (calibration, mapping, gains).
// "HEL3" = 192 slots (fw 2.11+). "HEL2" = 128 slots (fw <= 2.10): still read, so an
// update keeps the saved values; the next 'save' writes the new layout.
constexpr uint32_t PARAM_MAGIC = 0x48454C33;    // "HEL3"
constexpr uint32_t PARAM_MAGIC_V2 = 0x48454C32; // "HEL2"
constexpr int PARAM_SLOTS = 192;
constexpr int PARAM_SLOTS_V2 = 128;

struct ParamEntry {
    uint32_t hash;
    float value;
};

template <int S>
struct ParamImageT {
    uint32_t magic;
    uint16_t count;
    uint16_t reserved;
    ParamEntry entries[S];
    uint32_t checksum;
};
using ParamImage = ParamImageT<PARAM_SLOTS>;
using ParamImageV2 = ParamImageT<PARAM_SLOTS_V2>;

static_assert(PARAM_COUNT <= PARAM_SLOTS, "too many parameters for the EEPROM image");
static_assert(sizeof(ParamImage) <= 4284, "EEPROM image larger than the Teensy 4.1 EEPROM");

uint32_t paramNameHash(const char *s) {
    uint32_t h = 2166136261u;
    for (; *s; s++) h = (h ^ (uint8_t)tolower(*s)) * 16777619u;
    return h;
}

template <typename I>
uint32_t paramChecksum(const I &img) {
    const uint8_t *p = (const uint8_t *)&img;
    uint32_t sum = 2166136261u;                 // FNV-1a over everything but the checksum
    for (size_t i = 0; i < offsetof(I, checksum); i++) {
        sum = (sum ^ p[i]) * 16777619u;
    }
    return sum;
}

void paramsDefaults() {
    for (int i = 0; i < PARAM_COUNT; i++) {
        *PARAM_TABLE[i].ptr = PARAM_TABLE[i].def;
    }
}

DMAMEM ParamImage paramImg;
DMAMEM ParamImageV2 paramImgV2;
bool paramsFromOldLayout = false;               // loaded from a "HEL2" image: 'save' to convert

template <typename I>
int paramsRestore(const I &img) {
    int restored = 0;
    for (int i = 0; i < PARAM_COUNT; i++) {
        uint32_t h = paramNameHash(PARAM_TABLE[i].name);
        for (int k = 0; k < img.count; k++) {
            if (img.entries[k].hash != h) continue;
            float v = img.entries[k].value;
            // Never trust a stored value outside its limits
            if (v >= PARAM_TABLE[i].minV && v <= PARAM_TABLE[i].maxV) {
                *PARAM_TABLE[i].ptr = v;
                restored++;
            }
            break;
        }
    }
    return restored;
}

// Returns the number of parameters restored (0 = nothing saved yet)
int paramsLoad() {
    paramsDefaults();
    paramsFromOldLayout = false;
    EEPROM.get(0, paramImg);
    if (paramImg.magic == PARAM_MAGIC && paramImg.count <= PARAM_SLOTS &&
        paramImg.checksum == paramChecksum(paramImg)) {
        return paramsRestore(paramImg);
    }
    EEPROM.get(0, paramImgV2);
    if (paramImgV2.magic == PARAM_MAGIC_V2 && paramImgV2.count <= PARAM_SLOTS_V2 &&
        paramImgV2.checksum == paramChecksum(paramImgV2)) {
        paramsFromOldLayout = true;
        return paramsRestore(paramImgV2);
    }
    return 0;
}

void paramsSave() {
    memset(&paramImg, 0, sizeof(paramImg));
    paramImg.magic = PARAM_MAGIC;
    paramImg.count = PARAM_COUNT;
    for (int i = 0; i < PARAM_COUNT; i++) {
        paramImg.entries[i].hash = paramNameHash(PARAM_TABLE[i].name);
        paramImg.entries[i].value = *PARAM_TABLE[i].ptr;
    }
    paramImg.checksum = paramChecksum(paramImg);
    EEPROM.put(0, paramImg);
}
ParamDef *paramFind(const char *name) {
    for (int i = 0; i < PARAM_COUNT; i++) {
        if (strcasecmp(PARAM_TABLE[i].name, name) == 0) return &PARAM_TABLE[i];
    }
    return nullptr;
}

// Returns false (and prints why) for an unknown name or a value out of range
bool paramSet(const char *name, float value) {
    ParamDef *d = paramFind(name);
    if (!d) {
        Serial.printf("ERR unknown parameter '%s'\n", name);
        return false;
    }
    if (!(value >= d->minV && value <= d->maxV)) {
        Serial.printf("ERR %s must be %g..%g\n", d->name, d->minV, d->maxV);
        return false;
    }
    *d->ptr = value;
    onParamChanged(d->name);
    Serial.printf("P,%s,%g,%g,%g,%s,%s\n", d->name, *d->ptr, d->minV, d->maxV, d->group, d->help);
    return true;
}

// P,name,value,min,max,group,help   (one per parameter, then P_END)
void paramsPrint() {
    for (int i = 0; i < PARAM_COUNT; i++) {
        const ParamDef &d = PARAM_TABLE[i];
        Serial.printf("P,%s,%g,%g,%g,%s,%s\n", d.name, *d.ptr, d.minV, d.maxV, d.group, d.help);
    }
    Serial.println("P_END");
}

inline int paramChannel(float v) {
    return constrain((int)(v + 0.5f), 1, 8);
}
