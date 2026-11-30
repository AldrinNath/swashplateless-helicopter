// =====================================================
// heli_bringup.ino - hardware bring-up for the swashplateless helicopter
//
// Teensy 4.1. Tabs:
//   config.h    pins and constants
//   params.h    tunable parameters (EEPROM)
//   status.h    RGB LED + buzzer per state / event
//   motors.h    4 kHz ISR: AS5047P + DShot300 main (pin 9) and tail (pin 8)
//   imu.h       MPU6050 3-axis attitude (Mahony)
//   rc.h        FS-iA10B PPM (pin 14)
//   sdcard.h    built-in SD: test + CSV logger
//   selftest.h  checks with PASS / WARN / FAIL per item
//   yaw.h       tail rotor yaw rate + heading loops
//   cyclic.h    roll / pitch: 1/rev torque modulation, angle + rate loops, phase sweep
//   governor.h  main rotor RPM governor (throttle stick -> RPM)
//
// RC flight (ARMED_RC): throttle stick -> RPM govMinRpm..rpmMaxStick through the
// hover point (thrCurve, off below 5 %),
// roll/pitch sticks -> angle +-cycMaxAngle (cycMode 3), yaw stick -> yaw loop.
// RC lost with the rotor up: level, spool down over fsLandS seconds, then stop.
//
// Motors only spin when ARMED:
//   from the transmitter: arm switch ON (after being seen OFF), throttle low
//   from the GUI: 'arm' (RC arm switch must be OFF), then 'mt main N' /
//   'mt tail N'; the GUI sends 'hb' every 200 ms or the motors stop.
// Disarm: switch OFF, 'disarm', 'stop', any RC arm switch change while
// GUI-armed, RC loss, GUI heartbeat loss, IMU loss or main overspeed.
//
// Type 'help' in the serial monitor, or use heli_gui.py.
// =====================================================

#include "config.h"
#include "params.h"
#include "status.h"
#include "motors.h"
#include "imu.h"
#include "rc.h"
#include "yaw.h"
#include "flow.h"
#include "tof.h"
#include "cyclic.h"
#include "governor.h"
#include "althold.h"
#include "sdcard.h"
#include "selftest.h"

// ---------- arming
enum ArmSource : uint8_t { ARM_NONE = 0, ARM_RC = 1, ARM_GUI = 2 };

ArmSource armSource = ARM_NONE;
ArmSource failsafeSource = ARM_NONE;
bool armSwitchSeenOff = false;
bool prevArmSwitch = false;
bool guiArmSwitchState = false;
uint32_t lastHeartbeatMs = 0;
bool calibrating = false;

uint16_t guiMainCmd = 0;
uint16_t guiTailCmd = 0;
float guiRpmSp = 0;          // 'mt rpm N': governor test from the GUI

// RC-lost landing: level + spool down instead of an instant cut
bool fsLanding = false;
float landSp = 0;
float landStartSp = 0;

// ---------- streaming
bool guiStream = false;
uint32_t lastTelemetryUs = 0;
uint32_t lastLogUs = 0;
uint32_t isrMaxShown = 0;

char inputBuffer[96];
uint8_t inputIndex = 0;

// =====================================================
// PARAMETER HOOK
// =====================================================

void onParamChanged(const char *name) {
    if (!strcasecmp(name, "dlpf") || !strcasecmp(name, "accelRange") || !strcasecmp(name, "gyroRange")) {
        if (imuOk) {
            imuConfigure();
            Serial.println("E,IMU,reconfigured - run 'cal' to refresh the gyro bias");
        }
    }
    if (!strcasecmp(name, "imuRot") || !strcasecmp(name, "imuFlip")) {
        if (imuOk) imuResetAttitude();
    }
    if (!strcasecmp(name, "dshotHz")) {
        motorsSetRate(P.dshotHz);
    }
    if (!strcasecmp(name, "buzzerHz") && buzzerIsOn) {
        analogWriteFrequency(PIN_BUZZER, P.buzzerHz);
    }
}

// =====================================================
// ARMING / STATE MACHINE
// =====================================================

const char *armBlockReason(ArmSource src) {
    if (calibrating) return "calibrating";
    if (faultImu) return "IMU fault (run selftest)";
    if (faultEnc) return "encoder fault (run selftest)";
    if (!imuFresh()) return "IMU not delivering data";
    if (!gyroCalibrated) return "gyro not calibrated ('cal')";
    if (sysState == ST_FAILSAFE) return "in FAILSAFE - disarm first";
    if (src == ARM_RC && rcThrottle() * 100.0f > P.armThrPct) return "throttle stick not low";
    if (src == ARM_GUI && rcOk() && rcArmSwitch()) return "RC arm switch is ON";
    return nullptr;
}

SysState idleState() {
    if (faultImu || faultEnc) return ST_FAULT;
    if (!rcOk()) return ST_NO_RC;
    return ST_READY;
}

void disarm(const char *reason) {
    motorsStop();
    fsLanding = false;
    guiMainCmd = guiTailCmd = 0;
    guiRpmSp = 0;
    armSource = ARM_NONE;
    setState(idleState(), reason);
}

void failsafe(const char *reason) {
    motorsStop();
    fsLanding = false;
    guiMainCmd = guiTailCmd = 0;
    guiRpmSp = 0;
    failsafeSource = armSource;
    armSource = ARM_NONE;
    setState(ST_FAILSAFE, reason);
}

// RC lost while flying: keep the loops running, level, ramp the RPM down
void startLanding() {
    failsafeSource = ARM_RC;
    armSource = ARM_NONE;
    fsLanding = true;
    landStartSp = landSp = gov.sp;
    cyc.guiRoll = cyc.guiPitch = 0;
    setState(ST_FAILSAFE, "RC lost - levelling and spooling down");
}

bool tryArm(ArmSource src) {
    const char *why = armBlockReason(src);
    if (why) {
        beep(BP_ERROR);
        Serial.printf("E,ARM,refused: %s\n", why);
        if (src == ARM_RC) armSwitchSeenOff = false;    // flip the switch off and on again
        return false;
    }
    armSource = src;
    guiMainCmd = guiTailCmd = 0;
    if (src == ARM_GUI) {
        lastHeartbeatMs = millis();
        guiArmSwitchState = rcOk() && rcArmSwitch();
    }
    setState(src == ARM_RC ? ST_ARMED_RC : ST_ARMED_GUI, src == ARM_RC ? "arm switch" : "GUI");
    if (src == ARM_RC && P.rcFlightModes > 0.5f)
        Serial.println("E,ARM,flight modes: yaw HEADING HOLD, cyclic ANGLE (rcFlightModes 1)");
    else
        Serial.printf("E,ARM,modes from params: yaw %d, cyclic %d\n", yawModeNow(), (int)(P.cycMode + 0.5f));
    return true;
}

void updateArming() {
    bool rc = rcOk();
    bool sw = rc && rcArmSwitch();
    if (rc && !sw) armSwitchSeenOff = true;

    if (overspeedTrip) {
        overspeedTrip = false;
        failsafe("main overspeed");
    }

    switch (sysState) {
        case ST_ARMED_RC:
            if (yawRunawayDetected()) failsafe("yaw runaway - check tailDir");
            else if (cyclicTiltExceeded()) failsafe("tilt limit");
            else if (!rc) {
                bool flying = P.govOn > 0.5f && gov.active && fabsf(rpmFiltered) > P.cycOffRpm;
                if (flying && P.fsLandS > 0) startLanding();
                else failsafe("RC signal lost");
            }
            else if (!sw) disarm("arm switch off");
            else if (!imuFresh()) failsafe("IMU stopped");
            break;

        case ST_ARMED_GUI:
            if (yawRunawayDetected()) failsafe("yaw runaway - check tailDir");
            else if (cyclicTiltExceeded()) failsafe("tilt limit");
            else if (millis() - lastHeartbeatMs > GUI_HEARTBEAT_MS) failsafe("GUI heartbeat lost");
            else if (rc && sw != guiArmSwitchState) disarm("RC arm switch moved");
            else if (!imuFresh()) failsafe("IMU stopped");
            break;

        case ST_FAILSAFE:
            if (fsLanding) {
                // a tilt / yaw problem during the landing still cuts at once
                if (yawRunawayDetected() || cyclicTiltExceeded() || !imuFresh()) {
                    fsLanding = false;
                    Serial.println("E,FAILSAFE,landing aborted - motors cut");
                }
            }
            if (!fsLanding) motorsStop();
            // RC failsafe clears itself once the link is back with the switch OFF
            // (switch OFF during a landing = pilot kill)
            if (failsafeSource == ARM_RC && rc && !sw) {
                fsLanding = false;
                motorsStop();
                failsafeSource = ARM_NONE;
                setState(idleState(), "RC back, switch off");
            }
            break;

        case ST_BOOT:
        case ST_CALIBRATING:
            break;

        default: {
            SysState idle = idleState();
            if (idle != sysState) setState(idle, rc ? "RC ok" : "RC not detected");
            if (rc && sw && !prevArmSwitch && armSwitchSeenOff) tryArm(ARM_RC);
            break;
        }
    }

    prevArmSwitch = sw;
}

// ---------- automatic flight logging (param logAuto)
// One LOGnnn.CSV per flight: opened on arming, closed on disarm. A failsafe
// keeps recording (the interesting part) until the pilot disarms / the state
// returns to idle. A log started by hand ('log start') is left alone.
extern const char *ROW_HEADER;
bool autoLogOwned = false;
bool autoLogPrevFlight = false;

void autoLogService() {
    bool flight = sysState == ST_ARMED_RC || sysState == ST_ARMED_GUI || sysState == ST_FAILSAFE;
    if (!sdLogActive) autoLogOwned = false;           // stopped by hand or by an error

    if (flight && !autoLogPrevFlight && P.logAuto > 0.5f && !sdLogActive) {
        if (logStart(ROW_HEADER, true)) {
            autoLogOwned = true;
            Serial.printf("E,LOG,auto start %s\n", logName);
        } else {
            Serial.println("E,LOG,auto start FAILED - no SD card? (flying without a log)");
        }
    }
    if (!flight && autoLogPrevFlight && autoLogOwned) {
        logStop(true);
        autoLogOwned = false;
    }
    autoLogPrevFlight = flight;
}

// Throttle stick -> RPM: off below 5 %, then govMinRpm .. rpmMaxStick.
// thrCurve 1: the curve passes through (thrHoverPct, rpmHover) and is flattened
// there by thrFlat, so the stick has fine height control around hover and still
// reaches govMinRpm / rpmMaxStick at the ends:
//   u = stick position relative to hover, -1 (5 %) .. 0 (hover) .. +1 (100 %)
//   v = (1 - thrFlat)*u + thrFlat*u^3     (slope at hover = 1 - thrFlat)
//   rpm = rpmHover + v * (rpmHover - govMinRpm  or  rpmMaxStick - rpmHover)
float stickToRpm(float thr) {
    float s = constrain((thr - 0.05f) / 0.95f, 0.0f, 1.0f);
    float lo = P.govMinRpm, hi = P.rpmMaxStick;
    float h = (P.thrHoverPct - 5.0f) / 95.0f;
    if (P.thrCurve < 0.5f || !(P.rpmHover > lo && P.rpmHover < hi)) return lo + s * (hi - lo);
    float u = s < h ? (s - h) / h : (s - h) / (1.0f - h);
    float k = P.thrFlat;
    float v = (1.0f - k) * u + k * u * u * u;
    return v < 0 ? P.rpmHover + v * (P.rpmHover - lo) : P.rpmHover + v * (hi - P.rpmHover);
}

float rcRpmTarget() {
    float thr = rcThrottle();
    if (thr < 0.05f) return 0;
    return stickToRpm(thr);
}

// RPM the governor should hold right now (0 = governor off)
float rpmTargetNow() {
    if (P.govOn < 0.5f) return 0;
    if (sysState == ST_ARMED_RC) return altRpmTarget(rcRpmTarget());   // altitude hold or the stick
    if (sysState == ST_ARMED_GUI) return guiRpmSp;
    if (sysState == ST_FAILSAFE && fsLanding) return landSp;
    return 0;
}

void updateOutputs() {
    bool landing = sysState == ST_FAILSAFE && fsLanding;
    mainDirect = gov.active;             // governor output goes to the ESC without the slow ramp

    if (sysState == ST_ARMED_RC || landing) {
        float thr = rcThrottle();
        if (P.govOn > 0.5f) mainTarget = gov.out;
        else mainTarget = thr < 0.03f ? 0.0f : (float)DSHOT_MIN + thr * (P.mainMax - (float)DSHOT_MIN);
        mainEnabled = !overspeedTrip;    // the ISR's cut wins until updateArming sees it

        uint16_t mainNow = mainCmdOut;
        if (yawModeNow() > 0) {
            tailTarget = (uint16_t)yaw.tailOut;
            tailEnabled = yaw.tailOut > 0;
        } else if (mainNow > 0) {
            float tail = yawFeedForward(mainNow) + (landing ? 0 : rcStick(P.chYaw)) * P.tailYaw;
            tailTarget = (uint16_t)constrain(tail, (float)DSHOT_MIN, P.tailMax);
            tailEnabled = true;
        } else {
            tailTarget = 0;
            tailEnabled = false;
        }
    } else if (sysState == ST_ARMED_GUI) {
        mainTarget = (guiRpmSp > 0 && P.govOn > 0.5f) ? gov.out : guiMainCmd;
        mainEnabled = !overspeedTrip;    // the ISR's cut wins until updateArming sees it
        if (yawModeNow() > 0) {
            tailTarget = (uint16_t)yaw.tailOut;     // GUI tail slider ignored in closed loop
            tailEnabled = yaw.tailOut > 0;
        } else {
            tailTarget = guiTailCmd;
            tailEnabled = guiTailCmd > 0;
        }
    } else {
        motorsStop();
    }
}

// =====================================================
// TELEMETRY (GUI stream and SD log share one row format)
// =====================================================

const char *ROW_HEADER =
    "ms,state,roll,pitch,yaw,p,q,r,ax,ay,az,vibx,viby,vibz,imuhz,accok,"
    "rpm,enc,encerr,encjump,mainc,tailc,rcok,rcn,rcfps,"
    "ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8,thr,armsw,mode,sdlog,isrus,temp,"
    "ymode,yact,ysp,rsp,rf,yff,yp,yi,yd,"
    "cmode,cact,rollsp,pitchsp,prsp,qrsp,pf,qf,cycr,cycp,cph,swp,asat,gsat,"
    "rpmsp,rpmtg,govo,govi,land,wdot,ysc,clim,"
    "fq,frng,fhgt,ffx,ffy,fgq,fgp,fvx,fvy,fpx,fpy,phm,phr,php,fpsi,"
    "fvxm,fvym,ekr,ekp,ekh,ekvz,ekg,ekbz,alm,alh,alvs,ala,alrpm,alrpmi,csat";
int formatRow(char *buf, size_t n) {
    return snprintf(buf, n,
        "%lu,%u,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.0f,%d,"
        "%.0f,%u,%lu,%lu,%u,%u,%d,%d,%.0f,"
        "%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.3f,%d,%d,%d,%.1f,%.1f,"
        "%d,%d,%.2f,%.1f,%.1f,%.0f,%.1f,%.1f,%.1f,"
        "%d,%d,%.2f,%.2f,%.1f,%.1f,%.2f,%.2f,%.0f,%.0f,%.1f,%d,%lu,%lu,"
        "%.0f,%.0f,%.0f,%.1f,%d,%.0f,%.2f,%.0f,"
        "%u,%ld,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%d,%.2f,%.2f,%.0f,"
        "%.3f,%.3f,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%d,%.3f,%.2f,%.2f,%.0f,%.0f,%.2f",
        millis(), (unsigned)sysState, rollDeg, pitchDeg, yawDeg, gyrB[0], gyrB[1], gyrB[2],
        accB[0], accB[1], accB[2], vibRms[0], vibRms[1], vibRms[2], imuRateHz, imuAccelUsed ? 1 : 0,
        mainRpm(), (unsigned)encAngle, (unsigned long)encErrors, (unsigned long)encJumps,
        (unsigned)mainCmdOut, (unsigned)tailCmdOut, rcOk() ? 1 : 0, rcCount, rcFps,
        rcUs[0], rcUs[1], rcUs[2], rcUs[3], rcUs[4], rcUs[5], rcUs[6], rcUs[7],
        rcThrottle(), rcArmSwitch() ? 1 : 0, rcModeSwitch(), sdLogActive ? 1 : 0,
        isrMaxShown * 1e6f / F_CPU_ACTUAL, imuTempC,
        yawModeNow(), yaw.active ? 1 : 0, yaw.hdgSp, yaw.rateSp, yaw.rateF, yaw.ff, yaw.pTerm, yaw.iTerm, yaw.dTerm,
        cyc.mode, cyc.active ? 1 : 0, axR.angSp, axP.angSp, axR.rateSp, axP.rateSp, axR.rateF, axP.rateF,
        cycOvActive ? cycOvAmp * cosf(cycOvPhase) : axR.u, cycOvActive ? cycOvAmp * sinf(cycOvPhase) : axP.u,
        cyc.phaseDeg, sweep.running ? 1 : 0, (unsigned long)imuAccelSat, (unsigned long)imuGyroSat,
        gov.sp, gov.target, gov.out, gov.integ, fsLanding ? 1 : 0, yaw.wdot, yaw.sched,
        cyc.ampLimit,
        (unsigned)flow.quality, (long)flow.rangeMm, flow.hgt, flow.fx, flow.fy, flow.gq, flow.gp,
        flow.vx, flow.vy, flow.px, flow.py, posHoldLogMode(), ph.rollSp, ph.pitchSp, flowPsiDeg(),
        flow.vxRaw, flow.vyRaw, flow.trimRoll, flow.trimPitch, flow.ekfH, flow.ekfVz, flow.ekfRatio,
        ekf.x[FlowEkf::BZ], altLogMode(), alt.hSp, alt.vzSp, alt.aCmd, alt.rpmCmd, alt.rpmI, cyc.satFrac);
}

void serviceStreams() {
    uint32_t now = micros();
    static char row[640];

    if (guiStream && now - lastTelemetryUs >= 20000) {          // 50 Hz
        lastTelemetryUs = now;
        isrMaxShown = isrMaxCycles;
        isrMaxCycles = 0;
        formatRow(row, sizeof(row));
        Serial.print("T,");
        Serial.println(row);
    }

    if (sdLogActive && now - lastLogUs >= (uint32_t)(1e6f / P.logHz)) {
        lastLogUs = now;
        formatRow(row, sizeof(row));
        logAppend(row);
    }
}

// =====================================================
// IDENTIFICATION TEST FILE (IDnnn.CSV, written after a 'cycid' run)
// Line 1: '# key=value ...' test + controller settings, line 2: column names,
// then one row per IMU sample. At most one 4 KB block every 10 ms, so the
// control loop keeps running while the rotor is still turning.
// =====================================================

File cidFile;
char cidName[16] = "";
uint32_t cidLastWriteMs = 0;
uint32_t cidTimeUs = 0;

void cidService() {
    if (!cid.saving) return;
    if (!cidFile) {
        if (!sdOk && !sdInit()) {
            cid.saving = false;
            Serial.println("CID_ABORT,no SD card - recording lost");
            beep(BP_ERROR);
            return;
        }
        for (int i = 1; i < 1000; i++) {
            snprintf(cidName, sizeof(cidName), "ID%03d.CSV", i);
            if (!SD.exists(cidName)) break;
        }
        cidFile = SD.open(cidName, FILE_WRITE);
        if (!cidFile) {
            cid.saving = false;
            Serial.println("CID_ABORT,cannot create the file on the SD card");
            beep(BP_ERROR);
            return;
        }
        bool pitch = cid.axis == 1;
        cidFile.printf("# fw=%s axis=%d type=%d amp=%.0f f0=%.3f f1=%.3f dur=%.2f lead=%.2f mode=%d "
                       "angKp=%.4f rateKp=%.4f rateKi=%.4f rateKd=%.5f lpf=%.1f notch=%d notchQ=%.2f "
                       "cycMax=%.0f baseFrac=%.2f intMax=%.0f maxRate=%.0f maxAngle=%.0f phase=%.1f "
                       "deadFrac=%.3f deadW=%.0f\n",
                       FW_VERSION, cid.axis, cid.type, cid.amp, cid.f0, cid.f1, cid.dur, CID_LEAD, cid.mode,
                       pitch ? P.pitchAngKp : P.rollAngKp, pitch ? P.pitchRateKp : P.rollRateKp,
                       pitch ? P.pitchRateKi : P.rollRateKi, pitch ? P.pitchRateKd : P.rollRateKd,
                       P.cycLpfHz, P.cycNotch > 0.5f ? 1 : 0, P.cycNotchQ,
                       P.cycMax, P.cycBaseFrac, P.cycIntMax, P.cycMaxRate, P.cycMaxAngle, cyc.phaseDeg,
                       P.cycDeadFrac, P.cycDeadW);
        cidFile.println("t,u,exc,rate,ratef,angle,rsp,rate2,rpm,base");
        cidTimeUs = 0;
        cidLastWriteMs = millis();
        return;
    }
    if (millis() - cidLastWriteMs < 10) return;
    cidLastWriteMs = millis();

    static char block[4096];
    size_t o = 0;
    while (cid.saved < cid.n && o + 96 < sizeof(block)) {
        const CidSample &s = cidBuf[cid.saved];
        if (cid.saved > 0) cidTimeUs += s.dtUs;
        o += snprintf(block + o, sizeof(block) - o, "%.4f,%d,%d,%.1f,%.1f,%.2f,%.1f,%.1f,%u,%u\n",
                      cidTimeUs * 1e-6, s.u, s.exc, s.rate * 0.1f, s.rateF * 0.1f, s.ang * 0.01f,
                      s.rsp * 0.1f, s.rate2 * 0.1f, s.rpm, s.base);
        cid.saved++;
    }
    cidFile.write(block, o);
    if (cid.saved >= cid.n) {
        cidFile.close();
        cid.saving = false;
        beep(BP_LOG_STOP);
        Serial.printf("CID_SAVED,%s,%d\n", cidName, cid.n);
    }
}

// =====================================================
// COMMANDS
// =====================================================

void printStatus() {
    Serial.printf("S,state=%s,arm=%d,imu=%d,enc=%d,rc=%d,sd=%d,log=%d,gyrocal=%d\n",
                  STATE_NAMES[sysState], armSource, faultImu ? 0 : 1, faultEnc ? 0 : 1,
                  rcOk() ? 1 : 0, sdOk ? 1 : 0, sdLogActive ? 1 : 0, gyroCalibrated ? 1 : 0);
    Serial.printf("  attitude roll %.1f pitch %.1f yaw %.1f deg | rates %.1f %.1f %.1f deg/s\n",
                  rollDeg, pitchDeg, yawDeg, gyrB[0], gyrB[1], gyrB[2]);
    Serial.printf("  accel %.3f %.3f %.3f g | vib %.3f %.3f %.3f g | IMU %.0f Hz, i2c err %lu, sat g/a %lu/%lu, gated %lu\n",
                  accB[0], accB[1], accB[2], vibRms[0], vibRms[1], vibRms[2], imuRateHz,
                  imuI2cErrors, imuGyroSat, imuAccelSat, imuGated);
    Serial.printf("  main %.0f RPM, cmd %u | tail cmd %u | encoder angle %u err %lu jumps %lu\n",
                  mainRpm(), mainCmdOut, tailCmdOut, encAngle, encErrors, encJumps);
    Serial.printf("  RC %s %d ch %.0f fps | thr %.0f%% arm %s mode %d\n",
                  rcOk() ? "OK" : "LOST", rcCount, rcFps, rcThrottle() * 100.0f,
                  rcArmSwitch() ? "ON" : "off", rcModeSwitch());
}

void printHelp() {
    Serial.println(
        "---- heli_bringup commands ----\n"
        "status | selftest [full] | cal | level | yawzero\n"
        "yawsp <deg> | yawrate <deg/s> yaw setpoints (heading hold / rate mode)\n"
        "att <roll> <pitch> | crate <p> <q> | cycol <roll_amp> <pitch_amp>   cyclic setpoints\n"
        "cycsweep [amp steps pulse_ms rest_ms] | cycstop   cyclic phase identification\n"
        "cycid <roll|pitch> <chirp|square|prbs> <amp> <f0> <f1> <s>   1 kHz identification run -> IDnnn.CSV\n"
        "flow | flowzero | flowcal start|stop|apply   optical flow status, zero position, rotation calibration\n"
        "acccal | acccal reset         6-side accel calibration (one side per call)\n"
        "accdiag                       raw accel in all ranges + calibration in use\n"
        "arm | disarm | stop | hb | mt main <0-2047> | mt tail <0-2047> | mt rpm <rpm>\n"
        "escbeep main|tail [1-5]       ESC identification beep (motor stopped)\n"
        "enc                           encoder AGC / magnet check\n"
        "rc                            print RC channels\n"
        "sd info | sd test | sd ls | sd get <file> | log start | log stop\n"
        "led red|green|blue|yellow|cyan|magenta|white|off [s]\n"
        "beep <name> | preview <STATE> | table\n"
        "params | set <name> <value> | save | defaults\n"
        "gui on|off | help | reboot");
}

void cmdCalibrate() {
    if (armSource != ARM_NONE) {
        Serial.println("ERR disarm first");
        return;
    }
    calibrating = true;
    setState(ST_CALIBRATING, "gyro calibration");
    bool ok = imuOk && imuCalibrateGyro();
    if (ok) {
        gyroCalibrated = true;
        imuResetAttitude();
        beep(BP_CAL_DONE);
    } else {
        beep(BP_ERROR);
    }
    calibrating = false;
    setState(idleState(), ok ? "calibrated" : "calibration failed");
    Serial.println(ok ? "OK cal" : "ERR cal failed");
}

LedColor colorByName(const char *s) {
    for (int i = 0; i < 8; i++) if (!strcasecmp(COLOR_NAMES[i], s)) return (LedColor)i;
    return (LedColor)255;
}

void processCommand(char *line) {
    char *cmd = strtok(line, " ");
    if (!cmd) return;
    char *a1 = strtok(nullptr, " ");
    char *a2 = strtok(nullptr, " ");

    if (!strcasecmp(cmd, "hb")) {                       // GUI heartbeat (silent)
        lastHeartbeatMs = millis();
        return;
    }

    if (!strcasecmp(cmd, "help")) printHelp();
    else if (!strcasecmp(cmd, "status")) printStatus();
    else if (!strcasecmp(cmd, "params")) paramsPrint();
    else if (!strcasecmp(cmd, "table")) statusPrintTable();
    else if (!strcasecmp(cmd, "gui")) {
        guiStream = a1 && !strcasecmp(a1, "on");
        if (guiStream) {
            Serial.printf("V,%s,%s\n", FW_NAME, FW_VERSION);
            Serial.print("H,");
            Serial.println(ROW_HEADER);
            Serial.printf("E,STATE,%s,%s,connected\n", STATE_NAMES[sysState], STATE_NAMES[sysState]);
        }
    }
    else if (!strcasecmp(cmd, "set")) {
        if (!a1 || !a2) Serial.println("ERR set <name> <value>");
        else if (armSource != ARM_NONE && (!strcasecmp(a1, "imuRot") || !strcasecmp(a1, "imuFlip") ||
                 !strncasecmp(a1, "ch", 2))) Serial.println("ERR disarm before changing mapping");
        else paramSet(a1, atof(a2));
    }
    else if (!strcasecmp(cmd, "save")) {
        if (armSource != ARM_NONE) { Serial.println("ERR disarm first"); return; }
        paramsSave();
        Serial.println("OK saved to EEPROM");
        beep(BP_CLICK);
    }
    else if (!strcasecmp(cmd, "defaults")) {
        if (armSource != ARM_NONE) { Serial.println("ERR disarm first"); return; }
        paramsDefaults();
        if (imuOk) { imuConfigure(); imuResetAttitude(); }
        paramsPrint();
        Serial.println("OK defaults loaded (not saved)");
    }
    else if (!strcasecmp(cmd, "selftest")) {
        if (armSource != ARM_NONE) { Serial.println("ERR disarm first"); return; }
        runSelfTest(a1 && !strcasecmp(a1, "full"));
        if (sysState != ST_FAILSAFE) setState(idleState(), "selftest");
    }
    else if (!strcasecmp(cmd, "cal")) cmdCalibrate();
    else if (!strcasecmp(cmd, "level")) {
        if (armSource != ARM_NONE) { Serial.println("ERR disarm first"); return; }
        if (imuLevel()) Serial.printf("OK level trims roll %.2f pitch %.2f (use 'save')\n", P.trimRoll, P.trimPitch);
        else Serial.println("ERR level failed (IMU)");
    }
    else if (!strcasecmp(cmd, "acccal")) {
        if (armSource != ARM_NONE) { Serial.println("ERR disarm first"); return; }
        if (!imuOk) { Serial.println("ERR IMU not found"); return; }
        if (a1 && !strcasecmp(a1, "reset")) {
            acalMask = 0;
            Serial.println("ACAL,0,-1,0,0,0");
            Serial.println("OK accel calibration restarted");
            return;
        }
        int r = imuAccelCaptureSide();
        if (r < 0) beep(BP_ERROR);
        else if (r == 0) beep(BP_CLICK);
        else {
            beep(BP_CAL_DONE);
            Serial.println("OK accel calibrated - run 'level' on a flat surface, then 'save'");
            testImu();                     // clears the IMU fault if |a| is now ~1 g
            if (sysState != ST_FAILSAFE) setState(idleState(), "accel calibrated");
        }
    }
    else if (!strcasecmp(cmd, "accdiag")) {
        if (armSource != ARM_NONE) { Serial.println("ERR disarm first"); return; }
        if (!imuOk) { Serial.println("ERR IMU not found"); return; }
        Serial.println("E,IMU,accel diagnostics - keep still for ~5 s");
        imuAccelDiag();
        imuResetAttitude();
        Serial.println("OK accdiag");
    }
    else if (!strcasecmp(cmd, "yawzero")) {
        imuResetYaw();
        yawDeg = 0;
        yaw.hdgSp = 0;
        Serial.println("OK yaw zeroed");
    }
    else if (!strcasecmp(cmd, "att")) {
        if (!a1 || !a2) { Serial.println("ERR att <roll_deg> <pitch_deg>"); return; }
        cyc.guiRoll = constrain(atof(a1), -P.cycMaxAngle, P.cycMaxAngle);
        cyc.guiPitch = constrain(atof(a2), -P.cycMaxAngle, P.cycMaxAngle);
        Serial.printf("OK attitude setpoint roll %.1f pitch %.1f%s\n", cyc.guiRoll, cyc.guiPitch, cyc.mode == 3 ? "" : " (used in cycMode 3)");
    }
    else if (!strcasecmp(cmd, "crate")) {
        if (!a1 || !a2) { Serial.println("ERR crate <p_dps> <q_dps>"); return; }
        cyc.guiRateR = constrain(atof(a1), -P.cycMaxRate, P.cycMaxRate);
        cyc.guiRateP = constrain(atof(a2), -P.cycMaxRate, P.cycMaxRate);
        Serial.printf("OK rate setpoint p %.1f q %.1f%s\n", cyc.guiRateR, cyc.guiRateP, cyc.mode == 2 ? "" : " (used in cycMode 2)");
    }
    else if (!strcasecmp(cmd, "cycol")) {
        if (!a1 || !a2) { Serial.println("ERR cycol <roll_amp> <pitch_amp>"); return; }
        cyc.olR = constrain(atof(a1), -P.cycMax, P.cycMax);
        cyc.olP = constrain(atof(a2), -P.cycMax, P.cycMax);
        Serial.printf("OK open-loop cyclic roll %.0f pitch %.0f%s\n", cyc.olR, cyc.olP, cyc.mode == 1 ? "" : " (used in cycMode 1)");
    }
    else if (!strcasecmp(cmd, "cycsweep")) {
        if (sysState != ST_ARMED_GUI) { Serial.println("ERR arm from the GUI and run the main motor first"); beep(BP_ERROR); return; }
        char *a3 = strtok(nullptr, " ");
        char *a4 = strtok(nullptr, " ");
        float amp = a1 ? atof(a1) : 200;
        int steps = a2 ? atoi(a2) : 12;
        uint32_t pulse = a3 ? atoi(a3) : 250;
        uint32_t rest = a4 ? atoi(a4) : 1500;
        if (!sweepStart(amp, steps, pulse, rest)) beep(BP_ERROR);
    }
    else if (!strcasecmp(cmd, "cycid")) {
        // cycid <roll|pitch> <chirp|square|prbs> <amp> <f0> <f1> <seconds>
        if (sysState != ST_ARMED_GUI) { Serial.println("ERR arm from the GUI and run the main motor first"); beep(BP_ERROR); return; }
        char *a3 = strtok(nullptr, " ");
        char *a4 = strtok(nullptr, " ");
        char *a5 = strtok(nullptr, " ");
        char *a6 = strtok(nullptr, " ");
        int axis = (a1 && (!strcasecmp(a1, "roll") || !strcmp(a1, "0"))) ? 0 : 1;
        int type = 0;
        if (a2 && (!strcasecmp(a2, "square") || !strcmp(a2, "1"))) type = 1;
        else if (a2 && (!strcasecmp(a2, "prbs") || !strcmp(a2, "2"))) type = 2;
        if (!cidStart(axis, type, a3 ? atof(a3) : 150, a4 ? atof(a4) : 0.5f, a5 ? atof(a5) : 30, a6 ? atof(a6) : 10))
            beep(BP_ERROR);
    }
    else if (!strcasecmp(cmd, "flow")) { flowPrintStatus(); tofPrintStatus(); }
    else if (!strcasecmp(cmd, "flowzero")) { flowZero(); Serial.println("OK flow position zeroed"); }
    else if (!strcasecmp(cmd, "flowcal")) {
        if (a1 && !strcasecmp(a1, "start")) {
            if (armSource != ARM_NONE) { Serial.println("ERR disarm first (rotor stopped)"); return; }
            flowCalStart();
        }
        else if (a1 && !strcasecmp(a1, "stop")) flowCalStop();
        else if (a1 && !strcasecmp(a1, "apply")) flowCalApply();
        else Serial.println("ERR flowcal start|stop|apply");
    }
    else if (!strcasecmp(cmd, "cycstop")) {
        sweepAbort("stopped by user");
        cidAbort("stopped by user");
        cyc.olR = cyc.olP = 0;
        Serial.println("OK cyclic test stopped");
    }
    else if (!strcasecmp(cmd, "yawsp")) {
        if (!a1) { Serial.println("ERR yawsp <deg>"); return; }
        yaw.hdgSp = wrap180(atof(a1));
        Serial.printf("OK heading setpoint %.1f%s\n", yaw.hdgSp, yawModeNow() == 2 ? "" : " (only used in yawMode 2)");
    }
    else if (!strcasecmp(cmd, "yawrate")) {
        if (!a1) { Serial.println("ERR yawrate <deg/s>"); return; }
        yaw.guiRate = constrain(atof(a1), -P.yawRateMax, P.yawRateMax);
        Serial.printf("OK rate setpoint %.1f%s\n", yaw.guiRate, yawModeNow() == 1 ? "" : " (only used in yawMode 1)");
    }
    else if (!strcasecmp(cmd, "arm")) {
        if (armSource != ARM_NONE) Serial.println("OK already armed");
        else if (tryArm(ARM_GUI)) Serial.println("OK armed (GUI)");
    }
    else if (!strcasecmp(cmd, "disarm") || !strcasecmp(cmd, "stop")) {
        failsafeSource = ARM_NONE;
        disarm(cmd);
        Serial.println("OK disarmed");
    }
    else if (!strcasecmp(cmd, "mt")) {
        if (sysState != ST_ARMED_GUI) { Serial.println("ERR arm from the GUI first ('arm')"); beep(BP_ERROR); return; }
        if (!a1 || !a2) { Serial.println("ERR mt main|tail <value>"); return; }
        int v = atoi(a2);
        if (v != 0 && v < DSHOT_MIN) v = DSHOT_MIN;
        if (!strcasecmp(a1, "rpm")) {
            guiRpmSp = constrain(atof(a2), 0.0f, P.rpmMaxStick);
            if (guiRpmSp > 0 && guiRpmSp < 200) guiRpmSp = 200;
            Serial.printf("OK governor target %.0f rpm%s\n", guiRpmSp, P.govOn > 0.5f ? "" : " (govOn = 0: ignored)");
        } else if (!strcasecmp(a1, "main")) {
            guiRpmSp = 0;                        // direct throttle again
            guiMainCmd = (uint16_t)constrain(v, 0, (int)P.mainMax);
            Serial.printf("OK main %u\n", guiMainCmd);
        } else if (!strcasecmp(a1, "tail")) {
            guiTailCmd = (uint16_t)constrain(v, 0, (int)P.tailMax);
            Serial.printf("OK tail %u\n", guiTailCmd);
        } else Serial.println("ERR mt main|tail <value>");
    }
    else if (!strcasecmp(cmd, "escbeep")) {
        if (armSource != ARM_NONE) { Serial.println("ERR disarm first"); return; }
        int tone = a2 ? constrain(atoi(a2), 1, 5) : 1;
        if (a1 && !strcasecmp(a1, "main")) escBeacon(0, tone);
        else if (a1 && !strcasecmp(a1, "tail")) escBeacon(1, tone);
        else { Serial.println("ERR escbeep main|tail [1-5]"); return; }
        Serial.printf("OK beacon %d sent to %s ESC\n", tone, a1);
    }
    else if (!strcasecmp(cmd, "enc")) {
        uint16_t agcReg, mag;
        bool ok = encReadDiag(agcReg, mag);
        Serial.printf("ENC,%d,%u,%u,%d,%d,%d,%d,%lu,%lu\n", ok ? 1 : 0, agcReg & 0xFF, mag,
                      (agcReg >> 8) & 1, (agcReg >> 9) & 1, (agcReg >> 10) & 1, (agcReg >> 11) & 1,
                      encErrors, encJumps);
    }
    else if (!strcasecmp(cmd, "rc")) {
        Serial.printf("RC %s, %d channels, %.0f fps, bad %lu:", rcOk() ? "OK" : "LOST", rcCount, rcFps, rcBadFrames);
        for (int i = 0; i < RC_MAX_CH; i++) Serial.printf(" %.0f", rcUs[i]);
        Serial.println();
    }
    else if (!strcasecmp(cmd, "sd")) {
        if (a1 && !strcasecmp(a1, "ls")) sdList();
        else if (a1 && !strcasecmp(a1, "get")) {
            if (!a2) Serial.println("GERR,usage: sd get LOG001.CSV");
            else if (armSource != ARM_NONE || sysState == ST_FAILSAFE) Serial.println("GERR,disarm first");
            else sdSendFile(a2);
        }
        else if (a1 && !strcasecmp(a1, "test")) {
            if (armSource != ARM_NONE) { Serial.println("ERR disarm first"); return; }
            testSd(true);
        } else {
            sdInit();
            Serial.printf("SD,%d,%.2f,%.2f\n", sdOk ? 1 : 0, sdTotalBytes / 1e9, sdUsedBytes / 1e9);
        }
    }
    else if (!strcasecmp(cmd, "log")) {
        if (a1 && !strcasecmp(a1, "start")) {
            if (logStart(ROW_HEADER)) Serial.printf("OK logging to %s\n", logName);
            else { Serial.println("ERR could not start log (SD?)"); beep(BP_ERROR); }
        } else if (a1 && !strcasecmp(a1, "stop")) {
            logStop();
            Serial.println("OK log stopped");
        } else Serial.println("ERR log start|stop");
    }
    else if (!strcasecmp(cmd, "led")) {
        LedColor c = a1 ? colorByName(a1) : (LedColor)255;
        if (c == 255) { Serial.println("ERR led <colour> [seconds]"); return; }
        ledTest(c, a2 ? atof(a2) : 2.0f);
        Serial.printf("OK led %s\n", COLOR_NAMES[c]);
    }
    else if (!strcasecmp(cmd, "beep")) {
        if (a1 && beepByName(a1)) Serial.printf("OK beep %s\n", a1);
        else Serial.println("ERR unknown beep (see 'table')");
    }
    else if (!strcasecmp(cmd, "preview")) {
        if (a1 && previewByName(a1)) Serial.printf("OK preview %s\n", a1);
        else Serial.println("ERR unknown state (see 'table')");
    }
    else if (!strcasecmp(cmd, "reboot")) {
        if (armSource != ARM_NONE) { Serial.println("ERR disarm first"); return; }
        Serial.println("OK rebooting");
        Serial.flush();
        delay(50);
        SCB_AIRCR = 0x05FA0004;
    }
    else {
        Serial.printf("ERR unknown command '%s' (help)\n", cmd);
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
        } else if (inputIndex < sizeof(inputBuffer) - 1) {
            inputBuffer[inputIndex++] = c;
        }
    }
}

// =====================================================
// SETUP / LOOP
// =====================================================

void setup() {
    ARM_DEMCR |= ARM_DEMCR_TRCENA;
    ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA;

    Serial.begin(115200);
    int restored = paramsLoad();
    statusInit();
    motorsInit();                          // ESCs get zero throttle from here on
    rcInit();
    beep(BP_BOOT);

    // Give the PC a moment to open the port (does not wait without USB)
    uint32_t t0 = millis();
    while (!Serial && millis() - t0 < 1500) statusUpdate();

    Serial.printf("V,%s,%s\n", FW_NAME, FW_VERSION);
    Serial.printf("E,IMU,accel calibration %s (offsets %.3f %.3f %.3f g)\n",
                  (P.accOffX == 0 && P.accOffY == 0 && P.accOffZ == 0) ? "NOT done" : "loaded",
                  P.accOffX, P.accOffY, P.accOffZ);
    if (restored) Serial.printf("E,PARAMS,%d of %d restored from EEPROM\n", restored, PARAM_COUNT);
    if (paramsFromOldLayout) {             // fw <= 2.10 image: store it again in the 192-slot layout
        paramsSave();
        Serial.println("E,PARAMS,saved settings converted to the new EEPROM layout (fw 2.11)");
    }
    else Serial.println("E,PARAMS,defaults (nothing saved yet)");

    imuOk = imuInit();
    sdInit();
    flowInit();
    tofInit();

    // Gyro calibration: up to 3 tries if the helicopter is moved
    calibrating = true;
    setState(ST_CALIBRATING, "boot");
    statusDelay(500);
    for (int i = 0; i < 3 && imuOk && !gyroCalibrated; i++) {
        gyroCalibrated = imuCalibrateGyro();
        if (!gyroCalibrated) statusDelay(1000);
    }
    if (gyroCalibrated) { imuResetAttitude(); beep(BP_CAL_DONE); }
    calibrating = false;

    setState(ST_BOOT, "selftest");
    runSelfTest(false);
    setState(idleState(), "boot complete");
    printHelp();
}

void loop() {
    readSerialCommands();
    rcService();
    // RC flight: heading-hold yaw + angle-mode cyclic, regardless of yawMode / cycMode / CH6
    flightModesForced = P.rcFlightModes > 0.5f &&
        (sysState == ST_ARMED_RC || (sysState == ST_FAILSAFE && fsLanding));
    flowService();                         // optical flow frames + position-hold supervision
    altService();                          // altitude hold (100 Hz)
    if (imuService()) {
        flowGyroSample(gyrB[0], gyrB[1], gyrB[2]);  // gyro history for the flow rotation compensation
        static uint32_t lastYawUs = 0;
        uint32_t nowUs = micros();
        float dt = lastYawUs ? constrain((nowUs - lastYawUs) * 1e-6f, 0.0002f, 0.01f) : 0.001f;
        lastYawUs = nowUs;
        float stick = (sysState == ST_ARMED_RC) ? rcStick(P.chYaw) * P.yawRateMax : 0.0f;
        yawUpdate(dt, stick, (float)mainCmdOut);
        // governor + RC-lost landing ramp
        if (fsLanding && sysState == ST_FAILSAFE) {
            landSp -= (landStartSp / fmaxf(P.fsLandS, 0.5f)) * dt;
            if (landSp <= P.govMinRpm * 0.5f) {
                fsLanding = false;
                motorsStop();
                Serial.println("E,FAILSAFE,landing complete - motors stopped");
            }
        }
        govUpdate(rpmTargetNow(), dt);

        bool armedNow = sysState == ST_ARMED_RC || sysState == ST_ARMED_GUI || (sysState == ST_FAILSAFE && fsLanding);
        cyclicUpdate(dt, armedNow, sysState == ST_ARMED_RC);
        tofService();                      // VL53L1X: polled right after a sample (~0.8 ms when a reading is ready)
    }
    updateArming();
    autoLogService();
    updateOutputs();
    statusUpdate();
    serviceStreams();
    logService();
    cidService();
}
