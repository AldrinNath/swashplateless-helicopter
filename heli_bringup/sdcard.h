// =====================================================
// sdcard.h - built-in SD slot: check, speed test, CSV logger
//
// Log lines go into a RAM buffer and are written in 4 KB blocks, so a
// slow card write only delays loop(), never the 4 kHz motor ISR.
// =====================================================
#pragma once

#include <SD.h>

bool     sdOk = false;
uint64_t sdTotalBytes = 0;
uint64_t sdUsedBytes = 0;

File     logFile;
char     logName[16] = "";
uint32_t logLines = 0;
uint32_t logDropped = 0;
uint32_t logLastMs = 0;
uint32_t logLastFlushMs = 0;
uint32_t logMaxWriteUs = 0;

constexpr size_t LOG_BUF_SIZE = 32768;
constexpr size_t LOG_BLOCK = 4096;
DMAMEM char logBuf[LOG_BUF_SIZE];
size_t logLen = 0;

bool sdInit() {
    sdOk = SD.begin(BUILTIN_SDCARD);
    if (sdOk) {
        sdTotalBytes = SD.totalSize();
        sdUsedBytes = SD.usedSize();
    }
    return sdOk;
}

// Writes and reads back 'kb' kilobytes; prints R,SD_SPEED,...
bool sdSpeedTest(uint32_t kb, float &writeKBs, float &readKBs) {
    writeKBs = readKBs = 0;
    if (!sdOk && !sdInit()) return false;

    const char *name = "_sdtest.bin";
    static uint8_t block[4096];

    SD.remove(name);
    File f = SD.open(name, FILE_WRITE);
    if (!f) return false;

    uint32_t blocks = kb / 4;
    uint32_t t0 = micros();
    for (uint32_t i = 0; i < blocks; i++) {
        for (int k = 0; k < 4096; k++) block[k] = (uint8_t)(i * 31 + k);
        if (f.write(block, sizeof(block)) != sizeof(block)) { f.close(); return false; }
        statusUpdate();
    }
    f.close();
    writeKBs = kb * 1e6f / (float)(micros() - t0);

    f = SD.open(name, FILE_READ);
    if (!f) return false;
    bool match = true;
    t0 = micros();
    for (uint32_t i = 0; i < blocks; i++) {
        if (f.read(block, sizeof(block)) != (int)sizeof(block)) { match = false; break; }
        for (int k = 0; k < 4096; k++) {
            if (block[k] != (uint8_t)(i * 31 + k)) { match = false; break; }
        }
        statusUpdate();
    }
    readKBs = kb * 1e6f / (float)(micros() - t0);
    f.close();
    SD.remove(name);                       // our own test file only
    return match;
}

void sdList() {
    if (!sdOk && !sdInit()) {
        Serial.println("ERR no SD card");
        return;
    }
    File root = SD.open("/");
    while (true) {
        File e = root.openNextFile();
        if (!e) break;
        if (!e.isDirectory()) Serial.printf("F,%s,%lu\n", e.name(), (unsigned long)e.size());
        e.close();
    }
    root.close();
    Serial.println("F_END");
}

// Sends a text file over USB for the GUI to save on the PC:
//   GB,<name>,<size>      begin
//   G,<file line>         one per line of the file
//   GE,<name>,<lines>,<bytes>   end (GERR,<reason> on failure)
// Blocks loop() for the transfer (USB is ~10+ MB/s): only call while disarmed.
void sdSendFile(const char *name) {
    if (!sdOk && !sdInit()) { Serial.println("GERR,no SD card"); return; }
    if (sdLogActive && !strcasecmp(name, logName)) { Serial.println("GERR,file is being logged - stop the log first"); return; }
    File f = SD.open(name, FILE_READ);
    if (!f || f.isDirectory()) { Serial.printf("GERR,cannot open %s\n", name); if (f) f.close(); return; }
    uint32_t size = f.size();
    Serial.printf("GB,%s,%lu\n", name, (unsigned long)size);

    static uint8_t in[4096];
    static char out[8192 + 16];
    size_t o = 0;
    bool lineStart = true;
    uint32_t lines = 0, bytes = 0, lastStatusMs = millis();
    while (true) {
        int n = f.read(in, sizeof(in));
        if (n <= 0) break;
        for (int i = 0; i < n; i++) {
            char c = (char)in[i];
            if (c == '\r') continue;
            if (lineStart) { out[o++] = 'G'; out[o++] = ','; lineStart = false; }
            out[o++] = c;
            if (c == '\n') { lineStart = true; lines++; }
            if (o >= 8192) { Serial.write(out, o); o = 0; }
        }
        bytes += n;
        if (millis() - lastStatusMs > 50) { lastStatusMs = millis(); statusUpdate(); }
    }
    if (!lineStart) { out[o++] = '\n'; lines++; }     // last line without newline
    if (o) Serial.write(out, o);
    f.close();
    Serial.printf("GE,%s,%lu,%lu\n", name, (unsigned long)lines, (unsigned long)bytes);
}

void logFlushBlock(size_t n) {
    uint32_t t0 = micros();
    logFile.write(logBuf, n);
    uint32_t used = micros() - t0;
    if (used > logMaxWriteUs) logMaxWriteUs = used;
    memmove(logBuf, logBuf + n, logLen - n);
    logLen -= n;
}

// quiet = no log beep (used by auto-logging so the arm / disarm beeps stay audible)
bool logStart(const char *header, bool quiet = false) {
    if (sdLogActive) return true;
    if (!sdOk && !sdInit()) return false;
    for (int i = 1; i < 1000; i++) {
        snprintf(logName, sizeof(logName), "LOG%03d.CSV", i);
        if (!SD.exists(logName)) break;
    }
    logFile = SD.open(logName, FILE_WRITE);
    if (!logFile) return false;
    logLen = 0;
    logLines = 0;
    logDropped = 0;
    logMaxWriteUs = 0;
    logFile.println(header);
    logLastFlushMs = millis();
    sdLogActive = true;
    if (!quiet) beep(BP_LOG_START);
    Serial.printf("E,LOG,started %s\n", logName);
    return true;
}

void logStop(bool quiet = false) {
    if (!sdLogActive) return;
    if (logLen) logFlushBlock(logLen);
    logFile.close();
    sdLogActive = false;
    if (!quiet) beep(BP_LOG_STOP);
    Serial.printf("E,LOG,stopped %s lines %lu dropped %lu maxwrite %lu us\n",
                  logName, logLines, logDropped, logMaxWriteUs);
}

// Adds one line (without newline) to the buffer
void logAppend(const char *line) {
    if (!sdLogActive) return;
    size_t len = strlen(line);
    if (logLen + len + 1 > LOG_BUF_SIZE) {
        logDropped++;
        return;
    }
    memcpy(logBuf + logLen, line, len);
    logLen += len;
    logBuf[logLen++] = '\n';
    logLines++;
}

// Call every loop: writes at most one 4 KB block
void logService() {
    if (!sdLogActive) return;
    if (logLen >= LOG_BLOCK) logFlushBlock(LOG_BLOCK);
    if (millis() - logLastFlushMs > 5000) {
        logLastFlushMs = millis();
        logFile.flush();                   // limits loss on a power cut
    }
}
