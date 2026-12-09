/**
 * Project: IoT-Based Child Tracking and Monitoring System
 * Stage:   NEO-6M GPS + Reliable SIM800L SMS & Diagnostics
 * Board:   ESP32-WROOM-32 DevKit V1 (30-pin)
 *
 * GPS Wiring (UART2):
 *   NEO-6M VCC -> ESP32 3V3 (or VIN 5V if onboard LDO needs headroom)
 *   NEO-6M GND -> ESP32 GND
 *   NEO-6M TX  -> ESP32 GPIO16 (RX2)
 *   NEO-6M RX  -> ESP32 GPIO17 (TX2)
 *
 * SIM800L Wiring (UART1):
 *   SIM800L VCC -> Dedicated 3.4V-4.4V Li-Po battery supply
 *                  DO NOT power SIM800L from ESP32 3V3 or VIN!
 *   SIM800L GND -> Common ESP32 GND
 *   SIM800L TXD -> ESP32 GPIO26 (RX1)
 *   SIM800L RXD -> ESP32 GPIO27 (TX1)
 *
 * Serial Monitor Commands (115200 baud):
 *   TESTSMS -> Send "ESP32 SIM800L SMS TEST" (independent of GPS)
 *   SEND    -> Send latest valid GPS coordinates + Google Maps link
 *   GSM     -> Print SIM800L diagnostics immediately
 *   SCAN    -> Check RF band (AT+CBAND?) and scan 2G towers (AT+COPS=?)
 */

#include <Arduino.h>
#include <HardwareSerial.h>
#include <TinyGPS++.h>

// Replace with the recipient's number (e.g. "+91XXXXXXXXXX") before sending SMS.
static const char TARGET_PHONE_NUMBER[] = "YOUR_PHONE_NUMBER";

// Serial & UART configuration (fixed GPIO allocation)
static const uint32_t USB_BAUD = 115200;
static const int GPS_RX_PIN = 16;  // ESP32 RX2 <- GPS TX
static const int GPS_TX_PIN = 17;  // ESP32 TX2 -> GPS RX
static const uint32_t GPS_BAUD = 9600;

static const int GSM_RX_PIN = 26;  // ESP32 RX1 <- SIM800L TXD
static const int GSM_TX_PIN = 27;  // ESP32 TX1 -> SIM800L RXD
static const uint32_t GSM_BAUD = 9600;

static const uint32_t STATUS_PRINT_INTERVAL_MS = 5000;
static const uint32_t GSM_CHECK_INTERVAL_MS = 10000;

HardwareSerial gpsSerial(2);  // UART2 for NEO-6M
HardwareSerial gsmSerial(1);  // UART1 for SIM800L
TinyGPSPlus gps;

uint32_t totalRawGpsBytes = 0;
uint32_t lastStatusPrintMs = 0;
uint32_t lastGsmCheckMs = 0;
bool gsmBusy = false;

struct GsmDiagnostics {
    bool modemResponding = false;
    bool simInserted = false;
    bool simReady = false;
    bool networkRegistered = false;
    int rssi = 99;
    int ber = 99;
    int cregStat = -1;

    char modemResponse[16] = "NO RESPONSE";
    char modemInfo[160] = "NOT AVAILABLE";
    char simDetection[48] = "UNKNOWN";
    char simPinStatus[48] = "UNKNOWN";
    char simIccid[160] = "NOT AVAILABLE";
    char signalText[24] = "99,99";
    char regStatusText[48] = "UNKNOWN";
    char operatorText[40] = "NOT AVAILABLE";

    char rawCpin[160] = "(not queried)";
    char rawCsq[160] = "(not queried)";
    char rawCreg[160] = "(not queried)";
    char diagnosis[192] = "Pending initial check.";
};

GsmDiagnostics gsmDiag;

// Forward declarations
void initGps();
void initGsm();
void readGpsStream();
void checkSerialCommands();
void trimWhitespace(char* str);
bool waitForModemResponse(const char* expectedToken, uint32_t timeoutMs, char* outBuf, size_t outSize);
bool sendAtCommand(const char* cmd, const char* expectedToken, uint32_t timeoutMs, char* outBuf, size_t outSize);
void runGsmDiagnostics();
void buildGsmDiagnosis();
void printStatusReport();
bool sendSmsMessage(const char* phoneNumber, const char* messageBody);

void setup() {
    Serial.begin(USB_BAUD);
    delay(500);

    Serial.println();
    Serial.println(F("================================================="));
    Serial.println(F(" Child Tracker - GPS + SIM800L SMS Test          "));
    Serial.println(F(" Commands: TESTSMS | SEND | GSM | SCAN           "));
    Serial.println(F("================================================="));

    initGps();
    initGsm();

    delay(1500);
    runGsmDiagnostics();
    printStatusReport();
    lastGsmCheckMs = millis();
    lastStatusPrintMs = millis();
}

void loop() {
    readGpsStream();
    checkSerialCommands();

    if (!gsmBusy && (millis() - lastGsmCheckMs >= GSM_CHECK_INTERVAL_MS)) {
        lastGsmCheckMs = millis();
        runGsmDiagnostics();
    }

    if (millis() - lastStatusPrintMs >= STATUS_PRINT_INTERVAL_MS) {
        lastStatusPrintMs = millis();
        printStatusReport();
    }
}

void initGps() {
    gpsSerial.setRxBufferSize(1024);
    gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    Serial.printf("[GPS] UART2 initialized (RX=GPIO%d, TX=GPIO%d, %lu baud)\n",
                  GPS_RX_PIN, GPS_TX_PIN, (unsigned long)GPS_BAUD);
}

void initGsm() {
    gsmSerial.setRxBufferSize(512);
    gsmSerial.begin(GSM_BAUD, SERIAL_8N1, GSM_RX_PIN, GSM_TX_PIN);
    Serial.printf("[GSM] UART1 initialized (RX=GPIO%d, TX=GPIO%d, %lu baud)\n",
                  GSM_RX_PIN, GSM_TX_PIN, (unsigned long)GSM_BAUD);
}

void readGpsStream() {
    while (gpsSerial.available() > 0) {
        char c = static_cast<char>(gpsSerial.read());
        totalRawGpsBytes++;
        gps.encode(c);
    }
}

void trimWhitespace(char* str) {
    if (!str) return;
    size_t len = strlen(str);
    while (len > 0 && (str[len - 1] == '\r' || str[len - 1] == '\n' || str[len - 1] == ' ' || str[len - 1] == '\t')) {
        str[--len] = '\0';
    }
    size_t start = 0;
    while (str[start] == '\r' || str[start] == '\n' || str[start] == ' ' || str[start] == '\t') {
        start++;
    }
    if (start > 0) {
        memmove(str, str + start, len - start + 1);
    }
}

void checkSerialCommands() {
    if (!Serial.available()) {
        return;
    }
    char cmdBuf[24] = {0};
    size_t len = Serial.readBytesUntil('\n', cmdBuf, sizeof(cmdBuf) - 1);
    cmdBuf[len] = '\0';
    trimWhitespace(cmdBuf);
    if (cmdBuf[0] == '\0') {
        return;
    }

    if (strcasecmp(cmdBuf, "GSM") == 0) {
        runGsmDiagnostics();
        printStatusReport();
    } else if (strcasecmp(cmdBuf, "TESTSMS") == 0) {
        runGsmDiagnostics();
        if (!gsmDiag.modemResponding || !gsmDiag.simReady || !gsmDiag.networkRegistered) {
            Serial.println(F("[TESTSMS] Blocked: SIM must be READY and network REGISTERED (1 or 5)."));
            printStatusReport();
            return;
        }
        sendSmsMessage(TARGET_PHONE_NUMBER, "ESP32 SIM800L SMS TEST");
    } else if (strcasecmp(cmdBuf, "SEND") == 0) {
        runGsmDiagnostics();
        if (!gps.location.isValid() || gps.location.age() >= 5000) {
            Serial.println(F("[SEND] Blocked: No recent valid GPS fix."));
            return;
        }
        if (!gsmDiag.modemResponding || !gsmDiag.simReady || !gsmDiag.networkRegistered) {
            Serial.println(F("[SEND] Blocked: SIM must be READY and network REGISTERED (1 or 5)."));
            printStatusReport();
            return;
        }
        char smsBody[160];
        snprintf(smsBody, sizeof(smsBody),
                 "Child Tracker Location:\nLat: %.6f\nLon: %.6f\nhttps://maps.google.com/?q=%.6f,%.6f",
                 gps.location.lat(), gps.location.lng(),
                 gps.location.lat(), gps.location.lng());
        sendSmsMessage(TARGET_PHONE_NUMBER, smsBody);
    } else if (strcasecmp(cmdBuf, "SCAN") == 0) {
        gsmBusy = true;
        char scanResp[256];
        Serial.println(F("[SCAN] Checking RF band (AT+CBAND?)..."));
        sendAtCommand("AT+CBAND?", "OK", 1500, scanResp, sizeof(scanResp));
        Serial.printf("AT+CBAND? -> %s\n", scanResp);
        Serial.println(F("[SCAN] Scanning nearby 2G towers (AT+COPS=?), please wait up to 35s..."));
        sendAtCommand("AT+COPS=?", "OK", 35000, scanResp, sizeof(scanResp));
        Serial.printf("AT+COPS=? -> %s\n", scanResp);
        gsmBusy = false;
    } else {
        Serial.printf("[CMD] Unknown command '%s'. Use: TESTSMS | SEND | GSM | SCAN\n", cmdBuf);
    }
}

bool waitForModemResponse(const char* expectedToken, uint32_t timeoutMs, char* outBuf, size_t outSize) {
    if (outBuf && outSize > 0) {
        outBuf[0] = '\0';
    }

    size_t idx = 0;
    uint32_t startMs = millis();
    bool foundExpected = false;

    while (millis() - startMs < timeoutMs) {
        readGpsStream();

        while (gsmSerial.available() > 0) {
            char c = static_cast<char>(gsmSerial.read());
            if (outBuf && idx + 1 < outSize) {
                outBuf[idx++] = c;
                outBuf[idx] = '\0';
            }
        }

        if (outBuf && expectedToken && strstr(outBuf, expectedToken) != nullptr) {
            foundExpected = true;
            delay(40);
            while (gsmSerial.available() > 0 && idx + 1 < outSize) {
                outBuf[idx++] = static_cast<char>(gsmSerial.read());
                outBuf[idx] = '\0';
            }
            break;
        }

        if (outBuf && strstr(outBuf, "ERROR") != nullptr) {
            uint32_t errDrainStart = millis();
            while (millis() - errDrainStart < 150) {
                readGpsStream();
                while (gsmSerial.available() > 0 && idx + 1 < outSize) {
                    char c = static_cast<char>(gsmSerial.read());
                    outBuf[idx++] = c;
                    outBuf[idx] = '\0';
                    if (c == '\n') break;
                }
            }
            break;
        }
    }

    if (outBuf) {
        trimWhitespace(outBuf);
    }
    return foundExpected;
}

bool sendAtCommand(const char* cmd, const char* expectedToken, uint32_t timeoutMs, char* outBuf, size_t outSize) {
    // Only drain stale bytes before sending a brand-new AT command
    while (gsmSerial.available() > 0) {
        gsmSerial.read();
    }

    if (cmd && cmd[0] != '\0') {
        gsmSerial.println(cmd);
    }

    return waitForModemResponse(expectedToken, timeoutMs, outBuf, outSize);
}

void runGsmDiagnostics() {
    gsmBusy = true;
    char resp[160];

    gsmDiag.modemResponding = sendAtCommand("AT", "OK", 1000, resp, sizeof(resp));
    if (!gsmDiag.modemResponding) {
        delay(200);
        gsmDiag.modemResponding = sendAtCommand("AT", "OK", 1000, resp, sizeof(resp));
    }

    if (!gsmDiag.modemResponding) {
        snprintf(gsmDiag.modemResponse, sizeof(gsmDiag.modemResponse), "NO RESPONSE");
        snprintf(gsmDiag.modemInfo, sizeof(gsmDiag.modemInfo), "NOT AVAILABLE");
        snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection), "UNKNOWN");
        snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus), "UNKNOWN");
        snprintf(gsmDiag.simIccid, sizeof(gsmDiag.simIccid), "NOT AVAILABLE");
        snprintf(gsmDiag.signalText, sizeof(gsmDiag.signalText), "UNKNOWN");
        snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText), "UNKNOWN");
        snprintf(gsmDiag.operatorText, sizeof(gsmDiag.operatorText), "NOT AVAILABLE");
        snprintf(gsmDiag.rawCpin, sizeof(gsmDiag.rawCpin), "(no modem response)");
        snprintf(gsmDiag.rawCsq, sizeof(gsmDiag.rawCsq), "(no modem response)");
        snprintf(gsmDiag.rawCreg, sizeof(gsmDiag.rawCreg), "(no modem response)");
        gsmDiag.simInserted = false;
        gsmDiag.simReady = false;
        gsmDiag.networkRegistered = false;
        buildGsmDiagnosis();
        gsmBusy = false;
        return;
    }

    snprintf(gsmDiag.modemResponse, sizeof(gsmDiag.modemResponse), "OK");
    sendAtCommand("ATE0", "OK", 500, resp, sizeof(resp));
    sendAtCommand("AT+CMEE=2", "OK", 500, resp, sizeof(resp));

    if (sendAtCommand("ATI", "OK", 1000, resp, sizeof(resp))) {
        char* okPos = strstr(resp, "\nOK");
        if (!okPos) okPos = strstr(resp, "\rOK");
        if (okPos) *okPos = '\0';
        trimWhitespace(resp);
        snprintf(gsmDiag.modemInfo, sizeof(gsmDiag.modemInfo), "%s", resp[0] ? resp : "OK");
    } else {
        snprintf(gsmDiag.modemInfo, sizeof(gsmDiag.modemInfo), "NOT AVAILABLE");
    }

    gsmDiag.simInserted = false;
    if (sendAtCommand("AT+CSMINS?", "OK", 1000, resp, sizeof(resp))) {
        const char* p = strstr(resp, "+CSMINS:");
        int nVal = 0, insertedVal = -1;
        if (p && sscanf(p, "+CSMINS: %d,%d", &nVal, &insertedVal) == 2) {
            if (insertedVal == 1) {
                gsmDiag.simInserted = true;
                snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection), "DETECTED (+CSMINS: %d,1)", nVal);
            } else if (insertedVal == 0) {
                snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection), "NOT DETECTED (+CSMINS: %d,0)", nVal);
            } else {
                snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection), "UNKNOWN (+CSMINS: %d,%d)", nVal, insertedVal);
            }
        }
    } else {
        snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection), "CSMINS ERROR");
    }

    if (sendAtCommand("AT+CCID", "OK", 1000, resp, sizeof(resp))) {
        char* okPos = strstr(resp, "\nOK");
        if (!okPos) okPos = strstr(resp, "\rOK");
        if (okPos) *okPos = '\0';
        trimWhitespace(resp);
        snprintf(gsmDiag.simIccid, sizeof(gsmDiag.simIccid), "%s", resp[0] ? resp : "NOT AVAILABLE");
    } else {
        snprintf(gsmDiag.simIccid, sizeof(gsmDiag.simIccid), "NOT AVAILABLE");
    }

    gsmDiag.simReady = false;
    if (sendAtCommand("AT+CPIN?", "OK", 1200, resp, sizeof(resp))) {
        snprintf(gsmDiag.rawCpin, sizeof(gsmDiag.rawCpin), "%s", resp[0] ? resp : "(empty)");
        if (strstr(resp, "READY") != nullptr) {
            gsmDiag.simReady = true;
            gsmDiag.simInserted = true;
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus), "READY");
        } else if (strstr(resp, "SIM PIN") != nullptr) {
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus), "SIM PIN REQUIRED");
        } else if (strstr(resp, "SIM PUK") != nullptr) {
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus), "SIM PUK REQUIRED");
        } else {
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus), "OTHER (+CPIN)");
        }
    } else {
        snprintf(gsmDiag.rawCpin, sizeof(gsmDiag.rawCpin), "%s", resp[0] ? resp : "(timeout / no response)");
        if (strstr(resp, "not inserted") != nullptr) {
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus), "SIM NOT DETECTED");
            snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection), "NOT DETECTED (CME ERROR)");
        } else {
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus), "ERROR (SEE RAW CPIN)");
        }
    }

    gsmDiag.rssi = 99;
    gsmDiag.ber = 99;
    if (sendAtCommand("AT+CSQ", "OK", 1000, resp, sizeof(resp))) {
        snprintf(gsmDiag.rawCsq, sizeof(gsmDiag.rawCsq), "%s", resp[0] ? resp : "(empty)");
        const char* p = strstr(resp, "+CSQ:");
        if (p && sscanf(p, "+CSQ: %d,%d", &gsmDiag.rssi, &gsmDiag.ber) == 2) {
            snprintf(gsmDiag.signalText, sizeof(gsmDiag.signalText), "%d,%d", gsmDiag.rssi, gsmDiag.ber);
        } else {
            snprintf(gsmDiag.signalText, sizeof(gsmDiag.signalText), "PARSE ERROR");
        }
    } else {
        snprintf(gsmDiag.rawCsq, sizeof(gsmDiag.rawCsq), "%s", resp[0] ? resp : "(timeout / no response)");
        snprintf(gsmDiag.signalText, sizeof(gsmDiag.signalText), "ERROR");
    }

    gsmDiag.networkRegistered = false;
    gsmDiag.cregStat = -1;
    if (sendAtCommand("AT+CREG?", "OK", 1000, resp, sizeof(resp))) {
        snprintf(gsmDiag.rawCreg, sizeof(gsmDiag.rawCreg), "%s", resp[0] ? resp : "(empty)");
        const char* p = strstr(resp, "+CREG:");
        int nVal = 0, statVal = -1;
        if (p && sscanf(p, "+CREG: %d,%d", &nVal, &statVal) == 2) {
            gsmDiag.cregStat = statVal;
            switch (statVal) {
                case 0: snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText), "NOT REGISTERED (0)"); break;
                case 1:
                    gsmDiag.networkRegistered = true;
                    snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText), "REGISTERED HOME (1)");
                    break;
                case 2: snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText), "SEARCHING (2)"); break;
                case 3: snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText), "REGISTRATION DENIED (3)"); break;
                case 4: snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText), "UNKNOWN (4)"); break;
                case 5:
                    gsmDiag.networkRegistered = true;
                    snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText), "REGISTERED ROAMING (5)");
                    break;
                default: snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText), "STATE (%d)", statVal); break;
            }
        } else {
            snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText), "PARSE ERROR");
        }
    } else {
        snprintf(gsmDiag.rawCreg, sizeof(gsmDiag.rawCreg), "%s", resp[0] ? resp : "(timeout / no response)");
        snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText), "ERROR");
    }

    if (sendAtCommand("AT+COPS?", "OK", 1000, resp, sizeof(resp))) {
        const char* q1 = strchr(resp, '"');
        const char* q2 = q1 ? strchr(q1 + 1, '"') : nullptr;
        if (q1 && q2 && q2 > q1 + 1) {
            size_t copyLen = static_cast<size_t>(q2 - q1 - 1);
            if (copyLen >= sizeof(gsmDiag.operatorText)) {
                copyLen = sizeof(gsmDiag.operatorText) - 1;
            }
            memcpy(gsmDiag.operatorText, q1 + 1, copyLen);
            gsmDiag.operatorText[copyLen] = '\0';
        } else {
            snprintf(gsmDiag.operatorText, sizeof(gsmDiag.operatorText), "NOT AVAILABLE");
        }
    } else {
        snprintf(gsmDiag.operatorText, sizeof(gsmDiag.operatorText), "NOT AVAILABLE");
    }

    buildGsmDiagnosis();
    gsmBusy = false;
}

void buildGsmDiagnosis() {
    if (!gsmDiag.modemResponding) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "Modem not responding to AT. Check VCC (3.4-4.4V), common GND, TXD->GPIO26, RXD->GPIO27.");
    } else if (!gsmDiag.simInserted) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM detection failure (not a network issue yet). Check SIM slot contacts or VSIM power.");
    } else if (!gsmDiag.simReady) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM detected but not READY (see RAW CPIN RESPONSE).");
    } else if (gsmDiag.rssi == 0 || gsmDiag.rssi == 99) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM is READY, but signal is 0/99. Verify 2G GSM coverage and antenna.");
    } else if (!gsmDiag.networkRegistered) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM is READY and signal present, but not registered (CREG=%d).", gsmDiag.cregStat);
    } else {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "Modem, SIM, and 2G network registration are healthy.");
    }
}

bool sendSmsMessage(const char* phoneNumber, const char* messageBody) {
    gsmBusy = true;
    char resp[256];

    Serial.println();
    Serial.println(F("========== SMS TRANSMISSION =========="));
    Serial.printf("MODEM STATUS   : %s\n", gsmDiag.modemResponse);
    Serial.printf("SIM STATUS     : %s\n", gsmDiag.simPinStatus);
    Serial.printf("NETWORK STATUS : %s\n", gsmDiag.regStatusText);
    Serial.printf("SIGNAL STRENGTH: %s\n", gsmDiag.signalText);

    if (!phoneNumber || strcmp(phoneNumber, "YOUR_PHONE_NUMBER") == 0) {
        Serial.println(F("FINAL RESULT   : FAILED (TARGET_PHONE_NUMBER is still placeholder)"));
        Serial.println(F("======================================"));
        gsmBusy = false;
        return false;
    }

    bool cmgfOk = sendAtCommand("AT+CMGF=1", "OK", 2000, resp, sizeof(resp));
    Serial.printf("SMS MODE       : %s\n", cmgfOk ? "TEXT (OK)" : resp);
    if (!cmgfOk) {
        Serial.println(F("FINAL RESULT   : FAILED (AT+CMGF=1 failed)"));
        Serial.println(F("======================================"));
        gsmBusy = false;
        return false;
    }

    char cmgsCmd[48];
    snprintf(cmgsCmd, sizeof(cmgsCmd), "AT+CMGS=\"%s\"", phoneNumber);
    bool promptOk = sendAtCommand(cmgsCmd, ">", 5000, resp, sizeof(resp));
    Serial.printf("CMGS PROMPT    : %s\n", promptOk ? "RECEIVED (>)" : resp);
    if (!promptOk) {
        Serial.println(F("FINAL RESULT   : FAILED (No '>' prompt)"));
        Serial.println(F("======================================"));
        gsmBusy = false;
        return false;
    }

    gsmSerial.print(messageBody);
    Serial.println(F("MESSAGE BODY   : SENT"));
    gsmSerial.write(0x1A);  // Ctrl+Z
    Serial.println(F("CTRL+Z         : SENT (0x1A)"));

    // Do NOT drain unread bytes: wait directly for +CMGS: <mr> and final OK
    bool gotOk = waitForModemResponse("OK", 30000, resp, sizeof(resp));
    const char* cmgsPos = strstr(resp, "+CMGS:");
    int msgRef = -1;
    if (cmgsPos) {
        sscanf(cmgsPos, "+CMGS: %d", &msgRef);
    }

    Serial.printf("MODEM RESPONSE : %s\n", resp[0] ? resp : "(timeout)");
    if (msgRef >= 0) {
        Serial.printf("MESSAGE REF    : %d\n", msgRef);
    } else {
        Serial.println(F("MESSAGE REF    : NOT AVAILABLE"));
    }

    bool success = (gotOk && cmgsPos != nullptr);
    Serial.printf("FINAL RESULT   : %s\n", success ? "SUCCESS (+CMGS + OK confirmed)" : "FAILED");
    Serial.println(F("======================================"));
    gsmBusy = false;
    return success;
}

void printStatusReport() {
    Serial.println();
    Serial.println(F("========== GPS STATUS =========="));
    Serial.printf("GPS UART: %s | Raw Bytes: %lu\n",
                  totalRawGpsBytes > 0 ? "CONNECTED (RECEIVING)" : "NO DATA",
                  (unsigned long)totalRawGpsBytes);
    Serial.printf("Satellites Used: %lu | HDOP: %.2f\n",
                  (unsigned long)(gps.satellites.isValid() ? gps.satellites.value() : 0),
                  gps.hdop.isValid() ? gps.hdop.hdop() : 99.99);

    if (gps.location.isValid()) {
        Serial.printf("Latitude : %.6f\n", gps.location.lat());
        Serial.printf("Longitude: %.6f\n", gps.location.lng());
        Serial.println(F("GPS FIX  : VALID"));
    } else {
        Serial.println(F("Latitude : NOT AVAILABLE"));
        Serial.println(F("Longitude: NOT AVAILABLE"));
        Serial.println(F("GPS FIX  : NOT AVAILABLE"));
    }

    Serial.println();
    Serial.println(F("========== SIM800L DIAGNOSTICS =========="));
    Serial.printf("MODEM RESPONSE      : %s\n", gsmDiag.modemResponse);
    Serial.printf("MODEM INFO (ATI)    : %s\n", gsmDiag.modemInfo);
    Serial.printf("SIM DETECTION       : %s\n", gsmDiag.simDetection);
    Serial.printf("SIM PIN STATUS      : %s\n", gsmDiag.simPinStatus);
    Serial.printf("SIM ICCID           : %s\n", gsmDiag.simIccid);
    Serial.printf("SIGNAL STRENGTH     : %s\n", gsmDiag.signalText);
    Serial.printf("NETWORK REGISTRATION: %s\n", gsmDiag.regStatusText);
    Serial.printf("OPERATOR            : %s\n", gsmDiag.operatorText);
    Serial.println();
    Serial.println(F("RAW CPIN RESPONSE:"));
    Serial.println(gsmDiag.rawCpin);
    Serial.println();
    Serial.println(F("RAW CSQ RESPONSE:"));
    Serial.println(gsmDiag.rawCsq);
    Serial.println();
    Serial.println(F("RAW CREG RESPONSE:"));
    Serial.println(gsmDiag.rawCreg);
    Serial.println();
    Serial.println(F("DIAGNOSIS:"));
    Serial.println(gsmDiag.diagnosis);
    Serial.println(F("========================================="));
}
