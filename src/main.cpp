/**
 * Project: IoT-Based Child Tracking and Monitoring System
 * Stage:   NEO-6M GPS + Detailed SIM800L Diagnostics & Single-Test SMS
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
 */

#include <Arduino.h>
#include <HardwareSerial.h>
#include <TinyGPS++.h>

// Replace with the recipient's number before enabling SMS.
static const char TARGET_PHONE_NUMBER[] = "YOUR_PHONE_NUMBER";

// Serial & UART configuration (fixed GPIO allocation)
static const uint32_t USB_BAUD = 115200;
static const int GPS_RX_PIN = 16;  // ESP32 RX2 <- GPS TX
static const int GPS_TX_PIN = 17;  // ESP32 TX2 -> GPS RX
static const uint32_t GPS_BAUD = 9600;

static const int GSM_RX_PIN = 26;  // ESP32 RX1 <- SIM800L TXD
static const int GSM_TX_PIN = 27;  // ESP32 TX1 -> SIM800L RXD
static const uint32_t GSM_BAUD = 9600;

// Timing intervals
static const uint32_t STATUS_PRINT_INTERVAL_MS = 5000;
static const uint32_t GSM_CHECK_INTERVAL_MS = 10000;

HardwareSerial gpsSerial(2);  // UART2 for NEO-6M
HardwareSerial gsmSerial(1);  // UART1 for SIM800L
TinyGPSPlus gps;

uint32_t totalRawGpsBytes = 0;
uint32_t lastStatusPrintMs = 0;
uint32_t lastGsmCheckMs = 0;
bool smsSentOnce = false;

struct GsmDiagnostics {
    bool modemResponding = false;
    bool simInserted = false;
    bool simReady = false;
    bool networkRegistered = false;
    int rssi = 99;
    int ber = 99;
    int cregStat = -1;

    char modemResponse[16] = "NO RESPONSE";
    char modemInfo[64] = "NOT AVAILABLE";
    char simDetection[48] = "UNKNOWN";
    char simPinStatus[48] = "UNKNOWN";
    char simIccid[36] = "NOT AVAILABLE";
    char signalText[24] = "99,99";
    char regStatusText[48] = "UNKNOWN";
    char operatorText[40] = "NOT AVAILABLE";

    char rawCpin[128] = "(not queried)";
    char rawCsq[96] = "(not queried)";
    char rawCreg[96] = "(not queried)";
    char diagnosis[192] = "Pending initial check.";
};

GsmDiagnostics gsmDiag;

// Forward declarations
void initGps();
void initGsm();
void readGpsStream();
void checkSerialCommands();
void trimWhitespace(char* str);
bool sendAtCommand(const char* cmd, const char* expectedToken, uint32_t timeoutMs, char* outBuf, size_t outSize);
void runGsmDiagnostics();
void buildGsmDiagnosis();
void printStatusReport();
bool sendLocationSms(const char* phoneNumber, double lat, double lon);

void setup() {
    Serial.begin(USB_BAUD);
    delay(500);

    Serial.println();
    Serial.println(F("================================================="));
    Serial.println(F(" Child Tracker - GPS + SIM800L Diagnostics       "));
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

    if (millis() - lastGsmCheckMs >= GSM_CHECK_INTERVAL_MS) {
        lastGsmCheckMs = millis();
        runGsmDiagnostics();
    }

    if (millis() - lastStatusPrintMs >= STATUS_PRINT_INTERVAL_MS) {
        lastStatusPrintMs = millis();
        printStatusReport();
    }

    // Send the single test SMS once BOTH GPS fix and GSM registration are confirmed
    if (!smsSentOnce && gps.location.isValid() && gps.location.age() < 5000 &&
        gsmDiag.modemResponding && gsmDiag.simReady && gsmDiag.networkRegistered &&
        strcmp(TARGET_PHONE_NUMBER, "YOUR_PHONE_NUMBER") != 0) {
        Serial.println(F("[SMS] GPS fix + GSM network ready. Sending single test SMS..."));
        if (sendLocationSms(TARGET_PHONE_NUMBER, gps.location.lat(), gps.location.lng())) {
            smsSentOnce = true;
            Serial.println(F("[SMS] Single test SMS sent! (Type SEND in Serial to resend)"));
        } else {
            Serial.println(F("[SMS] Send failed. Will retry on next cycle or type SEND."));
            delay(2000);
        }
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
    char cmdBuf[16] = {0};
    size_t len = Serial.readBytesUntil('\n', cmdBuf, sizeof(cmdBuf) - 1);
    cmdBuf[len] = '\0';
    trimWhitespace(cmdBuf);

    if (strcasecmp(cmdBuf, "SEND") == 0) {
        if (!gps.location.isValid()) {
            Serial.println(F("[CMD] Cannot send SMS: GPS has no valid fix yet."));
        } else if (!gsmDiag.networkRegistered) {
            Serial.println(F("[CMD] Cannot send SMS: SIM800L is not registered on 2G network."));
        } else {
            Serial.println(F("[CMD] Manual SMS send triggered..."));
            if (sendLocationSms(TARGET_PHONE_NUMBER, gps.location.lat(), gps.location.lng())) {
                smsSentOnce = true;
            }
        }
    }
}

bool sendAtCommand(const char* cmd, const char* expectedToken, uint32_t timeoutMs, char* outBuf, size_t outSize) {
    // Drain stale bytes before sending
    while (gsmSerial.available() > 0) {
        gsmSerial.read();
    }

    if (outBuf && outSize > 0) {
        outBuf[0] = '\0';
    }

    if (cmd && cmd[0] != '\0') {
        gsmSerial.println(cmd);
    }

    size_t idx = 0;
    uint32_t startMs = millis();
    bool foundExpected = false;

    while (millis() - startMs < timeoutMs) {
        // Keep feeding GPS UART while waiting on SIM800L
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
            delay(30);
            while (gsmSerial.available() > 0 && idx + 1 < outSize) {
                outBuf[idx++] = static_cast<char>(gsmSerial.read());
                outBuf[idx] = '\0';
            }
            break;
        }

        // Wait for complete "+CME ERROR: ..." or "+CMS ERROR: ..." line before exiting
        if (outBuf && strstr(outBuf, "ERROR") != nullptr) {
            uint32_t errDrainStart = millis();
            while (millis() - errDrainStart < 120) {
                readGpsStream();
                while (gsmSerial.available() > 0 && idx + 1 < outSize) {
                    outBuf[idx++] = static_cast<char>(gsmSerial.read());
                    outBuf[idx] = '\0';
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

void runGsmDiagnostics() {
    char resp[160];

    // 1. Check basic AT responsiveness (retry once)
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
        return;
    }

    snprintf(gsmDiag.modemResponse, sizeof(gsmDiag.modemResponse), "OK");

    // Disable echo and enable verbose +CME ERROR reporting
    sendAtCommand("ATE0", "OK", 500, resp, sizeof(resp));
    sendAtCommand("AT+CMEE=2", "OK", 500, resp, sizeof(resp));

    // 2. Modem identification (ATI)
    if (sendAtCommand("ATI", "OK", 1000, resp, sizeof(resp))) {
        // Strip trailing OK for clean single-line display
        char* okPos = strstr(resp, "\nOK");
        if (!okPos) okPos = strstr(resp, "\rOK");
        if (okPos) *okPos = '\0';
        trimWhitespace(resp);
        snprintf(gsmDiag.modemInfo, sizeof(gsmDiag.modemInfo), "%s", resp[0] ? resp : "OK");
    } else {
        snprintf(gsmDiag.modemInfo, sizeof(gsmDiag.modemInfo), "NOT AVAILABLE");
    }

    // 3. SIM mechanical/electrical insertion check (AT+CSMINS?)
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
        } else {
            snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection), "UNKNOWN");
        }
    } else {
        snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection), "CSMINS ERROR");
    }

    // 4. SIM ICCID (AT+CCID)
    if (sendAtCommand("AT+CCID", "OK", 1000, resp, sizeof(resp))) {
        char* okPos = strstr(resp, "\nOK");
        if (!okPos) okPos = strstr(resp, "\rOK");
        if (okPos) *okPos = '\0';
        trimWhitespace(resp);
        snprintf(gsmDiag.simIccid, sizeof(gsmDiag.simIccid), "%s", resp[0] ? resp : "NOT AVAILABLE");
    } else {
        snprintf(gsmDiag.simIccid, sizeof(gsmDiag.simIccid), "NOT AVAILABLE");
    }

    // 5. SIM PIN / readiness (AT+CPIN?) - store complete raw response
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
        if (strstr(resp, "SIM not inserted") != nullptr || strstr(resp, "not inserted") != nullptr) {
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus), "SIM NOT DETECTED");
            snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection), "NOT DETECTED (CME ERROR)");
        } else if (strstr(resp, "CME ERROR") != nullptr || strstr(resp, "CMS ERROR") != nullptr) {
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus), "MODEM ERROR (SEE RAW CPIN)");
        } else {
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus), "ERROR (SEE RAW CPIN)");
        }
    }

    // 6. Signal quality (AT+CSQ) - store complete raw response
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

    // 7. Network registration (AT+CREG?) - store complete raw response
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

    // 8. Operator (AT+COPS?)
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
                 "SIM detected but not READY (see RAW CPIN RESPONSE for exact PIN/CME status).");
    } else if (gsmDiag.rssi == 0 || gsmDiag.rssi == 99) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM is READY, but signal is 0/99. Verify 2G GSM coverage (no Jio 2G) and GSM antenna.");
    } else if (!gsmDiag.networkRegistered) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM is READY and signal present, but not registered (CREG=%d). Check 2G operator support.",
                 gsmDiag.cregStat);
    } else {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "Modem, SIM, and 2G network registration are healthy.");
    }
}

bool sendLocationSms(const char* phoneNumber, double lat, double lon) {
    char resp[160];

    if (!phoneNumber || strcmp(phoneNumber, "YOUR_PHONE_NUMBER") == 0) {
        Serial.println("[SMS ERROR] Set TARGET_PHONE_NUMBER before sending.");
        return false;
    }

    if (!sendAtCommand("AT+CMGF=1", "OK", 1500, resp, sizeof(resp))) {
        Serial.printf("[SMS ERROR] AT+CMGF=1 failed: %s\n", resp);
        return false;
    }

    char cmgsCmd[48];
    snprintf(cmgsCmd, sizeof(cmgsCmd), "AT+CMGS=\"%s\"", phoneNumber);
    if (!sendAtCommand(cmgsCmd, ">", 3000, resp, sizeof(resp))) {
        Serial.printf("[SMS ERROR] No '>' prompt for %s: %s\n", phoneNumber, resp);
        return false;
    }

    char smsBody[160];
    snprintf(smsBody, sizeof(smsBody),
             "Child Tracker Location:\nLat: %.6f\nLon: %.6f\nhttps://maps.google.com/?q=%.6f,%.6f",
             lat, lon, lat, lon);

    gsmSerial.print(smsBody);
    gsmSerial.write(0x1A);  // Ctrl+Z

    bool sentOk = sendAtCommand("", "OK", 15000, resp, sizeof(resp));
    if (sentOk) {
        Serial.printf("[SMS] Modem confirmed: %s\n", resp);
        return true;
    } else {
        Serial.printf("[SMS ERROR] Failed or timed out: %s\n", resp);
        return false;
    }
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
    Serial.printf("TEST SMS SENT       : %s\n", smsSentOnce ? "YES" : "NO");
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
