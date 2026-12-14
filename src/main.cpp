/**
 * Project: IoT-Based Child Tracking and Monitoring System
 * Stage:   NEO-6M GPS + Reliable SIM800L SMS & Diagnostics
 *
 * GPS UART2: RX=GPIO16, TX=GPIO17, 9600 baud
 * GSM UART1: RX=GPIO26, TX=GPIO27, 9600 baud
 */

#include <Arduino.h>
#include <HardwareSerial.h>
#include <TinyGPS++.h>

#include "config.h"
#ifndef TARGET_PHONE_NUMBER
#error "Define TARGET_PHONE_NUMBER in src/config.h"
#endif

static const uint32_t USB_BAUD = 115200;
static const int GPS_RX_PIN = 16;
static const int GPS_TX_PIN = 17;
static const uint32_t GPS_BAUD = 9600;

static const int GSM_RX_PIN = 26;
static const int GSM_TX_PIN = 27;
static const uint32_t GSM_BAUD = 9600;
static const int GSM_RST_PIN = 25;

static const uint32_t STATUS_PRINT_INTERVAL_MS = 30000;
static const uint32_t GSM_CHECK_INTERVAL_MS = 30000;
static const uint32_t NETWORK_SELECTION_RETRY_MS = 600000;
static const uint32_t NETWORK_SELECTION_TIMEOUT_MS = 180000;
static const uint32_t NETWORK_REGISTRATION_TIMEOUT_MS = 180000;
static const uint32_t NETWORK_REGISTRATION_POLL_MS = 2000;
static const uint8_t MODEM_STARTUP_RETRY_COUNT = 12;
static const uint8_t SIM_READY_RETRY_COUNT = 12;

HardwareSerial gpsSerial(2);
HardwareSerial gsmSerial(1);
TinyGPSPlus gps;

uint32_t totalRawGpsBytes = 0;
uint32_t lastStatusPrintMs = 0;
uint32_t lastGsmCheckMs = 0;
uint32_t lastNetworkSelectionMs = 0;
bool gsmBusy = false;
bool bandInfoAvailable = false;
bool networkSelectionTried = false;
bool modemNeedsReconfigure = true;
bool bandConfigApplied = false;
uint8_t modemRestartCount = 0;
uint8_t powerWarningCount = 0;

enum class SimState {
    UNKNOWN,
    READY,
    PIN_REQUIRED,
    PUK_REQUIRED,
    NOT_INSERTED,
    NOT_READY,
    BUSY,
    FAILED
};

struct GsmDiagnostics {
    bool modemResponding = false;
    bool simInserted = false;
    bool simReady = false;
    bool networkRegistered = false;
    int rssi = 99;
    int ber = 99;
    int cregStat = -1;
    int cfunState = -1;
    SimState simState = SimState::UNKNOWN;

    char modemResponse[16] = "NO RESPONSE";
    char modemInfo[256] = "NOT AVAILABLE";
    char simDetection[128] = "UNKNOWN";
    char simPinStatus[128] = "UNKNOWN";
    char simIccid[256] = "NOT AVAILABLE";
    char signalText[32] = "99,99";
    char regStatusText[128] = "UNKNOWN";
    char operatorText[256] = "NOT AVAILABLE";
    char currentBand[512] = "NOT QUERIED";
    char supportedBands[512] = "NOT QUERIED";
    char powerStatusText[256] = "NOT QUERIED";
    char smscText[256] = "NOT QUERIED";
    char cfunText[32] = "NOT QUERIED";

    char rawCpin[256] = "(not queried)";
    char rawCsq[256] = "(not queried)";
    char rawCreg[256] = "(not queried)";
    char diagnosis[256] = "Pending initial check.";
};

GsmDiagnostics gsmDiag;

void initGps();
void initGsm();
void readGpsStream();
void delayWithGps(uint32_t durationMs);
void checkSerialCommands();
void handleSerialCommand(const char* cmdBuf);
void trimWhitespace(char* str);
void drainGsm();
void copyText(char* destination, size_t destinationSize, const char* source);
bool lineEquals(const char* line, const char* token);
bool lineStartsWith(const char* line, const char* prefix);
bool waitForModemResponse(const char* expectedToken, uint32_t timeoutMs,
                          char* outBuf, size_t outSize);
bool sendAtCommand(const char* cmd, const char* expectedToken,
                   uint32_t timeoutMs, char* outBuf, size_t outSize);
bool waitForModemReady(char* outBuf, size_t outSize);
void resetModem();
SimState parseSimState(const char* response);
SimState waitForSimState(char* outBuf, size_t outSize);
bool parseCregStatus(const char* response, int& status);
void updateNetworkRegistration(const char* response);
void ensureModemConfigured();
void ensureBandConfiguration();
void requestNetworkSelectionIfNeeded();
void queryBandInformation(char* outBuf, size_t outSize);
void runGsmDiagnostics();
void runLightGsmCheck();
void buildGsmDiagnosis();
void printStatusReport();
bool waitForNetworkRegistration(uint32_t timeoutMs);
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

    if (!gsmBusy && millis() - lastGsmCheckMs >= GSM_CHECK_INTERVAL_MS) {
        lastGsmCheckMs = millis();
        runLightGsmCheck();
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
    // Drive RST high before the UART opens so a floating reset pin cannot
    // hold the modem in reset at boot.
    pinMode(GSM_RST_PIN, OUTPUT);
    digitalWrite(GSM_RST_PIN, HIGH);

    gsmSerial.setRxBufferSize(1024);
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

// Keeps the NEO-6M stream drained during long GSM waits. At 9600 baud the
// 1024-byte RX buffer overflows after ~1 s, so plain delay() loses fixes.
void delayWithGps(uint32_t durationMs) {
    uint32_t startMs = millis();
    while (millis() - startMs < durationMs) {
        readGpsStream();
        delay(5);
    }
}

void trimWhitespace(char* str) {
    if (!str) {
        return;
    }

    size_t len = strlen(str);
    while (len > 0 &&
           (str[len - 1] == '\r' || str[len - 1] == '\n' ||
            str[len - 1] == ' ' || str[len - 1] == '\t')) {
        str[--len] = '\0';
    }

    size_t start = 0;
    while (str[start] == '\r' || str[start] == '\n' ||
           str[start] == ' ' || str[start] == '\t') {
        start++;
    }
    if (start > 0) {
        memmove(str, str + start, len - start + 1);
    }
}

void drainGsm() {
    while (gsmSerial.available() > 0) {
        gsmSerial.read();
    }
}

void handleSerialCommand(const char* cmdBuf) {
    if (strcasecmp(cmdBuf, "GSM") == 0) {
        if (gsmBusy) {
            Serial.println(F("[GSM] Busy; try again after the current operation."));
            return;
        }
        runGsmDiagnostics();
        printStatusReport();
    } else if (strcasecmp(cmdBuf, "TESTSMS") == 0) {
        if (gsmBusy) {
            Serial.println(F("[TESTSMS] Busy; try again after the current operation."));
            return;
        }
        runLightGsmCheck();
        if (!gsmDiag.modemResponding || !gsmDiag.simReady) {
            Serial.println(F("[TESTSMS] Blocked: modem/SIM is not ready."));
            printStatusReport();
            return;
        }
        if (!waitForNetworkRegistration(NETWORK_REGISTRATION_TIMEOUT_MS)) {
            Serial.println(F("[TESTSMS] Blocked: network registration timed out."));
            printStatusReport();
            return;
        }
        sendSmsMessage(TARGET_PHONE_NUMBER, "ESP32 SIM800L SMS TEST");
    } else if (strcasecmp(cmdBuf, "SEND") == 0) {
        if (gsmBusy) {
            Serial.println(F("[SEND] Busy; try again after the current operation."));
            return;
        }
        if (!gps.location.isValid() || gps.location.age() >= 5000) {
            Serial.println(F("[SEND] Blocked: No recent valid GPS fix."));
            return;
        }
        runLightGsmCheck();
        if (!gsmDiag.modemResponding || !gsmDiag.simReady) {
            Serial.println(F("[SEND] Blocked: modem/SIM is not ready."));
            printStatusReport();
            return;
        }
        if (!waitForNetworkRegistration(NETWORK_REGISTRATION_TIMEOUT_MS)) {
            Serial.println(F("[SEND] Blocked: network registration timed out."));
            printStatusReport();
            return;
        }
        if (!gps.location.isValid() || gps.location.age() >= 5000) {
            Serial.println(F("[SEND] Blocked: GPS fix became stale while "
                             "waiting for network."));
            return;
        }

        char smsBody[160];
        snprintf(smsBody, sizeof(smsBody),
                 "Child Tracker Location:\nLat: %.6f\nLon: %.6f\n"
                 "https://maps.google.com/?q=%.6f,%.6f",
                 gps.location.lat(), gps.location.lng(),
                 gps.location.lat(), gps.location.lng());
        sendSmsMessage(TARGET_PHONE_NUMBER, smsBody);
    } else if (strcasecmp(cmdBuf, "SCAN") == 0) {
        if (gsmBusy) {
            Serial.println(F("[SCAN] Busy; try again after the current operation."));
            return;
        }
        gsmBusy = true;
        char scanResp[1024];
        Serial.println(F("[SCAN] Checking RF band (AT+CBAND?)..."));
        sendAtCommand("AT+CBAND?", "OK", 1500, scanResp, sizeof(scanResp));
        Serial.printf("AT+CBAND? -> %s\n", scanResp);
        Serial.println(F("[SCAN] Scanning nearby 2G towers (AT+COPS=?), please wait up to 35s..."));
        sendAtCommand("AT+COPS=?", "OK", 35000, scanResp, sizeof(scanResp));
        Serial.printf("AT+COPS=? -> %s\n", scanResp);
        gsmBusy = false;
    } else {
        Serial.printf("[CMD] Unknown command '%s'. Use: TESTSMS | SEND | GSM | SCAN\n",
                      cmdBuf);
    }
}

// Non-blocking line reader. Serial.readBytesUntil() used to stall the main
// loop (and the GPS parser) for the stream timeout on every partial line.
void checkSerialCommands() {
    static char incoming[24];
    static size_t incomingLength = 0;

    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n') {
            if (incomingLength == 0) {
                continue;
            }
            incoming[incomingLength] = '\0';
            incomingLength = 0;

            char cmdBuf[24];
            copyText(cmdBuf, sizeof(cmdBuf), incoming);
            trimWhitespace(cmdBuf);
            if (cmdBuf[0] != '\0') {
                handleSerialCommand(cmdBuf);
            }
        } else if (incomingLength + 1 < sizeof(incoming)) {
            incoming[incomingLength++] = c;
        }
    }
}

void copyText(char* destination, size_t destinationSize, const char* source) {
    if (!destination || destinationSize == 0) {
        return;
    }
    if (!source) {
        destination[0] = '\0';
        return;
    }
    snprintf(destination, destinationSize, "%.*s",
             static_cast<int>(destinationSize - 1), source);
}

bool lineEquals(const char* line, const char* token) {
    return line && token && strcmp(line, token) == 0;
}

bool lineStartsWith(const char* line, const char* prefix) {
    return line && prefix && strncmp(line, prefix, strlen(prefix)) == 0;
}

bool waitForModemResponse(const char* expectedToken, uint32_t timeoutMs,
                          char* outBuf, size_t outSize) {
    if (outBuf && outSize > 0) {
        outBuf[0] = '\0';
    }

    size_t idx = 0;
    uint32_t startMs = millis();
    bool foundExpected = false;
    bool restartSeen = false;
    bool powerWarningSeen = false;
    char line[192] = {0};
    size_t lineLength = 0;
    char tail[17] = {0};
    size_t tailLength = 0;

    while (millis() - startMs < timeoutMs) {
        readGpsStream();

        while (gsmSerial.available() > 0) {
            char c = static_cast<char>(gsmSerial.read());
            if (outBuf && idx + 1 < outSize) {
                outBuf[idx++] = c;
                outBuf[idx] = '\0';
            }

            if (tailLength + 1 < sizeof(tail)) {
                tail[tailLength++] = c;
                tail[tailLength] = '\0';
            } else {
                memmove(tail, tail + 1, sizeof(tail) - 2);
                tail[sizeof(tail) - 2] = c;
                tail[sizeof(tail) - 1] = '\0';
            }

            if (c == '\r' || c == '\n') {
                if (lineLength > 0) {
                    line[lineLength] = '\0';
                    if (lineEquals(line, "OK") &&
                        expectedToken && strcmp(expectedToken, "OK") == 0) {
                        foundExpected = true;
                    }
                    if (lineEquals(line, "ERROR") ||
                        lineStartsWith(line, "+CME ERROR") ||
                        lineStartsWith(line, "+CMS ERROR")) {
                        foundExpected = false;
                    }
                    if (strstr(line, "RDY") != nullptr && !restartSeen) {
                        restartSeen = true;
                        modemRestartCount++;
                        modemNeedsReconfigure = true;
                        gsmDiag.simReady = false;
                        gsmDiag.simInserted = false;
                        gsmDiag.simState = SimState::UNKNOWN;
                        gsmDiag.networkRegistered = false;
                        gsmDiag.cregStat = -1;
                        gsmDiag.cfunState = -1;
                        networkSelectionTried = false;
                    }
                    if ((strstr(line, "UNDER-VOLTAGE") != nullptr ||
                         strstr(line, "OVER-VOLTAGE") != nullptr) &&
                        !powerWarningSeen) {
                        powerWarningSeen = true;
                        powerWarningCount++;
                    }
                }
                lineLength = 0;
                line[0] = '\0';
            } else if (lineLength + 1 < sizeof(line)) {
                line[lineLength++] = c;
                line[lineLength] = '\0';
            }

            if (expectedToken && strcmp(expectedToken, ">") == 0 &&
                strstr(tail, ">") != nullptr) {
                foundExpected = true;
            }
        }

        if (foundExpected) {
            delay(40);
            while (gsmSerial.available() > 0) {
                char c = static_cast<char>(gsmSerial.read());
                if (outBuf && idx + 1 < outSize) {
                    outBuf[idx++] = c;
                    outBuf[idx] = '\0';
                }
            }
            break;
        }

        if (outBuf && (lineStartsWith(line, "+CME ERROR") ||
                       lineStartsWith(line, "+CMS ERROR") ||
                       lineEquals(line, "ERROR"))) {
            uint32_t errDrainStart = millis();
            while (millis() - errDrainStart < 150) {
                readGpsStream();
                while (gsmSerial.available() > 0) {
                    char c = static_cast<char>(gsmSerial.read());
                    if (outBuf && idx + 1 < outSize) {
                        outBuf[idx++] = c;
                        outBuf[idx] = '\0';
                    }
                    if (c == '\n') {
                        break;
                    }
                }
                delay(1);
            }
            break;
        }

        delay(1);
    }

    if (outBuf) {
        trimWhitespace(outBuf);
    }
    return foundExpected;
}

bool sendAtCommand(const char* cmd, const char* expectedToken,
                   uint32_t timeoutMs, char* outBuf, size_t outSize) {
    if (!cmd || cmd[0] == '\0') {
        return false;
    }

    // Flush stale unsolicited responses before each AT command.
    drainGsm();
    gsmSerial.println(cmd);
    return waitForModemResponse(expectedToken, timeoutMs, outBuf, outSize);
}

bool waitForModemReady(char* outBuf, size_t outSize) {
    for (uint8_t attempt = 0; attempt < MODEM_STARTUP_RETRY_COUNT; attempt++) {
        if (sendAtCommand("AT", "OK", 1000, outBuf, outSize)) {
            return true;
        }
        delay(500);
    }
    resetModem();
    return sendAtCommand("AT", "OK", 1000, outBuf, outSize);
}

void resetModem() {
    Serial.println(F("[GSM] Modem did not answer; pulsing RST."));
    modemNeedsReconfigure = true;
    pinMode(GSM_RST_PIN, OUTPUT);
    digitalWrite(GSM_RST_PIN, LOW);
    delay(100);
    digitalWrite(GSM_RST_PIN, HIGH);

    uint32_t startMs = millis();
    char tail[4] = {0};
    size_t tailLength = 0;
    while (millis() - startMs < 5000) {
        readGpsStream();
        while (gsmSerial.available() > 0) {
            char c = static_cast<char>(gsmSerial.read());
            if (tailLength + 1 < sizeof(tail)) {
                tail[tailLength++] = c;
                tail[tailLength] = '\0';
            } else {
                memmove(tail, tail + 1, sizeof(tail) - 2);
                tail[sizeof(tail) - 2] = c;
                tail[sizeof(tail) - 1] = '\0';
            }
            if (strstr(tail, "RDY") != nullptr) {
                modemRestartCount++;
                return;
            }
        }
        delay(1);
    }
}

SimState parseSimState(const char* response) {
    if (!response) {
        return SimState::FAILED;
    }
    if (strstr(response, "NOT READY") != nullptr ||
        strstr(response, "not ready") != nullptr) {
        return SimState::NOT_READY;
    }
    if (strstr(response, "+CPIN: READY") != nullptr) {
        return SimState::READY;
    }
    if (strstr(response, "SIM PIN") != nullptr) {
        return SimState::PIN_REQUIRED;
    }
    if (strstr(response, "SIM PUK") != nullptr) {
        return SimState::PUK_REQUIRED;
    }
    if (strstr(response, "NOT INSERTED") != nullptr ||
        strstr(response, "not inserted") != nullptr) {
        return SimState::NOT_INSERTED;
    }
    if (strstr(response, "SIM busy") != nullptr ||
        strstr(response, "SIM BUSY") != nullptr) {
        return SimState::BUSY;
    }
    // Numeric +CME ERROR codes, used before AT+CMEE=2 takes effect (for
    // example right after a modem restart).
    if (strstr(response, "+CME ERROR: 10") != nullptr) {
        return SimState::NOT_INSERTED;
    }
    if (strstr(response, "+CME ERROR: 11") != nullptr) {
        return SimState::PIN_REQUIRED;
    }
    if (strstr(response, "+CME ERROR: 12") != nullptr) {
        return SimState::PUK_REQUIRED;
    }
    if (strstr(response, "+CME ERROR: 13") != nullptr) {
        return SimState::FAILED;
    }
    if (strstr(response, "+CME ERROR: 14") != nullptr) {
        return SimState::BUSY;
    }
    return SimState::FAILED;
}

SimState waitForSimState(char* outBuf, size_t outSize) {
    SimState lastState = SimState::FAILED;

    for (uint8_t attempt = 0; attempt < SIM_READY_RETRY_COUNT; attempt++) {
        Serial.printf("[GSM] Waiting for SIM readiness (%u/%u)...\n",
                      static_cast<unsigned>(attempt + 1),
                      static_cast<unsigned>(SIM_READY_RETRY_COUNT));

        bool commandOk = sendAtCommand("AT+CPIN?", "OK", 2500,
                                       outBuf, outSize);
        SimState state = parseSimState(outBuf);
        if (state != SimState::FAILED || commandOk) {
            if (state == SimState::READY ||
                state == SimState::PIN_REQUIRED ||
                state == SimState::PUK_REQUIRED ||
                state == SimState::NOT_INSERTED) {
                return state;
            }
            lastState = state;
        }
        delayWithGps(1500);
    }
    return lastState;
}
bool parseCregStatus(const char* response, int& status) {
    if (!response) {
        return false;
    }

    const char* cursor = response;
    bool found = false;
    while ((cursor = strstr(cursor, "+CREG:")) != nullptr) {
        const char* values = cursor + 6;
        while (*values == ' ') {
            values++;
        }

        int first = -1;
        int second = -1;
        int parsed = sscanf(values, "%d,%d", &first, &second);
        if (parsed == 2) {
            // Read response: +CREG: <n>,<stat>[,...]
            status = second;
            found = true;
        } else if (parsed == 1) {
            // Unsolicited form: +CREG: <stat> (AT+CREG=1/2 is enabled)
            status = first;
            found = true;
        }
        cursor = values;
    }
    return found;
}

void updateNetworkRegistration(const char* response) {
    gsmDiag.networkRegistered = false;
    gsmDiag.cregStat = -1;
    if (!parseCregStatus(response, gsmDiag.cregStat)) {
        snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                 "PARSE ERROR");
        return;
    }

    switch (gsmDiag.cregStat) {
        case 0:
            snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                     "NOT REGISTERED (0)");
            break;
        case 1:
            gsmDiag.networkRegistered = true;
            snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                     "REGISTERED HOME (1)");
            break;
        case 2:
            snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                     "SEARCHING (2)");
            break;
        case 3:
            snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                     "REGISTRATION DENIED (3)");
            break;
        case 4:
            snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                     "UNKNOWN (4)");
            break;
        case 5:
            gsmDiag.networkRegistered = true;
            snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                     "REGISTERED ROAMING (5)");
            break;
        default:
            snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                     "STATE (%d)", gsmDiag.cregStat);
            break;
    }
}

// Applies the settings that are lost on every SIM800L reset (RDY): echo off,
// verbose errors, registration URCs and RF functionality.
void ensureModemConfigured() {
    if (!modemNeedsReconfigure) {
        return;
    }

    // Clear the flag first: if a command below makes the modem reboot, the
    // RDY handler in waitForModemResponse() sets it again for the next pass.
    modemNeedsReconfigure = false;

    char response[256];
    sendAtCommand("ATE0", "OK", 500, response, sizeof(response));
    sendAtCommand("AT+CMEE=2", "OK", 500, response, sizeof(response));
    // Enable registration URCs so status changes reach the parser.
    sendAtCommand("AT+CREG=2", "OK", 1000, response, sizeof(response));

    // A stored CFUN=0 (minimum) or CFUN=4 (RF disabled) survives power
    // cycles and silently prevents any network registration.
    gsmDiag.cfunState = -1;
    if (sendAtCommand("AT+CFUN?", "OK", 2000, response, sizeof(response))) {
        const char* p = strstr(response, "+CFUN:");
        if (p) {
            sscanf(p, "+CFUN: %d", &gsmDiag.cfunState);
        }
    }
    if (gsmDiag.cfunState != 1) {
        Serial.printf("[GSM] CFUN is %d; forcing full functionality "
                      "(AT+CFUN=1)...\n", gsmDiag.cfunState);
        if (sendAtCommand("AT+CFUN=1", "OK", 10000,
                          response, sizeof(response))) {
            delayWithGps(2000);
            gsmDiag.cfunState = 1;
        }
    }

    if (gsmDiag.cfunState == 1) {
        copyText(gsmDiag.cfunText, sizeof(gsmDiag.cfunText), "FULL (1)");
    } else if (gsmDiag.cfunState < 0) {
        copyText(gsmDiag.cfunText, sizeof(gsmDiag.cfunText), "UNKNOWN");
    } else {
        snprintf(gsmDiag.cfunText, sizeof(gsmDiag.cfunText),
                 "NOT FULL (%d)", gsmDiag.cfunState);
    }
}

// Writes the quad-band setting once per boot if the modem is restricted to a
// single band. The SIM800 parameter is the quoted string "ALL_BAND";
// "ALL_MODE" is not valid and returns +CME ERROR.
void ensureBandConfiguration() {
    if (bandConfigApplied) {
        return;
    }

    char response[384];
    if (!sendAtCommand("AT+CBAND?", "OK", 2000, response, sizeof(response))) {
        if (response[0] == '\0') {
            // No answer at all: retry on the next pass.
            return;
        }
        // Firmware answered but does not support CBAND; leave it alone.
        bandConfigApplied = true;
        return;
    }

    const char* band = strstr(response, "+CBAND:");
    if (band != nullptr && strstr(band, "ALL_BAND") != nullptr) {
        bandConfigApplied = true;
        return;
    }

    Serial.println(F("[GSM] Forcing quad-band operation "
                     "(AT+CBAND=\"ALL_BAND\")..."));
    if (sendAtCommand("AT+CBAND=\"ALL_BAND\"", "OK", 5000,
                      response, sizeof(response))) {
        Serial.println(F("[GSM] Band set to ALL_BAND."));
    } else if (response[0] == '\0') {
        // Timeout: the modem may be rebooting after the write. Keep the
        // flag clear so a later pass re-reads the band.
        return;
    } else {
        Serial.println(F("[GSM] Band write rejected; firmware may handle "
                         "bands automatically."));
    }
    bandConfigApplied = true;
}

void requestNetworkSelectionIfNeeded() {
    if (!gsmDiag.modemResponding || !gsmDiag.simReady) {
        return;
    }

    bool initialSelection = !networkSelectionTried;
    bool retryUnregistered =
        gsmDiag.cregStat != 1 && gsmDiag.cregStat != 5;
    if (!initialSelection && !retryUnregistered) {
        return;
    }

    // Never re-issue AT+COPS=0 while a previous PLMN search may still be
    // running: doing so aborts and restarts the search, which can keep CREG
    // at 2 forever on a weak 2G cell.
    if (!initialSelection &&
        millis() - lastNetworkSelectionMs < NETWORK_SELECTION_RETRY_MS) {
        return;
    }

    char response[512];
    lastNetworkSelectionMs = millis();
    networkSelectionTried = true;
    Serial.println(F("[GSM] Requesting automatic 2G network selection "
                     "(AT+COPS=0)..."));
    if (!sendAtCommand("AT+COPS=0", "OK", NETWORK_SELECTION_TIMEOUT_MS,
                       response, sizeof(response))) {
        Serial.println(F("[GSM] AT+COPS=0 did not confirm in time; "
                         "continuing to poll CREG."));
    }
}

void queryBandInformation(char* outBuf, size_t outSize) {
    if (sendAtCommand("AT+CBAND=?", "OK", 5000, outBuf, outSize)) {
        const char* supported = strstr(outBuf, "+CBAND:");
        if (supported) {
            copyText(gsmDiag.supportedBands,
                     sizeof(gsmDiag.supportedBands), supported);
        }
    }

    if (sendAtCommand("AT+CBAND?", "OK", 2000, outBuf, outSize)) {
        const char* current = strstr(outBuf, "+CBAND:");
        if (current) {
            copyText(gsmDiag.currentBand, sizeof(gsmDiag.currentBand),
                     current);
            bandInfoAvailable = true;
        }
    }
}

void runGsmDiagnostics() {
    if (gsmBusy) {
        return;
    }

    gsmBusy = true;
    char resp[1024];

    gsmDiag.modemResponding = waitForModemReady(resp, sizeof(resp));

    if (!gsmDiag.modemResponding) {
        snprintf(gsmDiag.modemResponse, sizeof(gsmDiag.modemResponse),
                 "NO RESPONSE");
        snprintf(gsmDiag.modemInfo, sizeof(gsmDiag.modemInfo),
                 "NOT AVAILABLE");
        snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection),
                 "UNKNOWN");
        snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus),
                 "UNKNOWN");
        snprintf(gsmDiag.simIccid, sizeof(gsmDiag.simIccid),
                 "NOT AVAILABLE");
        snprintf(gsmDiag.signalText, sizeof(gsmDiag.signalText), "UNKNOWN");
        snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                 "UNKNOWN");
        snprintf(gsmDiag.operatorText, sizeof(gsmDiag.operatorText),
                 "NOT AVAILABLE");
        snprintf(gsmDiag.currentBand, sizeof(gsmDiag.currentBand),
                 "NOT AVAILABLE");
        snprintf(gsmDiag.supportedBands, sizeof(gsmDiag.supportedBands),
                 "NOT AVAILABLE");
        snprintf(gsmDiag.powerStatusText, sizeof(gsmDiag.powerStatusText),
                 "NOT AVAILABLE");
        snprintf(gsmDiag.smscText, sizeof(gsmDiag.smscText),
                 "NOT AVAILABLE");
        snprintf(gsmDiag.rawCpin, sizeof(gsmDiag.rawCpin),
                 "(no modem response)");
        snprintf(gsmDiag.rawCsq, sizeof(gsmDiag.rawCsq),
                 "(no modem response)");
        snprintf(gsmDiag.rawCreg, sizeof(gsmDiag.rawCreg),
                 "(no modem response)");
        gsmDiag.cfunState = -1;
        snprintf(gsmDiag.cfunText, sizeof(gsmDiag.cfunText), "UNKNOWN");
        gsmDiag.simInserted = false;
        gsmDiag.simReady = false;
        gsmDiag.networkRegistered = false;
        buildGsmDiagnosis();
        gsmBusy = false;
        return;
    }

    snprintf(gsmDiag.modemResponse, sizeof(gsmDiag.modemResponse), "OK");

    // ATE0 / AT+CMEE / AT+CREG / AT+CFUN are not persisted across resets, so
    // they are re-applied every time the modem (re)starts.
    ensureModemConfigured();
    ensureBandConfiguration();

    if (!bandInfoAvailable) {
        queryBandInformation(resp, sizeof(resp));
    }

    if (sendAtCommand("ATI", "OK", 1000, resp, sizeof(resp))) {
        char* okPos = strstr(resp, "\nOK");
        if (!okPos) {
            okPos = strstr(resp, "\rOK");
        }
        if (okPos) {
            *okPos = '\0';
        }
        trimWhitespace(resp);
        copyText(gsmDiag.modemInfo, sizeof(gsmDiag.modemInfo),
                 resp[0] ? resp : "OK");
    } else {
        snprintf(gsmDiag.modemInfo, sizeof(gsmDiag.modemInfo),
                 "NOT AVAILABLE");
    }

    if (sendAtCommand("AT+CBC", "OK", 1000, resp, sizeof(resp))) {
        const char* p = strstr(resp, "+CBC:");
        int chargeState = -1;
        int batteryLevel = -1;
        int voltageMv = -1;
        if (p && sscanf(p, "+CBC: %d,%d,%d",
                        &chargeState, &batteryLevel, &voltageMv) == 3) {
            snprintf(gsmDiag.powerStatusText, sizeof(gsmDiag.powerStatusText),
                     "CHARGE %d, BATTERY %d%%, %d mV",
                     chargeState, batteryLevel, voltageMv);
        } else {
            snprintf(gsmDiag.powerStatusText, sizeof(gsmDiag.powerStatusText),
                     "PARSE ERROR");
        }
    } else {
        snprintf(gsmDiag.powerStatusText, sizeof(gsmDiag.powerStatusText),
                 "UNAVAILABLE");
    }

    // CPIN READY is the single source of truth for SIM readiness/insertion.
    gsmDiag.simState = waitForSimState(resp, sizeof(resp));
    gsmDiag.simReady = gsmDiag.simState == SimState::READY;
    gsmDiag.simInserted =
        gsmDiag.simState != SimState::NOT_INSERTED &&
        gsmDiag.simState != SimState::UNKNOWN &&
        gsmDiag.simState != SimState::FAILED;
    copyText(gsmDiag.rawCpin, sizeof(gsmDiag.rawCpin),
             resp[0] ? resp : "(timeout / no response)");

    switch (gsmDiag.simState) {
        case SimState::READY:
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus),
                     "READY");
            break;
        case SimState::PIN_REQUIRED:
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus),
                     "SIM PIN REQUIRED");
            break;
        case SimState::PUK_REQUIRED:
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus),
                     "SIM PUK REQUIRED");
            break;
        case SimState::NOT_INSERTED:
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus),
                     "SIM NOT INSERTED");
            break;
        case SimState::NOT_READY:
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus),
                     "SIM NOT READY");
            break;
        case SimState::BUSY:
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus),
                     "SIM BUSY");
            break;
        default:
            snprintf(gsmDiag.simPinStatus, sizeof(gsmDiag.simPinStatus),
                     "ERROR");
            break;
    }

    if (sendAtCommand("AT+CSMINS?", "OK", 1000, resp, sizeof(resp))) {
        const char* p = strstr(resp, "+CSMINS:");
        int nVal = 0;
        int insertedVal = -1;
        if (p && sscanf(p, "+CSMINS: %d,%d", &nVal, &insertedVal) == 2) {
            if (insertedVal == 1) {
                snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection),
                         "DETECTED (+CSMINS: %d,1)", nVal);
            } else if (insertedVal == 0) {
                snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection),
                         "NOT DETECTED (+CSMINS: %d,0)", nVal);
            } else {
                snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection),
                         "UNKNOWN (+CSMINS: %d,%d)", nVal, insertedVal);
            }
            if (insertedVal == 1 &&
                (gsmDiag.simState == SimState::FAILED ||
                 gsmDiag.simState == SimState::UNKNOWN)) {
                // Card is physically present but not answering CPIN.
                gsmDiag.simInserted = true;
            }
        } else {
            snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection),
                     "PARSE ERROR");
        }
    } else {
        snprintf(gsmDiag.simDetection, sizeof(gsmDiag.simDetection),
                 "CSMINS ERROR");
    }

    if (gsmDiag.simReady &&
        sendAtCommand("AT+CCID", "OK", 1000, resp, sizeof(resp))) {
        char* okPos = strstr(resp, "\nOK");
        if (!okPos) {
            okPos = strstr(resp, "\rOK");
        }
        if (okPos) {
            *okPos = '\0';
        }
        trimWhitespace(resp);
        copyText(gsmDiag.simIccid, sizeof(gsmDiag.simIccid),
                 resp[0] ? resp : "NOT AVAILABLE");
    } else {
        snprintf(gsmDiag.simIccid, sizeof(gsmDiag.simIccid),
                 "NOT AVAILABLE");
    }

    if (gsmDiag.simReady &&
        sendAtCommand("AT+CSCA?", "OK", 1000, resp, sizeof(resp))) {
        const char* p = strstr(resp, "+CSCA:");
        if (p) {
            copyText(gsmDiag.smscText, sizeof(gsmDiag.smscText), p);
        } else {
            snprintf(gsmDiag.smscText, sizeof(gsmDiag.smscText),
                     "PARSE ERROR");
        }
    } else {
        snprintf(gsmDiag.smscText, sizeof(gsmDiag.smscText),
                 "NOT AVAILABLE");
    }

    gsmDiag.rssi = 99;
    gsmDiag.ber = 99;
    if (sendAtCommand("AT+CSQ", "OK", 1000, resp, sizeof(resp))) {
        copyText(gsmDiag.rawCsq, sizeof(gsmDiag.rawCsq),
                 resp[0] ? resp : "(empty)");
        const char* p = strstr(resp, "+CSQ:");
        if (p && sscanf(p, "+CSQ: %d,%d",
                        &gsmDiag.rssi, &gsmDiag.ber) == 2) {
            snprintf(gsmDiag.signalText, sizeof(gsmDiag.signalText),
                     "%d,%d", gsmDiag.rssi, gsmDiag.ber);
        } else {
            snprintf(gsmDiag.signalText, sizeof(gsmDiag.signalText),
                     "PARSE ERROR");
        }
    } else {
        copyText(gsmDiag.rawCsq, sizeof(gsmDiag.rawCsq),
                 resp[0] ? resp : "(timeout / no response)");
        snprintf(gsmDiag.signalText, sizeof(gsmDiag.signalText), "ERROR");
    }

    if (sendAtCommand("AT+CREG?", "OK", 1000, resp, sizeof(resp))) {
        copyText(gsmDiag.rawCreg, sizeof(gsmDiag.rawCreg),
                 resp[0] ? resp : "(empty)");
        updateNetworkRegistration(resp);
    } else {
        copyText(gsmDiag.rawCreg, sizeof(gsmDiag.rawCreg),
                 resp[0] ? resp : "(timeout / no response)");
        snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                 "ERROR");
        gsmDiag.networkRegistered = false;
        gsmDiag.cregStat = -1;
    }

    requestNetworkSelectionIfNeeded();

    if (gsmDiag.simReady &&
        sendAtCommand("AT+CREG?", "OK", 1000, resp, sizeof(resp))) {
        copyText(gsmDiag.rawCreg, sizeof(gsmDiag.rawCreg),
                 resp[0] ? resp : "(empty)");
        updateNetworkRegistration(resp);
    }

    if (sendAtCommand("AT+COPS?", "OK", 1000, resp, sizeof(resp))) {
        const char* cops = strstr(resp, "+COPS:");
        const char* q1 = cops ? strchr(cops, '"') : nullptr;
        const char* q2 = q1 ? strchr(q1 + 1, '"') : nullptr;
        if (q1 && q2 && q2 > q1 + 1) {
            size_t copyLen = static_cast<size_t>(q2 - q1 - 1);
            if (copyLen >= sizeof(gsmDiag.operatorText)) {
                copyLen = sizeof(gsmDiag.operatorText) - 1;
            }
            memcpy(gsmDiag.operatorText, q1 + 1, copyLen);
            gsmDiag.operatorText[copyLen] = '\0';
        } else {
            snprintf(gsmDiag.operatorText, sizeof(gsmDiag.operatorText),
                     "NOT AVAILABLE");
        }
    } else {
        snprintf(gsmDiag.operatorText, sizeof(gsmDiag.operatorText),
                 "NOT AVAILABLE");
    }

    buildGsmDiagnosis();
    gsmBusy = false;
}

void runLightGsmCheck() {
    if (gsmBusy) {
        return;
    }

    gsmBusy = true;
    char resp[1024];

    gsmDiag.modemResponding =
        sendAtCommand("AT", "OK", 1000, resp, sizeof(resp));
    if (!gsmDiag.modemResponding) {
        gsmDiag.simReady = false;
        gsmDiag.simInserted = false;
        gsmDiag.simState = SimState::FAILED;
        gsmDiag.networkRegistered = false;
        gsmDiag.cregStat = -1;
        snprintf(gsmDiag.modemResponse, sizeof(gsmDiag.modemResponse),
                 "NO RESPONSE");
        snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                 "UNKNOWN");
        gsmBusy = false;
        return;
    }

    snprintf(gsmDiag.modemResponse, sizeof(gsmDiag.modemResponse), "OK");

    // Re-apply ATE0/CMEE/CREG/CFUN if the modem restarted since the last pass.
    ensureModemConfigured();
    ensureBandConfiguration();

    if (sendAtCommand("AT+CPIN?", "OK", 2500, resp, sizeof(resp))) {
        gsmDiag.simState = parseSimState(resp);
        gsmDiag.simReady = gsmDiag.simState == SimState::READY;
        gsmDiag.simInserted =
            gsmDiag.simState != SimState::NOT_INSERTED &&
            gsmDiag.simState != SimState::UNKNOWN &&
            gsmDiag.simState != SimState::FAILED;
        copyText(gsmDiag.rawCpin, sizeof(gsmDiag.rawCpin),
                 resp[0] ? resp : "(timeout / no response)");
        switch (gsmDiag.simState) {
            case SimState::READY:
                copyText(gsmDiag.simPinStatus,
                         sizeof(gsmDiag.simPinStatus), "READY");
                break;
            case SimState::PIN_REQUIRED:
                copyText(gsmDiag.simPinStatus,
                         sizeof(gsmDiag.simPinStatus), "SIM PIN REQUIRED");
                break;
            case SimState::PUK_REQUIRED:
                copyText(gsmDiag.simPinStatus,
                         sizeof(gsmDiag.simPinStatus), "SIM PUK REQUIRED");
                break;
            case SimState::NOT_INSERTED:
                copyText(gsmDiag.simPinStatus,
                         sizeof(gsmDiag.simPinStatus), "SIM NOT INSERTED");
                break;
            case SimState::NOT_READY:
                copyText(gsmDiag.simPinStatus,
                         sizeof(gsmDiag.simPinStatus), "SIM NOT READY");
                break;
            case SimState::BUSY:
                copyText(gsmDiag.simPinStatus,
                         sizeof(gsmDiag.simPinStatus), "SIM BUSY");
                break;
            default:
                copyText(gsmDiag.simPinStatus,
                         sizeof(gsmDiag.simPinStatus), "FAILED");
                break;
        }
    } else {
        gsmDiag.simReady = false;
        gsmDiag.simInserted = false;
        gsmDiag.simState = SimState::FAILED;
        copyText(gsmDiag.simPinStatus,
                 sizeof(gsmDiag.simPinStatus), "FAILED");
    }

    gsmDiag.rssi = 99;
    gsmDiag.ber = 99;
    if (sendAtCommand("AT+CSQ", "OK", 1000, resp, sizeof(resp))) {
        copyText(gsmDiag.rawCsq, sizeof(gsmDiag.rawCsq),
                 resp[0] ? resp : "(empty)");
        const char* p = strstr(resp, "+CSQ:");
        if (p && sscanf(p, "+CSQ: %d,%d",
                        &gsmDiag.rssi, &gsmDiag.ber) == 2) {
            snprintf(gsmDiag.signalText, sizeof(gsmDiag.signalText),
                     "%d,%d", gsmDiag.rssi, gsmDiag.ber);
        } else {
            snprintf(gsmDiag.signalText, sizeof(gsmDiag.signalText),
                     "PARSE ERROR");
        }
    } else {
        copyText(gsmDiag.signalText, sizeof(gsmDiag.signalText), "ERROR");
    }

    if (sendAtCommand("AT+CREG?", "OK", 1000, resp, sizeof(resp))) {
        copyText(gsmDiag.rawCreg, sizeof(gsmDiag.rawCreg),
                 resp[0] ? resp : "(empty)");
        updateNetworkRegistration(resp);
    } else {
        gsmDiag.networkRegistered = false;
        gsmDiag.cregStat = -1;
        snprintf(gsmDiag.regStatusText, sizeof(gsmDiag.regStatusText),
                 "ERROR");
    }

    requestNetworkSelectionIfNeeded();

    if (sendAtCommand("AT+COPS?", "OK", 1000, resp, sizeof(resp))) {
        const char* cops = strstr(resp, "+COPS:");
        const char* q1 = cops ? strchr(cops, '"') : nullptr;
        const char* q2 = q1 ? strchr(q1 + 1, '"') : nullptr;
        if (q1 && q2 && q2 > q1 + 1) {
            size_t copyLen = static_cast<size_t>(q2 - q1 - 1);
            if (copyLen >= sizeof(gsmDiag.operatorText)) {
                copyLen = sizeof(gsmDiag.operatorText) - 1;
            }
            memcpy(gsmDiag.operatorText, q1 + 1, copyLen);
            gsmDiag.operatorText[copyLen] = '\0';
        } else {
            snprintf(gsmDiag.operatorText, sizeof(gsmDiag.operatorText),
                     "NOT AVAILABLE");
        }
    } else {
        snprintf(gsmDiag.operatorText, sizeof(gsmDiag.operatorText),
                 "NOT AVAILABLE");
    }

    buildGsmDiagnosis();
    gsmBusy = false;
}

bool waitForNetworkRegistration(uint32_t timeoutMs) {
    uint32_t startMs = millis();
    uint32_t lastPollMs = 0;

    // The modem may have restarted while we were idle; make sure RF is on
    // before waiting for registration.
    ensureModemConfigured();

    Serial.println(F("[GSM] Waiting for network registration (1 or 5)..."));
    while (millis() - startMs < timeoutMs) {
        if (millis() - lastPollMs >= NETWORK_REGISTRATION_POLL_MS) {
            lastPollMs = millis();
            char response[1024];
            if (sendAtCommand("AT+CREG?", "OK", 2000,
                              response, sizeof(response))) {
                copyText(gsmDiag.rawCreg, sizeof(gsmDiag.rawCreg),
                         response[0] ? response : "(empty)");
                updateNetworkRegistration(response);
                Serial.printf("[GSM] Registration: %s\n",
                              gsmDiag.regStatusText);
                if (gsmDiag.networkRegistered) {
                    return true;
                }
                requestNetworkSelectionIfNeeded();
            } else {
                Serial.println(F("[GSM] CREG query failed; retrying..."));
            }
        }
        readGpsStream();
        delay(100);
    }

    return false;
}

void buildGsmDiagnosis() {
    if (!gsmDiag.modemResponding) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "Modem not responding to AT. Check VCC (3.4-4.4V), "
                 "common GND, TXD->GPIO26, RXD->GPIO27.");
    } else if (gsmDiag.simState == SimState::PIN_REQUIRED) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM PIN is required.");
    } else if (gsmDiag.simState == SimState::PUK_REQUIRED) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM PUK is required.");
    } else if (gsmDiag.simState == SimState::NOT_INSERTED) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM is not inserted.");
    } else if (gsmDiag.simState == SimState::BUSY) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM remains busy after retries. Check seating and "
                 "supply stability.");
    } else if (!gsmDiag.simInserted) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM detection failure (not a network issue yet). "
                 "Check SIM slot contacts or VSIM power.");
    } else if (!gsmDiag.simReady) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM is not READY (see RAW CPIN RESPONSE).");
    } else if (gsmDiag.cfunState >= 0 && gsmDiag.cfunState != 1) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "RF is disabled (CFUN=%d). Registration is impossible "
                 "until AT+CFUN=1 succeeds.", gsmDiag.cfunState);
    } else if (gsmDiag.cregStat == 3) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "Network registration was denied by the selected operator.");
    } else if (gsmDiag.cregStat == 2) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM is READY and searching for a compatible 2G network.");
    } else if (gsmDiag.rssi == 0) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM is READY but RSSI 0 means no measurable signal "
                 "(<= -115 dBm).");
    } else if (gsmDiag.rssi == 99) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM is READY but RSSI 99 means signal is unknown or "
                 "not detectable.");
    } else if (gsmDiag.cregStat == 4) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "Network registration status is unknown.");
    } else if (!gsmDiag.networkRegistered) {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "SIM is READY and signal present, but not registered "
                 "(CREG=%d).", gsmDiag.cregStat);
    } else {
        snprintf(gsmDiag.diagnosis, sizeof(gsmDiag.diagnosis),
                 "Modem, SIM, and 2G network registration are healthy.");
    }
}

bool sendSmsMessage(const char* phoneNumber, const char* messageBody) {
    gsmBusy = true;
    char resp[1024];

    Serial.println();
    Serial.println(F("========== SMS TRANSMISSION =========="));
    Serial.printf("MODEM STATUS   : %s\n", gsmDiag.modemResponse);
    Serial.printf("SIM STATUS     : %s\n", gsmDiag.simPinStatus);
    Serial.printf("NETWORK STATUS : %s\n", gsmDiag.regStatusText);
    Serial.printf("SIGNAL STRENGTH: %s\n", gsmDiag.signalText);

    bool placeholderNumber =
        !phoneNumber ||
        strcmp(phoneNumber, "YOUR_PHONE_NUMBER") == 0 ||
        strcmp(phoneNumber, "+91XXXXXXXXXX") == 0 ||
        strchr(phoneNumber, 'X') != nullptr ||
        strchr(phoneNumber, 'x') != nullptr;
    if (placeholderNumber) {
        Serial.println(F("FINAL RESULT   : FAILED "
                         "(TARGET_PHONE_NUMBER is still a placeholder)"));
        Serial.println(F("======================================"));
        gsmBusy = false;
        return false;
    }

    // Without a service centre address on the SIM, AT+CMGS fails with
    // +CMS ERROR 330 even when the modem is registered.
    if (sendAtCommand("AT+CSCA?", "OK", 2000, resp, sizeof(resp))) {
        const char* sca = strstr(resp, "+CSCA:");
        bool haveSmsc = false;
        if (sca) {
            const char* p = sca + 6;
            while (*p == ' ' || *p == '"') {
                p++;
            }
            haveSmsc = *p >= '0' && *p <= '9';
        }
        if (!haveSmsc) {
            Serial.println(F("WARNING        : No SMSC stored on the SIM; "
                             "AT+CMGS will fail with +CMS ERROR 330."));
        }
    }

    bool cscsOk = sendAtCommand("AT+CSCS=\"GSM\"", "OK", 2000,
                                resp, sizeof(resp));
    Serial.printf("CHARSET        : %s\n", cscsOk ? "GSM (OK)" : resp);
    if (!cscsOk) {
        Serial.printf("MODEM ERROR    : %s\n", resp[0] ? resp : "(no response)");
        Serial.println(F("FINAL RESULT   : FAILED (AT+CSCS=\"GSM\" failed)"));
        Serial.println(F("======================================"));
        gsmBusy = false;
        return false;
    }

    bool cmgfOk = sendAtCommand("AT+CMGF=1", "OK", 2000,
                                resp, sizeof(resp));
    Serial.printf("SMS MODE       : %s\n", cmgfOk ? "TEXT (OK)" : resp);
    if (!cmgfOk) {
        Serial.printf("MODEM ERROR    : %s\n", resp[0] ? resp : "(no response)");
        Serial.println(F("FINAL RESULT   : FAILED (AT+CMGF=1 failed)"));
        Serial.println(F("======================================"));
        gsmBusy = false;
        return false;
    }

    char cmgsCmd[48];
    snprintf(cmgsCmd, sizeof(cmgsCmd), "AT+CMGS=\"%s\"", phoneNumber);
    bool promptOk = sendAtCommand(cmgsCmd, ">", 5000, resp, sizeof(resp));
    Serial.printf("CMGS PROMPT    : %s\n",
                  promptOk ? "RECEIVED (>)" : resp);
    if (!promptOk) {
        Serial.printf("MODEM ERROR    : %s\n", resp[0] ? resp : "(no response)");
        Serial.println(F("FINAL RESULT   : FAILED (No '>' prompt)"));
        Serial.println(F("======================================"));
        gsmBusy = false;
        return false;
    }

    // No drain here: the SMS body and Ctrl+Z must be followed directly by
    // the modem's +CMGS response and final OK.
    gsmSerial.print(messageBody);
    Serial.println(F("MESSAGE BODY   : SENT"));
    gsmSerial.write(0x1A);
    Serial.println(F("CTRL+Z         : SENT (0x1A)"));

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

    bool success = gotOk && cmgsPos != nullptr;
    if (!success && strstr(resp, "ERROR") != nullptr) {
        Serial.printf("MODEM ERROR    : %s\n", resp);
    }
    Serial.printf("FINAL RESULT   : %s\n",
                  success ? "SUCCESS (+CMGS + OK confirmed)" : "FAILED");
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
                  (unsigned long)(gps.satellites.isValid()
                                      ? gps.satellites.value()
                                      : 0),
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
    Serial.printf("FUNCTIONALITY (CFUN): %s\n", gsmDiag.cfunText);
    Serial.printf("MODEM RESTART COUNT : %u\n", modemRestartCount);
    Serial.printf("POWER STATUS        : %s\n", gsmDiag.powerStatusText);
    Serial.printf("POWER WARNINGS      : %u\n", powerWarningCount);
    Serial.printf("SIM DETECTION       : %s\n", gsmDiag.simDetection);
    Serial.printf("SIM PIN STATUS      : %s\n", gsmDiag.simPinStatus);
    Serial.printf("SIM ICCID           : %s\n", gsmDiag.simIccid);
    Serial.printf("SMS CENTER          : %s\n", gsmDiag.smscText);
    Serial.printf("SIGNAL STRENGTH     : %s\n", gsmDiag.signalText);
    Serial.printf("NETWORK REGISTRATION: %s\n", gsmDiag.regStatusText);
    Serial.printf("OPERATOR            : %s\n", gsmDiag.operatorText);
    Serial.printf("CURRENT GSM BAND    : %s\n", gsmDiag.currentBand);
    Serial.printf("SUPPORTED GSM BANDS : %s\n", gsmDiag.supportedBands);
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
