/*
 * Start_Ciel_Medzicas — ALGE Timy2 wireless timing impulse box
 *
 * DEVICE_ID  — vypálené pri kompilácii, jedno číslo pre každú krabičku
 * Role (START/FINISH/INTER) — Node-RED ju pošle manuálne cez MQTT,
 *   uloží sa do flash a prežije reštart.
 *
 * MQTT témy:
 *   timing/{ID}/hello    ← ESP publikuje pri boote  {"id":1}
 *   timing/{ID}/event    ← ESP publikuje každý impulz  {"ch":"c0","bib":42,"time":"10:23:45,1234"}
 *   timing/{ID}/status   ← ESP publikuje každých 60 s  {"batt":87,"gps":1}
 *   timing/{ID}/config   ← Node-RED posiela manuálne  {"role":"START","bib":1,"ai":1}
 *
 * Flash (NVS) — pamätá sa po reštarte:
 *   role, bib (iba manuálne nastavené), ai (auto-increment flag)
 */

#include <Arduino.h>
#include <Preferences.h>
#include <SoftwareSerial.h>
#include <FastLED.h>
#include <NimBLEDevice.h>

// ═══════════════════════════════════════════════════════════════════════
//  !! ZMENIŤ PRE KAŽDÚ KRABIČKU !!
// ═══════════════════════════════════════════════════════════════════════
#define DEVICE_ID    1          // 1 = Štart A, 2 = Cieľ, 3 = Medzičas 1...

// ═══════════════════════════════════════════════════════════════════════
//  MQTT BROKER (rovnaký pre všetky krabičky)
// ═══════════════════════════════════════════════════════════════════════
#define MQTT_BROKER  "192.168.1.100"   // IP alebo hostname Node-RED servera
#define MQTT_PORT    1883
#define MQTT_USER    ""                // prázdne ak bez autentifikácie
#define MQTT_PASS    ""

// ═══════════════════════════════════════════════════════════════════════
//  PIN ASSIGNMENTS — FROZEN
// ═══════════════════════════════════════════════════════════════════════
static const uint8_t TIMY_RX_PIN  = 44;
static const uint8_t TIMY_TX_PIN  = 43;
static const uint8_t LTE_RX_PIN   = 18;
static const uint8_t LTE_TX_PIN   = 17;
static const uint8_t LTE_PWRKEY   = 4;
static const uint8_t LTE_DTR      = 5;
static const uint8_t GPS_RX_PIN   = 15;
static const uint8_t GPS_TX_PIN   = 16;
static const uint8_t GPS_PPS_PIN  = 14;
static const uint8_t LORA_RX_PIN  = 2;
static const uint8_t LORA_TX_PIN  = 1;
static const uint8_t LORA_M0_PIN  = 6;
static const uint8_t LORA_M1_PIN  = 7;
static const uint8_t LORA_AUX_PIN = 21;
static const uint8_t BATT_ADC_PIN = 10;
static const uint8_t CH_PINS[4]   = {11, 12, 13, 47};
static const uint8_t NEO_PIN      = 48;
static const uint8_t LED_PIN      = 38;

// ═══════════════════════════════════════════════════════════════════════
//  KONFIGURÁCIA
// ═══════════════════════════════════════════════════════════════════════
static const uint32_t TIMY_BAUD   = 9600;
static const uint32_t LTE_BAUD    = 115200;
static const uint32_t GPS_BAUD    = 9600;
static const uint32_t LORA_BAUD   = 9600;
static const uint32_t DEBOUNCE_MS = 50;
static const uint32_t BATT_MS     = 60000;    // status každých 60 s
static const uint32_t MQTT_RETRY  = 30000;    // pokus o reconnect každých 30 s

static const float R1_OHMS = 100000.0f;
static const float R2_OHMS = 220000.0f;
static const float V_DIV   = (R1_OHMS + R2_OHMS) / R2_OHMS;  // 1.4545

static const uint8_t NUM_CH    = 4;
static const uint8_t NEO_COUNT = 1;
static const char*   CH_ID[NUM_CH] = {"c0", "c1", "c2", "c3"};

// ═══════════════════════════════════════════════════════════════════════
//  FLASH — NVS cez Preferences
// ═══════════════════════════════════════════════════════════════════════
static Preferences prefs;

enum DeviceRole : uint8_t { ROLE_START = 0, ROLE_FINISH = 1, ROLE_INTER = 2 };
static DeviceRole        deviceRole    = ROLE_START;
static volatile uint16_t nextBibNum    = 1;
static volatile bool     autoIncrement = true;

static const char* roleName(DeviceRole r) {
    if (r == ROLE_START)  return "START";
    if (r == ROLE_FINISH) return "FINISH";
    return "INTER";
}

static void loadSettings() {
    prefs.begin("timing", true);                               // read-only
    deviceRole    = (DeviceRole)prefs.getUChar("role", ROLE_START);
    nextBibNum    = prefs.getUShort("bib",  1);
    autoIncrement = prefs.getBool("ai",     true);
    prefs.end();
    Serial.printf("[FLASH] role=%s bib=%u ai=%d\n",
                  roleName(deviceRole), (unsigned)nextBibNum, (int)autoIncrement);
}

static void saveSettings() {
    prefs.begin("timing", false);                              // read-write
    prefs.putUChar("role",  (uint8_t)deviceRole);
    prefs.putUShort("bib",  nextBibNum);
    prefs.putBool("ai",     autoIncrement);
    prefs.end();
}

// ═══════════════════════════════════════════════════════════════════════
//  BLE — Nordic UART Service
// ═══════════════════════════════════════════════════════════════════════
#define NUS_SERVICE_UUID  "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_UUID       "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_TX_UUID       "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_DEVICE_NAME   "SCM-Timing"

static NimBLECharacteristic* pTxChar      = nullptr;
static volatile bool          bleConnected = false;

static void bleNotify(const String& msg) {
    if (bleConnected && pTxChar) {
        pTxChar->setValue(msg.c_str());
        pTxChar->notify();
    }
}

class ServerCB : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer*) override {
        bleConnected = true;
        Serial.println("[BLE] connected");
        delay(100);
        bleNotify(String("MODE:") + roleName(deviceRole) + "\n");
        bleNotify("ACK:N:" + String(nextBibNum) + "\n");
    }
    void onDisconnect(NimBLEServer*) override {
        bleConnected = false;
        Serial.println("[BLE] disconnected");
        NimBLEDevice::startAdvertising();
    }
};

class RxCB : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pChar) override {
        std::string raw = pChar->getValue();
        if (raw.empty()) return;
        String cmd(raw.c_str());
        cmd.trim();
        Serial.printf("[BLE] rx: %s\n", cmd.c_str());

        if (cmd.startsWith("N:")) {
            if (deviceRole != ROLE_START) { bleNotify("ERR:NOT_START_MODE\n"); return; }
            uint16_t n = (uint16_t)cmd.substring(2).toInt();
            if (n < 1 || n > 9999) { bleNotify("ERR:INVALID_NUM\n"); return; }
            nextBibNum = n;
            saveSettings();
            bleNotify("ACK:N:" + String(n) + "\n");

        } else if (cmd == "N+") {
            if (deviceRole != ROLE_START) { bleNotify("ERR:NOT_START_MODE\n"); return; }
            nextBibNum = (nextBibNum >= 9999) ? 1 : nextBibNum + 1;
            bleNotify("ACK:N:" + String(nextBibNum) + "\n");

        } else if (cmd == "N-") {
            if (deviceRole != ROLE_START) { bleNotify("ERR:NOT_START_MODE\n"); return; }
            nextBibNum = (nextBibNum <= 1) ? 9999 : nextBibNum - 1;
            bleNotify("ACK:N:" + String(nextBibNum) + "\n");

        } else if (cmd.startsWith("AI:")) {
            if (deviceRole != ROLE_START) { bleNotify("ERR:NOT_START_MODE\n"); return; }
            autoIncrement = (cmd.charAt(3) == '1');
            saveSettings();
            bleNotify(String("ACK:AI:") + (autoIncrement ? "1" : "0") + "\n");

        } else if (cmd == "MODE?") {
            bleNotify(String("MODE:") + roleName(deviceRole) + "\n");

        } else if (cmd == "BATT?") {
            float v = (analogRead(BATT_ADC_PIN) / 4095.0f * 3.1f) * V_DIV;
            uint8_t p = (v >= 4.2f) ? 100 : (v <= 3.0f) ? 0
                        : (uint8_t)((v - 3.0f) / 1.2f * 100.0f);
            bleNotify("BATT:" + String(p) + "\n");

        } else if (cmd.startsWith("ROLE:")) {
            char r = cmd.charAt(5);
            if      (r == 'S') deviceRole = ROLE_START;
            else if (r == 'F') deviceRole = ROLE_FINISH;
            else if (r == 'I') deviceRole = ROLE_INTER;
            saveSettings();
            bleNotify(String("MODE:") + roleName(deviceRole) + "\n");
        }
    }
};

static void bleInit() {
    NimBLEDevice::init(BLE_DEVICE_NAME);
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);
    NimBLEServer* pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(new ServerCB());
    NimBLEService* pSvc = pServer->createService(NUS_SERVICE_UUID);
    pTxChar = pSvc->createCharacteristic(NUS_TX_UUID, NIMBLE_PROPERTY::NOTIFY);
    NimBLECharacteristic* pRx = pSvc->createCharacteristic(
        NUS_RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    pRx->setCallbacks(new RxCB());
    pSvc->start();
    NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
    pAdv->addServiceUUID(NUS_SERVICE_UUID);
    pAdv->setName(BLE_DEVICE_NAME);
    pAdv->start();
    Serial.println("[BLE] advertising");
}

// ═══════════════════════════════════════════════════════════════════════
//  STAV KANÁLOV
// ═══════════════════════════════════════════════════════════════════════
static volatile bool     chFired[NUM_CH]        = {};
static volatile uint32_t chTs_us[NUM_CH]        = {};
static uint32_t          chLastDebounce[NUM_CH] = {};

// ═══════════════════════════════════════════════════════════════════════
//  GPS / PPS
// ═══════════════════════════════════════════════════════════════════════
static volatile uint32_t ppsTs_us  = 0;
static volatile bool     ppsFlag   = false;
static uint8_t pendH = 0, pendM = 0, pendS = 0;
static bool    pendValid = false;
static uint8_t gpsH = 0, gpsM = 0, gpsS = 0;
static bool    gpsValid = false;

// ═══════════════════════════════════════════════════════════════════════
//  PERIFÉRIE
// ═══════════════════════════════════════════════════════════════════════
static HardwareSerial TimySerial(0);
static SoftwareSerial LoraSerial(LORA_RX_PIN, LORA_TX_PIN);
static CRGB           leds[NEO_COUNT];
static String         nmeaBuf;

// ═══════════════════════════════════════════════════════════════════════
//  ISR
// ═══════════════════════════════════════════════════════════════════════
void IRAM_ATTR isrCh0() { chTs_us[0] = micros(); chFired[0] = true; }
void IRAM_ATTR isrCh1() { chTs_us[1] = micros(); chFired[1] = true; }
void IRAM_ATTR isrCh2() { chTs_us[2] = micros(); chFired[2] = true; }
void IRAM_ATTR isrCh3() { chTs_us[3] = micros(); chFired[3] = true; }
void IRAM_ATTR isrPps() { ppsTs_us   = micros(); ppsFlag    = true;  }

// ═══════════════════════════════════════════════════════════════════════
//  VÝPOČET ČASU — spoločný základ pre Timy2 frame aj MQTT payload
// ═══════════════════════════════════════════════════════════════════════
struct TimeResult { uint8_t h, m, s; uint16_t frac; bool gpsSync; };

static TimeResult computeTime(uint32_t ts_us) {
    TimeResult r = {};
    if (gpsValid && ppsTs_us != 0) {
        uint32_t delta = (ts_us >= ppsTs_us)
            ? ts_us - ppsTs_us
            : (0xFFFFFFFFUL - ppsTs_us) + ts_us + 1;
        r.frac = (uint16_t)((delta % 1000000UL) / 100UL);
        uint32_t addS = delta / 1000000UL;
        uint32_t ss = (uint32_t)gpsS + addS;
        uint32_t mm = (uint32_t)gpsM + ss / 60; ss %= 60;
        uint32_t hh = (uint32_t)gpsH + mm / 60; mm %= 60; hh %= 24;
        r.h = hh; r.m = mm; r.s = ss; r.gpsSync = true;
    } else {
        uint32_t ms = millis();
        r.h    = (ms / 3600000UL) % 24;
        r.m    = (ms % 3600000UL) / 60000UL;
        r.s    = (ms % 60000UL) / 1000UL;
        r.frac = (ms % 1000UL) * 10UL;
        r.gpsSync = false;
    }
    return r;
}

// ═══════════════════════════════════════════════════════════════════════
//  TIMY2 RS232 FRAME
//  " 0042 c0 10:23:45,1234 00\r"
// ═══════════════════════════════════════════════════════════════════════
static uint8_t buildTimyFrame(uint8_t idx, const TimeResult& tr, uint16_t bib,
                               char* out, uint8_t bufLen) {
    return (uint8_t)snprintf(out, bufLen,
        "%c %04u %s %02u:%02u:%02u,%04u 00\r",
        tr.gpsSync ? ' ' : '?',
        (unsigned)bib, CH_ID[idx],
        tr.h, tr.m, tr.s, (unsigned)tr.frac);
}

// ═══════════════════════════════════════════════════════════════════════
//  LORA
// ═══════════════════════════════════════════════════════════════════════
static void loraWaitReady(uint32_t tMs = 500) {
    uint32_t t = millis();
    while (!digitalRead(LORA_AUX_PIN) && (millis() - t) < tMs) delay(1);
    delay(2);
}
static void loraSend(const char* data, uint8_t len) {
    loraWaitReady();
    LoraSerial.write((const uint8_t*)data, len);
}
static void loraInit() {
    pinMode(LORA_M0_PIN, OUTPUT); pinMode(LORA_M1_PIN, OUTPUT);
    pinMode(LORA_AUX_PIN, INPUT);
    digitalWrite(LORA_M0_PIN, LOW); digitalWrite(LORA_M1_PIN, LOW);
    LoraSerial.begin(LORA_BAUD);
    loraWaitReady(2000);
    Serial.println("[LoRa] ready");
}

// ═══════════════════════════════════════════════════════════════════════
//  GPS — NMEA parsing
// ═══════════════════════════════════════════════════════════════════════
static void parseRMC(const String& s) {
    int c1 = s.indexOf(','), c2 = s.indexOf(',', c1+1), c3 = s.indexOf(',', c2+1);
    if (c1 < 0 || c2 < 0 || c3 < 0) return;
    if (s.substring(c2+1, c3) != "A") { pendValid = false; return; }
    String t = s.substring(c1+1, c2);
    if (t.length() < 6) return;
    pendH = (uint8_t)t.substring(0,2).toInt();
    pendM = (uint8_t)t.substring(2,4).toInt();
    pendS = (uint8_t)t.substring(4,6).toInt();
    pendValid = true;
}
static void processGPS() {
    while (Serial2.available()) {
        char c = (char)Serial2.read();
        if (c == '\n') {
            if (nmeaBuf.startsWith("$GPRMC") || nmeaBuf.startsWith("$GNRMC"))
                parseRMC(nmeaBuf);
            nmeaBuf = "";
        } else if (c != '\r') {
            if (nmeaBuf.length() < 100) nmeaBuf += c;
        }
    }
}

// ═══════════════════════════════════════════════════════════════════════
//  BATÉRIA
// ═══════════════════════════════════════════════════════════════════════
static float readBattV() {
    analogSetAttenuation(ADC_11db);
    return (analogRead(BATT_ADC_PIN) / 4095.0f * 3.1f) * V_DIV;
}
static uint8_t battPct(float v) {
    if (v >= 4.2f) return 100;
    if (v <= 3.0f) return   0;
    return (uint8_t)((v - 3.0f) / 1.2f * 100.0f);
}
static void neoUpdate(uint8_t pct) {
    static uint32_t lb = 0; static bool bo = false;
    if (pct < 10) {
        if (millis() - lb > 500) { bo = !bo; lb = millis(); }
        leds[0] = bo ? CHSV(0, 255, 200) : CRGB::Black;
    } else {
        leds[0] = CHSV((uint8_t)map(pct, 10, 100, 0, 96), 255, 200);
    }
    FastLED.show();
}

// ═══════════════════════════════════════════════════════════════════════
//  LTE / MQTT — A7670E AT príkazy
// ═══════════════════════════════════════════════════════════════════════
enum MqttState : uint8_t { MQTT_IDLE, MQTT_CONNECTED };
static MqttState mqttState = MQTT_IDLE;

// URC príjem stav
enum RxState : uint8_t { RX_IDLE, RX_PAYLOAD };
static RxState rxState  = RX_IDLE;
static String  lteLineBuf;

static bool atCmd(const char* cmd, const char* expect, uint16_t tMs) {
    Serial1.println(cmd);
    uint32_t t = millis(); String r;
    while (millis() - t < tMs) {
        while (Serial1.available()) { r += (char)Serial1.read(); }
        if (r.indexOf(expect) >= 0) return true;
    }
    Serial.printf("[AT] TIMEOUT '%s'\n", cmd);
    return false;
}

static void parseConfig(const String& json);   // forward declaration

static void mqttProcess() {
    while (Serial1.available()) {
        char c = (char)Serial1.read();
        if (c == '\n') {
            String line = lteLineBuf; lteLineBuf = ""; line.trim();
            if (line.length() == 0) continue;

            if (rxState == RX_PAYLOAD) {
                parseConfig(line);   // json payload riadok
                rxState = RX_IDLE;
            } else if (line.startsWith("+CMQTTRXPAYLOAD:")) {
                rxState = RX_PAYLOAD;
            } else if (line.startsWith("+CMQTTNOCONN") ||
                       line.startsWith("+CMQTTDISCONN")) {
                mqttState = MQTT_IDLE;
                Serial.println("[MQTT] disconnected");
            }
        } else if (c != '\r') {
            lteLineBuf += c;
        }
    }
}

static bool mqttPublish(const char* topic, const char* payload) {
    if (mqttState != MQTT_CONNECTED) return false;
    char cmd[80];
    snprintf(cmd, sizeof(cmd), "AT+CMQTTPUB=0,1,30,0,%u", strlen(payload));
    Serial1.println(cmd);
    // čakaj na ">"
    uint32_t t = millis(); String r;
    while (millis() - t < 2000) {
        while (Serial1.available()) r += (char)Serial1.read();
        if (r.indexOf('>') >= 0) break;
    }
    if (r.indexOf('>') < 0) return false;
    Serial1.print(payload);
    return true;
}

static bool mqttConnect() {
    // APN a sieť
    if (!atCmd("AT",                               "OK",  3000)) return false;
    if (!atCmd("AT+CREG?",                         "0,1", 5000) &&
        !atCmd("AT+CREG?",                         "0,5", 5000)) return false;
    if (!atCmd("AT+CGDCONT=1,\"IP\",\"internet\"", "OK",  3000)) return false;
    if (!atCmd("AT+NETOPEN",                        "OK",  8000)) return false;

    // MQTT stack
    if (!atCmd("AT+CMQTTSTART",                    "+CMQTTSTART: 0", 5000)) return false;

    char clientId[20];
    snprintf(clientId, sizeof(clientId), "SCM-%u", (unsigned)DEVICE_ID);
    char acq[60];
    snprintf(acq, sizeof(acq), "AT+CMQTTACCQ=0,\"%s\"", clientId);
    if (!atCmd(acq, "OK", 3000)) return false;

    char conn[120];
    if (strlen(MQTT_USER) > 0)
        snprintf(conn, sizeof(conn),
            "AT+CMQTTCONNECT=0,\"tcp://%s:%u\",60,1,\"%s\",\"%s\"",
            MQTT_BROKER, MQTT_PORT, MQTT_USER, MQTT_PASS);
    else
        snprintf(conn, sizeof(conn),
            "AT+CMQTTCONNECT=0,\"tcp://%s:%u\",60,1",
            MQTT_BROKER, MQTT_PORT);
    if (!atCmd(conn, "+CMQTTCONNECT: 0,0", 10000)) return false;

    // Prihlásiť sa na config tému
    char subTopic[40];
    snprintf(subTopic, sizeof(subTopic), "timing/%u/config", (unsigned)DEVICE_ID);
    char subCmd[60];
    snprintf(subCmd, sizeof(subCmd), "AT+CMQTTSUBTOPIC=0,%u,1", strlen(subTopic));
    Serial1.println(subCmd); delay(100);
    Serial1.println(subTopic); delay(100);
    if (!atCmd("AT+CMQTTSUBSCRIBE=0", "+CMQTTSUBSCRIBE: 0,0", 5000)) return false;

    mqttState = MQTT_CONNECTED;
    Serial.println("[MQTT] connected");

    // Hello
    char hello[32];
    snprintf(hello, sizeof(hello), "{\"id\":%u}", (unsigned)DEVICE_ID);
    char hTopic[32];
    snprintf(hTopic, sizeof(hTopic), "timing/%u/hello", (unsigned)DEVICE_ID);
    mqttPublish(hTopic, hello);
    return true;
}

// ═══════════════════════════════════════════════════════════════════════
//  CONFIG z Node-RED — {"role":"START","bib":1,"ai":1}
//  Uloží do flash, aktualizuje BLE
// ═══════════════════════════════════════════════════════════════════════
static void parseConfig(const String& json) {
    bool changed = false;

    int ri = json.indexOf("\"role\":\"");
    if (ri >= 0) {
        String rv = json.substring(ri + 8, ri + 14);
        DeviceRole nr = deviceRole;
        if      (rv.startsWith("START"))  nr = ROLE_START;
        else if (rv.startsWith("FINISH")) nr = ROLE_FINISH;
        else if (rv.startsWith("INTER"))  nr = ROLE_INTER;
        if (nr != deviceRole) { deviceRole = nr; changed = true; }
    }

    int bi = json.indexOf("\"bib\":");
    if (bi >= 0) {
        uint16_t n = (uint16_t)json.substring(bi + 6).toInt();
        if (n >= 1 && n <= 9999) { nextBibNum = n; changed = true; }
    }

    int ai = json.indexOf("\"ai\":");
    if (ai >= 0) {
        bool na = (json.charAt(ai + 5) == '1' ||
                   json.substring(ai + 5, ai + 9) == "true");
        if (na != (bool)autoIncrement) { autoIncrement = na; changed = true; }
    }

    if (changed) {
        saveSettings();
        bleNotify(String("MODE:") + roleName(deviceRole) + "\n");
        bleNotify("ACK:N:" + String(nextBibNum) + "\n");
        Serial.printf("[CONFIG] role=%s bib=%u ai=%d\n",
                      roleName(deviceRole), (unsigned)nextBibNum, (int)autoIncrement);
    }
}

// ═══════════════════════════════════════════════════════════════════════
//  LTE power on
// ═══════════════════════════════════════════════════════════════════════
static void ltePowerOn() {
    pinMode(LTE_PWRKEY, OUTPUT); pinMode(LTE_DTR, OUTPUT);
    digitalWrite(LTE_DTR, LOW);
    digitalWrite(LTE_PWRKEY, LOW); delay(1200);
    digitalWrite(LTE_PWRKEY, HIGH); delay(3000);
}

// ═══════════════════════════════════════════════════════════════════════
//  OBSLUHA IMPULZU
// ═══════════════════════════════════════════════════════════════════════
static void handleChannel(uint8_t idx) {
    noInterrupts();
    uint32_t ts  = chTs_us[idx];
    chFired[idx] = false;
    interrupts();

    uint32_t now = millis();
    if (now - chLastDebounce[idx] < DEBOUNCE_MS) return;
    chLastDebounce[idx] = now;

    uint16_t    bib = nextBibNum;
    TimeResult  tr  = computeTime(ts);

    // ── Timy2 RS232 ──────────────────────────────────────────────────
    char    frame[42];
    uint8_t flen = buildTimyFrame(idx, tr, bib, frame, sizeof(frame));
    TimySerial.write((const uint8_t*)frame, flen);

    // ── LoRa ─────────────────────────────────────────────────────────
    loraSend(frame, flen);

    // ── MQTT — minimálny payload ──────────────────────────────────────
    // {"ch":"c0","bib":42,"time":"10:23:45,1234"}
    if (mqttState == MQTT_CONNECTED) {
        char payload[64], topic[32];
        snprintf(payload, sizeof(payload),
            "{\"ch\":\"%s\",\"bib\":%u,\"time\":\"%02u:%02u:%02u,%04u\"}",
            CH_ID[idx], (unsigned)bib,
            tr.h, tr.m, tr.s, (unsigned)tr.frac);
        snprintf(topic, sizeof(topic), "timing/%u/event", (unsigned)DEVICE_ID);
        mqttPublish(topic, payload);
    }

    // ── BLE notify ───────────────────────────────────────────────────
    if (bleConnected) {
        char evt[48];
        snprintf(evt, sizeof(evt), "EVT:%s:%02u:%02u:%02u,%04u:%04u\n",
                 CH_ID[idx], tr.h, tr.m, tr.s, (unsigned)tr.frac, (unsigned)bib);
        bleNotify(String(evt));
    }

    Serial.printf("[CH%u] bib=%u %02u:%02u:%02u,%04u%s\n",
                  idx, (unsigned)bib, tr.h, tr.m, tr.s, (unsigned)tr.frac,
                  tr.gpsSync ? "" : " [no GPS]");

    // ── Auto-inkrement — len C0, len v START režime ───────────────────
    if (idx == 0 && autoIncrement && deviceRole == ROLE_START) {
        nextBibNum = (nextBibNum >= 9999) ? 1 : nextBibNum + 1;
        if (bleConnected) bleNotify("ACK:N:" + String(nextBibNum) + "\n");
    }
}

// ═══════════════════════════════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════════════════════════════
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.printf("\n=== SCM-Timing  device=%u ===\n", (unsigned)DEVICE_ID);

    loadSettings();   // ← načítaj rolu + bib z flash

    TimySerial.begin(TIMY_BAUD, SERIAL_8N1, TIMY_RX_PIN, TIMY_TX_PIN);
    Serial1.begin(LTE_BAUD,     SERIAL_8N1, LTE_RX_PIN,  LTE_TX_PIN);
    Serial2.begin(GPS_BAUD,     SERIAL_8N1, GPS_RX_PIN,  GPS_TX_PIN);

    FastLED.addLeds<WS2812B, NEO_PIN, GRB>(leds, NEO_COUNT);
    FastLED.setBrightness(80);
    pinMode(LED_PIN, OUTPUT); pinMode(BATT_ADC_PIN, INPUT);

    typedef void (*ISRFn)();
    ISRFn chISRs[NUM_CH] = {isrCh0, isrCh1, isrCh2, isrCh3};
    for (uint8_t i = 0; i < NUM_CH; i++) {
        pinMode(CH_PINS[i], INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(CH_PINS[i]), chISRs[i], FALLING);
    }
    pinMode(GPS_PPS_PIN, INPUT);
    attachInterrupt(digitalPinToInterrupt(GPS_PPS_PIN), isrPps, RISING);

    loraInit();
    bleInit();

    Serial.println("[LTE] powering on...");
    ltePowerOn();
    if (mqttConnect())
        Serial.println("[MQTT] OK");
    else
        Serial.println("[MQTT] failed — retry in 30 s");

    leds[0] = CHSV(20, 255, 200);   // oranžová = čaká na GPS
    FastLED.show();
}

// ═══════════════════════════════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════════════════════════════
static uint32_t lastBattMs  = 0;
static uint32_t lastMqttMs  = 0;

void loop() {
    processGPS();

    if (ppsFlag) {
        ppsFlag = false;
        if (pendValid) {
            gpsH = pendH; gpsM = pendM; gpsS = pendS;
            gpsValid = true; pendValid = false;
            digitalWrite(LED_PIN, !digitalRead(LED_PIN));
        }
    }

    for (uint8_t i = 0; i < NUM_CH; i++)
        if (chFired[i]) handleChannel(i);

    // MQTT príjem (URC) + reconnect
    if (mqttState == MQTT_CONNECTED) {
        mqttProcess();
    } else if (millis() - lastMqttMs > MQTT_RETRY) {
        lastMqttMs = millis();
        Serial.println("[MQTT] reconnecting...");
        mqttConnect();
    }

    // Batéria + status každých 60 s
    if (millis() - lastBattMs > BATT_MS) {
        lastBattMs = millis();
        float v   = readBattV();
        uint8_t p = battPct(v);
        neoUpdate(p);
        Serial.printf("[BATT] %.2fV %u%%  GPS:%d\n", v, (unsigned)p, (int)gpsValid);

        if (mqttState == MQTT_CONNECTED) {
            char status[40], sTopic[32];
            snprintf(status, sizeof(status), "{\"batt\":%u,\"gps\":%d}",
                     (unsigned)p, (int)gpsValid);
            snprintf(sTopic, sizeof(sTopic), "timing/%u/status", (unsigned)DEVICE_ID);
            mqttPublish(sTopic, status);
        }
        if (bleConnected) bleNotify("BATT:" + String(p) + "\n");
    }
}
