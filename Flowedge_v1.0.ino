#include <Arduino.h>
#include <Wire.h>
#include <RTClib.h>
#include <SD_MMC.h>
#include <Preferences.h>

#include "modbus_rs485.h"
#include "sensor_ldm51.h"
#include "logger_config.h"

// ========================
// Firmware Version
// ========================
#define FW_VERSION "Flowedge v1.0"

// =======================
// 핀 설정
// =======================
#define RS485_DE_RE_PIN 23
#define RS485_TX_PIN    26
#define RS485_RX_PIN    25

#define I2C_SDA_PIN     21
#define I2C_SCL_PIN     22

#define SD_D0_PIN       2
#define SD_CLK_PIN      14
#define SD_CMD_PIN      15
#define SD_EN_PIN       4   // 항상 ON

// 측정 주기: 1초
const uint32_t MEAS_INTERVAL_MS = 1000;

// =======================
// 전역 객체
// =======================
HardwareSerial& RS485_SERIAL = Serial2;

// Modbus / Sensor
ModbusRS485 modbus(RS485_SERIAL, RS485_DE_RE_PIN, 9600, 200);
LDM51Sensor sensor(modbus, 1); // Slave ID = 1

// Logger 설정
LoggerConfig gConfig = defaultLoggerConfig();

// RTC / SD
RTC_DS3231 rtc;
bool rtcOk = false;

bool sdOk = false;
bool sdMounted = false;
String gLogFilePath; // "/SITE1_2025-11-26.csv"

// 측정 누적용 변수들
double sumFlow = 0.0;
double sumVel  = 0.0;
double sumWL   = 0.0;
double sumTemp = 0.0;
double sumSig  = 0.0;
double sumVsup = 0.0;

uint16_t orAlarms = 0;
uint32_t sampleCount = 0;

// RTC 마지막 설정시간 저장용 NVS
Preferences rtcPrefs;

// 로깅 ON/OFF
bool gLoggingEnabled = true;

// Modbus RAW 디버그 플래그 (modbus_rs485.cpp에서 extern 사용)
bool gModbusDebug = false;

// =======================
// 함수 선언
// =======================
void handleSerialCommand();
void initRTC();
void initSD();
String buildLogFilePath();
void ensureLogFileHeader();
void writeCsvLine(const String& line);
String makeTimestampString();
void logAveragedValues();

bool saveRTCLastSet(DateTime dt);
bool loadRTCLastSet(DateTime &dt);

void printHelp();
void printStatus();
void printRawRegisters();
void printSdStat();
void listSdFiles(const char* path);

// =======================
// RTC NVS 저장/로드
// =======================
bool saveRTCLastSet(DateTime dt) {
    if (!rtcPrefs.begin("rtctime", false)) return false;
    rtcPrefs.putUInt("year",  dt.year());
    rtcPrefs.putUInt("month", dt.month());
    rtcPrefs.putUInt("day",   dt.day());
    rtcPrefs.putUInt("hour",  dt.hour());
    rtcPrefs.putUInt("min",   dt.minute());
    rtcPrefs.putUInt("sec",   dt.second());
    rtcPrefs.end();
    return true;
}

bool loadRTCLastSet(DateTime &dt) {
    if (!rtcPrefs.begin("rtctime", true)) return false;
    if (!rtcPrefs.isKey("year")) {
        rtcPrefs.end();
        return false;
    }

    uint16_t year  = rtcPrefs.getUInt("year");
    uint8_t  month = rtcPrefs.getUInt("month");
    uint8_t  day   = rtcPrefs.getUInt("day");
    uint8_t  hour  = rtcPrefs.getUInt("hour");
    uint8_t  min   = rtcPrefs.getUInt("min");
    uint8_t  sec   = rtcPrefs.getUInt("sec");
    rtcPrefs.end();

    dt = DateTime(year, month, day, hour, min, sec);
    return true;
}

// =======================
// setup
// =======================
void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println();
    Serial.println("===== Flowedge v1.0 (Commander) =====");

    // 1) 설정 로드 (NVS)
    LoggerConfig loaded = gConfig;
    if (loadLoggerConfig(loaded)) {
        gConfig = loaded;
        Serial.println("[CFG] Loaded from NVS");
    } else {
        Serial.println("[CFG] Using default config");
    }

    // 2) RS485 UART 핀 설정 + 시작
    RS485_SERIAL.begin(9600, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
    modbus.begin(); // DE/RE 핀 초기화

    // 3) RTC 시작
    initRTC();

    // 4) SD_MMC 시작 (항상 전원 ON)
    pinMode(SD_EN_PIN, OUTPUT);
    digitalWrite(SD_EN_PIN, HIGH);

    SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN);
    initSD();

    Serial.print("Site: ");
    Serial.println(gConfig.siteName);
    Serial.print("Log interval : ");
    Serial.print(gConfig.logIntervalSec);
    Serial.println(" sec");
    Serial.print("Measure interval : ");
    Serial.print(MEAS_INTERVAL_MS / 1000);
    Serial.println(" sec");

    printHelp();
}

// =======================
// loop
// =======================
void loop() {
    handleSerialCommand();

    unsigned long now = millis();
    uint32_t intervalMs = gConfig.logIntervalSec * 1000UL;

    // 1) 1초마다 센서 측정 후 누적
    static unsigned long lastMeasMs = 0;
    static unsigned long lastLogMs  = 0;

    if (now - lastMeasMs >= MEAS_INTERVAL_MS) {
        lastMeasMs = now;

        SensorMeasurements m;
        SensorStatus s;

        bool okMeas = sensor.readMeasurements(m);
        bool okStat = sensor.readStatus(s);

        if (okMeas) {
            sumFlow += m.flow;
            sumVel  += m.velocity;
            sumWL   += m.waterLevel;
            sumTemp += m.temperature;
            sumSig  += m.signalStrength;
        }

        if (okStat) {
            sumVsup += (double)s.supplyVoltage;
            orAlarms |= s.alarms;
        }

        if (okMeas || okStat) {
            sampleCount++;
        }
    }

    // 2) 저장 주기마다 평균값 로그/CSV 저장
    if (gLoggingEnabled && (now - lastLogMs >= intervalMs)) {
        lastLogMs = now;
        logAveragedValues();
    }
}

// =======================
// RTC 초기화
// =======================
void initRTC() {
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

    if (!rtc.begin()) {
        Serial.println("[RTC] DS3231 not found");
        rtcOk = false;
        return;
    }

    if (rtc.lostPower()) {
        Serial.println("[RTC] Lost power. Restoring from NVS...");
        DateTime saved;
        if (loadRTCLastSet(saved)) {
            rtc.adjust(saved);
            Serial.println("[RTC] Restored time from NVS");
        } else {
            Serial.println("[RTC] No stored time. RTC not set.");
        }
    }

    rtcOk = true;
    Serial.println("[RTC] OK");
}

// =======================
// SD_MMC 초기화
// =======================
void initSD() {
    if (!SD_MMC.begin("/sdcard", true)) {  // 1-bit 모드
        Serial.println("[SD] init failed");
        sdOk = false;
        sdMounted = false;
        return;
    }
    sdOk = true;
    sdMounted = true;
    Serial.println("[SD] OK");

    gLogFilePath = buildLogFilePath();
    Serial.print("[SD] Log file: ");
    Serial.println(gLogFilePath);

    ensureLogFileHeader();
}

// 파일명 생성: "/SITE1_2025-11-26.csv"
String buildLogFilePath() {
    // siteName 정리 (영문/숫자/언더스코어만)
    String raw = String(gConfig.siteName);
    raw.trim();
    if (raw.length() == 0) raw = "SITE";

    String siteId;
    siteId.reserve(16);
    for (uint16_t i = 0; i < raw.length(); ++i) {
        char c = raw[i];
        if ((c >= '0' && c <= '9') ||
            (c >= 'A' && c <= 'Z') ||
            (c >= 'a' && c <= 'z')) {
            siteId += c;
        } else if (c == ' ' || c == '-' || c == '_') {
            siteId += '_';
        }
        if (siteId.length() >= 12) break;
    }
    if (siteId.length() == 0) siteId = "SITE";

    char dateBuf[11] = "0000-00-00";
    if (rtcOk) {
        DateTime now = rtc.now();
        snprintf(dateBuf, sizeof(dateBuf),
                 "%04d-%02d-%02d",
                 now.year(), now.month(), now.day());
    }

    String path = "/";
    path += siteId;
    path += "_";
    path += dateBuf;
    path += ".csv";
    return path;
}

// 헤더 없으면 추가
void ensureLogFileHeader() {
    if (!sdOk || !sdMounted) return;
    if (gLogFilePath.length() == 0) return;

    if (!SD_MMC.exists(gLogFilePath)) {
        File f = SD_MMC.open(gLogFilePath, FILE_WRITE);
        if (!f) {
            Serial.println("[SD] Failed to create log file");
            return;
        }
        f.println("지점명,시각,수심(m),유속(m/s),유량(m^3/s),수온(°C),알람,전압(raw),신호강도(raw)");
        f.close();
        Serial.println("[SD] Created log file with header");
    }
}

// CSV 한 줄 쓰기
void writeCsvLine(const String& line) {
    if (!sdOk || !sdMounted) return;
    if (gLogFilePath.length() == 0) return;

    File f = SD_MMC.open(gLogFilePath, FILE_APPEND);
    if (!f) {
        Serial.println("[SD] Failed to open log file for append");
        return;
    }
    f.println(line);
    f.close();
}

// 타임스탬프 문자열
String makeTimestampString() {
    if (!rtcOk) return "0000-00-00 00:00:00";

    DateTime now = rtc.now();
    char buf[20];
    snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
             now.year(), now.month(), now.day(),
             now.hour(), now.minute(), now.second());
    return String(buf);
}

// 평균값 로그 + CSV 저장
void logAveragedValues() {
    if (sampleCount == 0) {
        Serial.println("[LOG] No samples in this interval");
        return;
    }

    double avgFlow = sumFlow / sampleCount;
    double avgVel  = sumVel  / sampleCount;
    double avgWL   = sumWL   / sampleCount;
    double avgTemp = sumTemp / sampleCount;
    double avgSig  = sumSig  / sampleCount;
    double avgVsup = sumVsup / sampleCount;

    String ts = makeTimestampString();

    Serial.println("===== LOG (Averaged) =====");
    Serial.print("Samples : "); Serial.println(sampleCount);
    Serial.print("Time    : "); Serial.println(ts);
    Serial.print("Flow    : "); Serial.print(avgFlow, 6); Serial.println(" m^3/s");
    Serial.print("Vel     : "); Serial.print(avgVel, 3);  Serial.println(" m/s");
    Serial.print("WL      : "); Serial.print(avgWL, 3);   Serial.println(" m");
    Serial.print("Temp    : "); Serial.print(avgTemp, 2); Serial.println(" C");
    Serial.print("Sig     : "); Serial.print(avgSig, 2);  Serial.println(" raw");
    Serial.print("Vsup    : "); Serial.print(avgVsup, 0); Serial.println(" raw");
    Serial.print("Alarms  : 0x"); Serial.println(orAlarms, HEX);
    Serial.print("File    : "); Serial.println(gLogFilePath);

    // CSV 한 줄
    String line;
    line.reserve(160);
    line += gConfig.siteName; line += ",";
    line += ts;               line += ",";
    line += String(avgWL,   3); line += ",";
    line += String(avgVel,  3); line += ",";
    line += String(avgFlow, 6); line += ",";
    line += String(avgTemp, 2); line += ",";
    line += "0x"; line += String(orAlarms, HEX); line += ",";
    line += String(avgVsup, 0); line += ",";
    line += String(avgSig,  2);

    writeCsvLine(line);

    // 초기화
    sumFlow = sumVel = sumWL = sumTemp = sumSig = sumVsup = 0.0;
    orAlarms = 0;
    sampleCount = 0;
}

// =======================
// HELP 출력
// =======================
void printHelp() {
    Serial.println();
    Serial.println("=== Flowedge v1.0 Commander Help ===");
    Serial.println("기본:");
    Serial.println("  HELP              - 명령어 목록");
    Serial.println("  VERSION           - 펌웨어 버전");
    Serial.println("  STATUS            - 현재 측정값 표시");
    Serial.println("  RAW               - 센서 RAW 레지스터 덤프");
    Serial.println("  PING              - 센서 통신 확인(0x0042)");
    Serial.println();
    Serial.println("설정:");
    Serial.println("  SET PERIOD n      - 로그 저장 주기 n초 (5~3600)");
    Serial.println("  SET SITENAME xxx  - 지점명 설정");
    Serial.println("  GET SITENAME      - 지점명 조회");
    Serial.println("  TIME              - 현재 RTC 시각 표시");
    Serial.println("  SET TIME yyyy-mm-dd HH:MM[:SS]");
    Serial.println("  SAVECFG           - 설정 NVS 저장");
    Serial.println("  LOADCFG           - NVS 설정 불러오기");
    Serial.println("  RSTCFG            - 설정 기본값으로 초기화");
    Serial.println();
    Serial.println("센서:");
    Serial.println("  READ              - 센서 측정 1회 읽기");
    Serial.println("  READ REG addr cnt - 레지스터 블록 읽기");
    Serial.println("  WRITE REG a v     - 레지스터 1개 쓰기");
    Serial.println("  WRITE MULTI ...   - (v1.0: 미구현 안내만)");
    Serial.println();
    Serial.println("SD / 로깅:");
    Serial.println("  SD STAT           - SD 카드 상태");
    Serial.println("  SD FILE           - 현재 로그 파일");
    Serial.println("  SD LIST           - 루트 파일 목록");
    Serial.println("  SD DELETE name    - 파일 삭제");
    Serial.println("  LOG START/STOP    - 로그 활성/비활성");
    Serial.println("  LOG ONCE          - 즉시 1회 로그");
    Serial.println();
    Serial.println("디버그:");
    Serial.println("  DBG ON/OFF        - Modbus 디버그 출력");
    Serial.println("  CFG               - 요약 설정 보기");
    Serial.println();
}

// =======================
// STATUS 출력
// =======================
void printStatus() {
    SensorMeasurements m;
    SensorStatus s;

    bool okMeas = sensor.readMeasurements(m);
    bool okStat = sensor.readStatus(s);

    Serial.println("=== STATUS ===");
    if (okMeas) {
        Serial.print("WaterLevel : "); Serial.print(m.waterLevel, 3); Serial.println(" m");
        Serial.print("Velocity   : "); Serial.print(m.velocity, 3);    Serial.println(" m/s");
        Serial.print("Flow       : "); Serial.print(m.flow, 6);        Serial.println(" m^3/s");
        Serial.print("Temp       : "); Serial.print(m.temperature, 2); Serial.println(" C");
        Serial.print("Signal     : "); Serial.print(m.signalStrength); Serial.println(" raw");
    } else {
        Serial.println("Measurement read FAILED");
    }

    if (okStat) {
        Serial.print("Alarms     : 0x"); Serial.println(s.alarms, HEX);
        Serial.print("Vsup(raw)  : ");   Serial.println(s.supplyVoltage);
    } else {
        Serial.println("Status read FAILED");
    }
}

// =======================
// RAW 레지스터 덤프
// =======================
void printRawRegisters() {
    uint8_t resp[128];
    uint16_t respLen = 0;

    Serial.println("=== RAW REG 0x0000 ~ (len=0x0E) ===");
    if (modbus.readRegisters(1, 0x0000, 0x000E, resp, respLen)) {
        Serial.print("RespLen=");
        Serial.println(respLen);
        for (uint16_t i = 0; i < respLen; i++) {
            if (i % 16 == 0) Serial.println();
            if (resp[i] < 0x10) Serial.print('0');
            Serial.print(resp[i], HEX);
            Serial.print(' ');
        }
        Serial.println();
    } else {
        Serial.println("readRegisters(0x0000) FAILED");
    }

    respLen = 0;
    Serial.println("=== RAW REG 0x0042 (Alarm) ===");
    if (modbus.readRegisters(1, 0x0042, 1, resp, respLen)) {
        for (uint16_t i = 0; i < respLen; i++) {
            if (resp[i] < 0x10) Serial.print('0');
            Serial.print(resp[i], HEX);
            Serial.print(' ');
        }
        Serial.println();
    } else {
        Serial.println("readRegisters(0x0042) FAILED");
    }
}

// =======================
// SD 상태 출력
// =======================
void printSdStat() {
    Serial.println("=== SD STAT ===");
    if (!sdOk || !sdMounted) {
        Serial.println("SD: NOT INITIALIZED");
        return;
    }
    uint8_t cardType = SD_MMC.cardType();
    Serial.print("Card type: ");
    if (cardType == CARD_NONE) Serial.println("No card");
    else if (cardType == CARD_MMC) Serial.println("MMC");
    else if (cardType == CARD_SD) Serial.println("SDSC");
    else if (cardType == CARD_SDHC) Serial.println("SDHC/SDXC");
    else Serial.println("Unknown");

    uint64_t size = SD_MMC.totalBytes();
    uint64_t used = SD_MMC.usedBytes();
    Serial.print("Size : "); Serial.print(size / (1024 * 1024)); Serial.println(" MB");
    Serial.print("Used : "); Serial.print(used / (1024 * 1024)); Serial.println(" MB");
    Serial.print("File : "); Serial.println(gLogFilePath);
}

// SD 파일 리스트
void listSdFiles(const char* path) {
    if (!sdOk || !sdMounted) {
        Serial.println("SD not ready");
        return;
    }
    File root = SD_MMC.open(path);
    if (!root) {
        Serial.println("Failed to open root");
        return;
    }
    if (!root.isDirectory()) {
        Serial.println("Not a dir");
        root.close();
        return;
    }
    Serial.println("=== SD LIST (/ ) ===");
    File f = root.openNextFile();
    while (f) {
        Serial.print(f.name());
        if (f.isDirectory()) Serial.println("/");
        else {
            Serial.print("  ");
            Serial.print(f.size());
            Serial.println(" bytes");
        }
        f = root.openNextFile();
    }
    root.close();
}

// 소프트 리부팅 (원하면 사용)
void softReboot() {
    Serial.println("Rebooting...");
    delay(1000);
    ESP.restart();
}

// =======================
// 시리얼 명령 처리
// =======================
void handleSerialCommand() {
    if (!Serial.available()) return;

    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) return;

    String u = line;
    u.toUpperCase();

    // 기본/정보 계열
    if (u == "HELP") {
        printHelp();
        return;
    }
    if (u == "VERSION") {
        Serial.println("=== Firmware Info ===");
        Serial.print("Firmware Version: "); Serial.println(FW_VERSION);
        Serial.print("Build Date: "); Serial.print(__DATE__); 
        Serial.print(" "); Serial.println(__TIME__);
        return;
    }
    if (u == "STATUS") {
        printStatus();
        return;
    }
    if (u == "RAW") {
        printRawRegisters();
        return;
    }
    if (u == "PING") {
        uint8_t resp[16];
        uint16_t len = 0;
        bool ok = modbus.readRegisters(1, 0x0042, 1, resp, len);
        Serial.print("PING: ");
        Serial.println(ok ? "OK" : "FAIL");
        return;
    }

    // 기존 호환: CFG
    if (u == "CFG") {
        Serial.println("=== Logger Config ===");
        Serial.print("Site          : "); Serial.println(gConfig.siteName);
        Serial.print("Log interval  : "); Serial.print(gConfig.logIntervalSec); Serial.println(" sec");
        Serial.print("Measure intvl : "); Serial.print(MEAS_INTERVAL_MS / 1000); Serial.println(" sec");
        Serial.print("RTC           : "); Serial.println(rtcOk ? "OK" : "FAIL");
        Serial.print("SD_MMC        : "); Serial.println(sdOk && sdMounted ? "OK" : "FAIL");
        Serial.print("Log file      : "); Serial.println(gLogFilePath);
        return;
    }

    // 저장 주기 변경: SET PERIOD n 또는 INT n (호환)
    if (u.startsWith("SET PERIOD ") || u.startsWith("INT ")) {
        bool isSetPeriod = u.startsWith("SET PERIOD ");
        int offset = isSetPeriod ? 11 : 4;
        String valStr = line.substring(offset);
        valStr.trim();
        uint32_t sec = (uint32_t)valStr.toInt();
        if (sec < 5) sec = 5;
        if (sec > 3600) sec = 3600;

        gConfig.logIntervalSec = sec;

        Serial.print("Log interval set to ");
        Serial.print(sec);
        Serial.println(" sec");

        if (saveLoggerConfig(gConfig)) {
            Serial.println("[CFG] Saved to NVS");
        } else {
            Serial.println("[CFG] Save failed");
        }
        return;
    }

    // 지점명 변경: SET SITENAME name 또는 SITE name (호환)
    if (u.startsWith("SET SITENAME ") || u.startsWith("SITE ")) {
        bool isSet = u.startsWith("SET SITENAME ");
        int offset = isSet ? 13 : 5;
        String name = line.substring(offset);
        name.trim();
        if (name.length() == 0) {
            Serial.println("Site name cannot be empty");
            return;
        }

        memset(gConfig.siteName, 0, sizeof(gConfig.siteName));
        name.toCharArray(gConfig.siteName, sizeof(gConfig.siteName));
        gConfig.siteName[sizeof(gConfig.siteName) - 1] = '\0';

        Serial.print("Site name set to: ");
        Serial.println(gConfig.siteName);

        if (saveLoggerConfig(gConfig)) {
            Serial.println("[CFG] Saved to NVS");
        } else {
            Serial.println("[CFG] Save failed");
        }

        // 새 지점명 기준으로 파일명 다시 생성
        if (sdOk && sdMounted) {
            gLogFilePath = buildLogFilePath();
            Serial.print("[SD] New log file: ");
            Serial.println(gLogFilePath);
            ensureLogFileHeader();
        }
        return;
    }

    if (u == "GET SITENAME") {
        Serial.print("Site name: ");
        Serial.println(gConfig.siteName);
        return;
    }

    // 시간 조회: TIME
    if (u == "TIME") {
        Serial.print("Current time: ");
        Serial.println(makeTimestampString());
        return;
    }

    // 시간 설정: SET TIME yyyy-mm-dd HH:MM[:SS]  또는 TIME yyyy-mm-dd ...
    if (u.startsWith("SET TIME ") || u.startsWith("TIME ")) {
        bool isSet = u.startsWith("SET TIME ");
        int offset = isSet ? 9 : 5;
        String t = line.substring(offset);
        t.trim();

        int year, month, day, hour, minute, second = 0;

        if (sscanf(t.c_str(), "%d-%d-%d %d:%d:%d",
                   &year, &month, &day, &hour, &minute, &second) == 6) {
            // OK
        }
        else if (sscanf(t.c_str(), "%d-%d-%d %d:%d",
                        &year, &month, &day, &hour, &minute) == 5) {
            second = 0;
        } else {
            Serial.println("TIME format error");
            Serial.println("SET TIME yyyy-mm-dd HH:MM");
            Serial.println("SET TIME yyyy-mm-dd HH:MM:SS");
            return;
        }

        if (!rtcOk) {
            Serial.println("[RTC] Not initialized");
            return;
        }

        DateTime dt(year, month, day, hour, minute, second);
        rtc.adjust(dt);
        saveRTCLastSet(dt);

        Serial.print("[RTC] Time updated to ");
        Serial.println(t);
        return;
    }

    // 설정 저장/로드/리셋
    if (u == "SAVECFG") {
        if (saveLoggerConfig(gConfig)) Serial.println("[CFG] Saved to NVS");
        else Serial.println("[CFG] Save failed");
        return;
    }
    if (u == "LOADCFG") {
        LoggerConfig tmp = gConfig;
        if (loadLoggerConfig(tmp)) {
            gConfig = tmp;
            Serial.println("[CFG] Loaded from NVS");
        } else {
            Serial.println("[CFG] Load failed");
        }
        return;
    }
    if (u == "RSTCFG") {
        gConfig = defaultLoggerConfig();
        if (saveLoggerConfig(gConfig)) {
            Serial.println("[CFG] Reset to default and saved");
        } else {
            Serial.println("[CFG] Reset default but save failed");
        }
        if (sdOk && sdMounted) {
            gLogFilePath = buildLogFilePath();
            ensureLogFileHeader();
        }
        return;
    }

    // 센서 읽기: READ
    if (u == "READ") {
        printStatus();
        return;
    }

    // READ REG addr count
    if (u.startsWith("READ REG ")) {
        String args = line.substring(9);
        args.trim();

        char buf[64];
        args.toCharArray(buf, sizeof(buf));
        uint32_t addr = 0;
        uint32_t cnt  = 0;
        if (sscanf(buf, "%i %i", (int*)&addr, (int*)&cnt) != 2) {
            Serial.println("Usage: READ REG addr count");
            return;
        }
        if (cnt == 0 || cnt > 0x20) {
            Serial.println("count range error (1~32)");
            return;
        }

        uint8_t resp[256];
        uint16_t respLen = 0;
        bool ok = modbus.readRegisters(1, (uint16_t)addr, (uint16_t)cnt, resp, respLen);
        if (!ok) {
            Serial.println("readRegisters FAILED");
            return;
        }
        Serial.print("RespLen="); Serial.println(respLen);
        for (uint16_t i = 0; i < respLen; i++) {
            if (i % 16 == 0) Serial.println();
            if (resp[i] < 0x10) Serial.print('0');
            Serial.print(resp[i], HEX);
            Serial.print(' ');
        }
        Serial.println();
        return;
    }

    // WRITE REG addr value
    if (u.startsWith("WRITE REG ")) {
        String args = line.substring(10);
        args.trim();
        char buf[64];
        args.toCharArray(buf, sizeof(buf));
        uint32_t addr = 0;
        uint32_t val  = 0;
        if (sscanf(buf, "%i %i", (int*)&addr, (int*)&val) != 2) {
            Serial.println("Usage: WRITE REG addr value");
            return;
        }
        uint8_t resp[16];
        uint16_t respLen = 0;
        bool ok = modbus.writeSingleRegister(1, (uint16_t)addr, (uint16_t)val, resp, respLen);
        Serial.print("WRITE REG result: ");
        Serial.println(ok ? "OK" : "FAIL");
        return;
    }

    // WRITE MULTI ... (v1.0에서는 아직 구현 X - 안내만)
    if (u.startsWith("WRITE MULTI")) {
        Serial.println("WRITE MULTI: not implemented in v1.0 (use WRITE REG or host tool)");
        return;
    }

    // SD 관련
    if (u == "SD STAT") {
        printSdStat();
        return;
    }
    if (u == "SD FILE") {
        Serial.print("Current log file: ");
        Serial.println(gLogFilePath);
        return;
    }
    if (u == "SD LIST") {
        listSdFiles("/");
        return;
    }
    if (u.startsWith("SD DELETE ")) {
        if (!sdOk || !sdMounted) {
            Serial.println("SD not ready");
            return;
        }
        String name = line.substring(10);
        name.trim();
        if (!name.startsWith("/")) name = "/" + name;
        bool ok = SD_MMC.remove(name);
        Serial.print("SD DELETE "); Serial.print(name); Serial.print(" : ");
        Serial.println(ok ? "OK" : "FAIL");
        return;
    }

    // 로깅 제어
    if (u == "LOG START") {
        gLoggingEnabled = true;
        Serial.println("Logging: ENABLED");
        return;
    }
    if (u == "LOG STOP") {
        gLoggingEnabled = false;
        Serial.println("Logging: DISABLED");
        return;
    }
    if (u == "LOG ONCE") {
        logAveragedValues();
        return;
    }

    // 디버그 제어
    if (u == "DBG ON") {
        gModbusDebug = true;
        Serial.println("Modbus debug: ON");
        return;
    }
    if (u == "DBG OFF") {
        gModbusDebug = false;
        Serial.println("Modbus debug: OFF");
        return;
    }

    // 알 수 없는 명령
    Serial.print("Unknown command: ");
    Serial.println(line);
    Serial.println("Type HELP for command list.");
}
