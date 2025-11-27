#pragma once
#include <Arduino.h>

struct LoggerConfig {
    char     siteName[32];      // 지점명
    uint32_t logIntervalSec;    // 저장 주기(초)
};

// 기본값
inline LoggerConfig defaultLoggerConfig() {
    LoggerConfig cfg;
    strncpy(cfg.siteName, "SITE01", sizeof(cfg.siteName));
    cfg.siteName[sizeof(cfg.siteName) - 1] = '\0';
    cfg.logIntervalSec = 60; // 60초
    return cfg;
}

// NVS에서 설정 로드/저장
bool loadLoggerConfig(LoggerConfig& cfg);
bool saveLoggerConfig(const LoggerConfig& cfg);
