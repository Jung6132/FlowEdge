#include "sensor_ldm51.h"

LDM51Sensor::LDM51Sensor(ModbusRS485 &modbus, uint8_t slaveID)
    : mb(modbus), id(slaveID) {}

float LDM51Sensor::decodeFloat(uint8_t *p) {
    // LDM-51이 IEEE754 big-endian이라고 가정
    uint8_t tmp[4];
    tmp[0] = p[0];
    tmp[1] = p[1];
    tmp[2] = p[2];
    tmp[3] = p[3];
    float v;
    memcpy(&v, tmp, 4);
    return v;
}

bool LDM51Sensor::readMeasurements(SensorMeasurements &out) {
    uint8_t resp[64];
    uint16_t respLen = 0;

    // 0x0004~ 온도/유량/유속/수심이 연속이라는 가정을 사용하던 로그를 기반으로
    // 여기서는 예시로 0x0004~0x000A까지 6레지스터(12바이트 = float 3개) + 추가 일부를 읽는다.
    // 실제 맵은 센서 프로토콜에 맞게 추후 보정할 것.
    if (!mb.readRegisters(id, 0x0004, 0x000A, resp, respLen)) {
        return false;
    }

    // resp[0]=id, resp[1]=func, resp[2]=bytecount
    // 이후 float 데이터
    if (respLen < 3 + 4 * 3) {
        return false;
    }

    // 센서 프로토콜은 추후 정확히 맞추고, 일단 placeholder 매핑
    // (필요 시 너랑 같이 다시 맞출 예정)
    float v1 = decodeFloat(&resp[3]);      // 예: 유속
    float v2 = decodeFloat(&resp[7]);      // 예: 수심
    float v3 = decodeFloat(&resp[11]);     // 예: 유량

    out.velocity      = v1;
    out.waterLevel    = v2;
    out.flow          = v3;
    out.temperature   = 0.0f;   // 온도는 별도 레지스터일 수 있으므로 일단 0
    out.signalStrength = 0.0f;  // 추후 0x0043 등에서 가져올 수 있음

    return true;
}

bool LDM51Sensor::readStatus(SensorStatus &out) {
    uint8_t resp[16];
    uint16_t respLen = 0;

    // 알람: 0x0042
    if (!mb.readRegisters(id, 0x0042, 1, resp, respLen)) {
        return false;
    }
    if (respLen < 5) return false;
    out.alarms = ((uint16_t)resp[3] << 8) | resp[4];

    // 전압: 0x0043 (가정)
    respLen = 0;
    if (mb.readRegisters(id, 0x0043, 1, resp, respLen)) {
        if (respLen >= 5) {
            out.supplyVoltage = ((uint16_t)resp[3] << 8) | resp[4];
        } else {
            out.supplyVoltage = 0;
        }
    } else {
        out.supplyVoltage = 0;
    }

    return true;
}
