#include "modbus_rs485.h"

ModbusRS485::ModbusRS485(HardwareSerial &serial, int deRePin, uint32_t baudrate, uint16_t timeoutMs)
    : rs485(serial), _pinDE(deRePin), _baud(baudrate), _timeout(timeoutMs) {}

void ModbusRS485::begin() {
    pinMode(_pinDE, OUTPUT);
    digitalWrite(_pinDE, LOW); // RX 모드
}

void ModbusRS485::setTimeout(uint16_t ms) {
    _timeout = ms;
}

uint16_t ModbusRS485::crc16(uint8_t *buf, uint16_t len) {
    uint16_t crc = 0xFFFF;

    for (uint16_t pos = 0; pos < len; pos++) {
        crc ^= buf[pos];
        for (uint8_t i = 0; i < 8; i++) {
            if (crc & 0x0001) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// --------------------------------------------
// Read Holding Registers  (Func 03)
// --------------------------------------------
bool ModbusRS485::readRegisters(uint8_t slave, uint16_t addr, uint16_t len, uint8_t *response, uint16_t &respLen) {
    uint8_t frame[8];
    frame[0] = slave;
    frame[1] = 0x03;
    frame[2] = addr >> 8;
    frame[3] = addr & 0xFF;
    frame[4] = len >> 8;
    frame[5] = len & 0xFF;

    uint16_t crc = crc16(frame, 6);
    frame[6] = crc & 0xFF;
    frame[7] = (crc >> 8);

    if (gModbusDebug) {
        Serial.print("[TX] ");
        for (int i = 0; i < 8; i++) {
            if (frame[i] < 0x10) Serial.print('0');
            Serial.print(frame[i], HEX);
            Serial.print(' ');
        }
        Serial.println();
    }

    // Tx mode
    digitalWrite(_pinDE, HIGH);
    rs485.write(frame, 8);
    rs485.flush();
    delayMicroseconds(500);

    // Rx mode
    digitalWrite(_pinDE, LOW);

    uint32_t start = millis();
    respLen = 0;

    while (millis() - start < _timeout) {
        while (rs485.available()) {
            response[respLen++] = rs485.read();
            if (gModbusDebug) {
                Serial.print("[RX+] ");
                if (response[respLen - 1] < 0x10) Serial.print('0');
                Serial.println(response[respLen - 1], HEX);
            }
            if (respLen >= 5) {
                uint16_t dataBytes = response[2];
                uint16_t full = 3 + dataBytes + 2;
                if (respLen >= full) {
                    if (gModbusDebug) {
                        Serial.print("[RX] len="); Serial.println(respLen);
                    }
                    return true;
                }
            }
        }
        delay(1);
    }
    if (gModbusDebug) {
        Serial.println("[RX] TIMEOUT");
    }
    return false;
}

// --------------------------------------------
// Write Single Register (Func 06)
// --------------------------------------------
bool ModbusRS485::writeSingleRegister(uint8_t slave, uint16_t addr, uint16_t value, uint8_t *response, uint16_t &respLen) {
    uint8_t frame[8];
    frame[0] = slave;
    frame[1] = 0x06;
    frame[2] = addr >> 8;
    frame[3] = addr & 0xFF;
    frame[4] = value >> 8;
    frame[5] = value & 0xFF;

    uint16_t crc = crc16(frame, 6);
    frame[6] = crc & 0xFF;
    frame[7] = (crc >> 8);

    if (gModbusDebug) {
        Serial.print("[TX] ");
        for (int i = 0; i < 8; i++) {
            if (frame[i] < 0x10) Serial.print('0');
            Serial.print(frame[i], HEX);
            Serial.print(' ');
        }
        Serial.println();
    }

    digitalWrite(_pinDE, HIGH);
    rs485.write(frame, 8);
    rs485.flush();
    delayMicroseconds(300);

    digitalWrite(_pinDE, LOW);

    uint32_t start = millis();
    respLen = 0;

    while (millis() - start < _timeout) {
        while (rs485.available()) {
            response[respLen++] = rs485.read();
            if (respLen >= 8) {
                if (gModbusDebug) {
                    Serial.print("[RX WR] len="); Serial.println(respLen);
                }
                return true;
            }
        }
        delay(1);
    }
    if (gModbusDebug) {
        Serial.println("[WR] TIMEOUT");
    }
    return false;
}

// --------------------------------------------
// Write Multiple Registers (Func 10)
// (v1.0: 구현은 해두지만 Commander에서는 안내만 제공)
// --------------------------------------------
bool ModbusRS485::writeMultipleRegisters(uint8_t slave, uint16_t addr, uint16_t regCount, uint16_t *values, uint8_t *response, uint16_t &respLen) {
    if (regCount == 0 || regCount > 60) return false;

    uint8_t frame[256];
    uint16_t index = 0;

    frame[index++] = slave;
    frame[index++] = 0x10;
    frame[index++] = addr >> 8;
    frame[index++] = addr & 0xFF;
    frame[index++] = regCount >> 8;
    frame[index++] = regCount & 0xFF;

    uint8_t byteCount = regCount * 2;
    frame[index++] = byteCount;

    for (int i = 0; i < regCount; i++) {
        frame[index++] = values[i] >> 8;
        frame[index++] = values[i] & 0xFF;
    }

    uint16_t crc = crc16(frame, index);
    frame[index++] = crc & 0xFF;
    frame[index++] = crc >> 8;

    if (gModbusDebug) {
        Serial.print("[TX10] ");
        for (int i = 0; i < index; i++) {
            if (frame[i] < 0x10) Serial.print('0');
            Serial.print(frame[i], HEX);
            Serial.print(' ');
        }
        Serial.println();
    }

    digitalWrite(_pinDE, HIGH);
    rs485.write(frame, index);
    rs485.flush();
    delayMicroseconds(500);

    digitalWrite(_pinDE, LOW);

    uint32_t start = millis();
    respLen = 0;

    while (millis() - start < _timeout) {
        while (rs485.available()) {
            response[respLen++] = rs485.read();
            if (respLen >= 8) {
                if (gModbusDebug) {
                    Serial.print("[RX10] len="); Serial.println(respLen);
                }
                return true;
            }
        }
        delay(1);
    }
    if (gModbusDebug) {
        Serial.println("[WR10] TIMEOUT");
    }
    return false;
}
