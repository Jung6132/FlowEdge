#ifndef MODBUS_RS485_H
#define MODBUS_RS485_H

#include <Arduino.h>
#include <HardwareSerial.h>

// main 스케치에서 정의됨
extern bool gModbusDebug;

class ModbusRS485 {
public:
    ModbusRS485(HardwareSerial &serial, int deRePin, uint32_t baudrate = 9600, uint16_t timeoutMs = 200);

    void begin();
    void setTimeout(uint16_t ms);

    // Read Holding Registers: FC03
    bool readRegisters(uint8_t slave, uint16_t addr, uint16_t len, uint8_t *response, uint16_t &respLen);

    // Write Single Register: FC06
    bool writeSingleRegister(uint8_t slave, uint16_t addr, uint16_t value, uint8_t *response, uint16_t &respLen);

    // Write Multiple Registers: FC10 (현재 v1.0에서는 사용하지 않음)
    bool writeMultipleRegisters(uint8_t slave, uint16_t addr, uint16_t regCount, uint16_t *values, uint8_t *response, uint16_t &respLen);

    static uint16_t crc16(uint8_t *buf, uint16_t len);

private:
    HardwareSerial &rs485;
    int _pinDE;
    uint32_t _baud;
    uint16_t _timeout;
};

#endif
