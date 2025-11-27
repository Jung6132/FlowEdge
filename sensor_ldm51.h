#ifndef SENSOR_LDM51_H
#define SENSOR_LDM51_H

#include <Arduino.h>
#include "modbus_rs485.h"

struct SensorMeasurements {
    float waterLevel;      // m
    float velocity;        // m/s
    float flow;            // m^3/s
    float temperature;     // degC
    float signalStrength;  // raw
};

struct SensorStatus {
    uint16_t alarms;          // 알람 비트
    uint16_t supplyVoltage;   // raw
};

class LDM51Sensor {
public:
    LDM51Sensor(ModbusRS485 &modbus, uint8_t slaveID = 0x01);

    bool readMeasurements(SensorMeasurements &out);
    bool readStatus(SensorStatus &out);

private:
    ModbusRS485 &mb;
    uint8_t id;

    float decodeFloat(uint8_t *p);
};

#endif
