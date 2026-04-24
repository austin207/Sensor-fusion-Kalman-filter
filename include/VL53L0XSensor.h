#pragma once

#include <Arduino.h>
#include <Wire.h>

class VL53L0XSensor {
public:
    enum class Status {
        Ok = 0,
        Timeout,
        BusError,
        NotDetected,
        NotInitialized
    };

    explicit VL53L0XSensor(uint8_t xshutPin = 255, uint8_t i2cAddress = 0x29);

    bool begin(TwoWire& wirePort = Wire);
    bool setSignalRateLimitMcps(float limitMcps);
    bool setMeasurementTimingBudgetUs(uint32_t budgetUs);

    int readDistanceMm(uint16_t timeoutMs = 50);
    Status lastStatus() const;

private:
    static constexpr uint8_t kNoPin = 255;

    uint8_t readReg8(uint8_t reg, bool* ok = nullptr);
    uint16_t readReg16(uint8_t reg, bool* ok = nullptr);
    void writeReg8(uint8_t reg, uint8_t value, bool* ok = nullptr);
    void writeReg16(uint8_t reg, uint16_t value, bool* ok = nullptr);
    void writeReg32(uint8_t reg, uint32_t value, bool* ok = nullptr);

    bool dataReady();
    bool minimalInitSequence();

    TwoWire* _wire;
    uint8_t _xshutPin;
    uint8_t _i2cAddress;
    uint8_t _stopVariable;
    uint32_t _measurementTimingBudgetUs;
    bool _initialized;
    Status _lastStatus;
};
