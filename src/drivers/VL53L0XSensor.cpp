#include <Arduino.h>

#include "VL53L0XSensor.h"

namespace {
constexpr uint8_t REG_SYSRANGE_START = 0x00;
constexpr uint8_t REG_SYSTEM_SEQUENCE_CONFIG = 0x01;
constexpr uint8_t REG_SYSTEM_INTERRUPT_CLEAR = 0x0B;
constexpr uint8_t REG_RESULT_INTERRUPT_STATUS = 0x13;
constexpr uint8_t REG_RESULT_RANGE_STATUS = 0x14;
constexpr uint8_t REG_MSRC_CONFIG_CONTROL = 0x60;
constexpr uint8_t REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT = 0x44;
constexpr uint8_t REG_MSRC_CONFIG_TIMEOUT_MACROP = 0x46;
constexpr uint8_t REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI = 0x51;
constexpr uint8_t REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI = 0x71;
constexpr uint8_t REG_IDENTIFICATION_MODEL_ID = 0xC0;
}  // namespace

VL53L0XSensor::VL53L0XSensor(uint8_t xshutPin, uint8_t i2cAddress)
    : _wire(&Wire),
      _xshutPin(xshutPin),
      _i2cAddress(i2cAddress),
      _stopVariable(0),
      _measurementTimingBudgetUs(33000),
      _initialized(false),
      _lastStatus(Status::NotInitialized) {}

bool VL53L0XSensor::begin(TwoWire& wirePort) {
    _wire = &wirePort;

    if (_xshutPin != kNoPin) {
        pinMode(_xshutPin, OUTPUT);
        digitalWrite(_xshutPin, LOW);
        delay(5);
        digitalWrite(_xshutPin, HIGH);
        delay(10);
    }

    _wire->begin();

    bool ok = false;
    const uint8_t modelId = readReg8(REG_IDENTIFICATION_MODEL_ID, &ok);
    if (!ok || modelId != 0xEE) {
        _lastStatus = Status::NotDetected;
        return false;
    }

    if (!minimalInitSequence()) {
        return false;
    }

    if (!setSignalRateLimitMcps(0.25f)) {
        return false;
    }

    if (!setMeasurementTimingBudgetUs(_measurementTimingBudgetUs)) {
        return false;
    }

    _initialized = true;
    _lastStatus = Status::Ok;
    return true;
}

bool VL53L0XSensor::setSignalRateLimitMcps(float limitMcps) {
    if (limitMcps < 0.0f || limitMcps > 511.99f) {
        _lastStatus = Status::BusError;
        return false;
    }

    const uint16_t value = static_cast<uint16_t>(limitMcps * 128.0f);
    bool ok = true;
    writeReg16(REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, value, &ok);
    _lastStatus = ok ? Status::Ok : Status::BusError;
    return ok;
}

bool VL53L0XSensor::setMeasurementTimingBudgetUs(uint32_t budgetUs) {
    // Full budget distribution requires VCSEL/step timeout conversion logic.
    // For this lightweight custom driver we retain the budget for read-timeout policy.
    if (budgetUs < 20000U) {
        budgetUs = 20000U;
    }
    _measurementTimingBudgetUs = budgetUs;
    _lastStatus = Status::Ok;
    return true;
}

int VL53L0XSensor::readDistanceMm(uint16_t timeoutMs) {
    if (!_initialized) {
        _lastStatus = Status::NotInitialized;
        return -1;
    }

    bool ok = true;

    // Single-shot ranging using the stored stop variable sequence.
    writeReg8(0x80, 0x01, &ok);
    writeReg8(0xFF, 0x01, &ok);
    writeReg8(0x00, 0x00, &ok);
    writeReg8(0x91, _stopVariable, &ok);
    writeReg8(0x00, 0x01, &ok);
    writeReg8(0xFF, 0x00, &ok);
    writeReg8(0x80, 0x00, &ok);
    writeReg8(REG_SYSRANGE_START, 0x01, &ok);

    if (!ok) {
        _lastStatus = Status::BusError;
        return -1;
    }

    const uint32_t startMs = millis();
    while (readReg8(REG_SYSRANGE_START, &ok) & 0x01U) {
        if (!ok) {
            _lastStatus = Status::BusError;
            return -1;
        }
        if ((millis() - startMs) > timeoutMs) {
            _lastStatus = Status::Timeout;
            return -1;
        }
        delay(1);
    }

    while (!dataReady()) {
        if ((millis() - startMs) > timeoutMs) {
            _lastStatus = Status::Timeout;
            return -1;
        }
        delay(1);
    }

    _wire->beginTransmission(_i2cAddress);
    _wire->write(REG_RESULT_RANGE_STATUS + 10);
    if (_wire->endTransmission(false) != 0) {
        _lastStatus = Status::BusError;
        return -1;
    }

    if (_wire->requestFrom(static_cast<int>(_i2cAddress), 2) != 2) {
        _lastStatus = Status::BusError;
        return -1;
    }

    const uint16_t rangeMm = (static_cast<uint16_t>(_wire->read()) << 8) | _wire->read();

    bool statusOk = false;
    const uint8_t rawRangeStatus = readReg8(REG_RESULT_RANGE_STATUS, &statusOk);
    const uint8_t deviceRangeStatus = (rawRangeStatus & 0x78U) >> 3;

    writeReg8(REG_SYSTEM_INTERRUPT_CLEAR, 0x01, &ok);

    if (!ok || !statusOk) {
        _lastStatus = Status::BusError;
        return -1;
    }

    // 11 is the typical "valid range" status for VL53L0X single-shot data.
    if (deviceRangeStatus != 11U && deviceRangeStatus != 0U) {
        _lastStatus = Status::Timeout;
        return -1;
    }

    _lastStatus = Status::Ok;
    return static_cast<int>(rangeMm);
}

VL53L0XSensor::Status VL53L0XSensor::lastStatus() const {
    return _lastStatus;
}

uint8_t VL53L0XSensor::readReg8(uint8_t reg, bool* ok) {
    if (ok != nullptr) {
        *ok = false;
    }

    _wire->beginTransmission(_i2cAddress);
    _wire->write(reg);
    if (_wire->endTransmission(false) != 0) {
        return 0;
    }

    if (_wire->requestFrom(static_cast<int>(_i2cAddress), 1) != 1) {
        return 0;
    }

    if (ok != nullptr) {
        *ok = true;
    }
    return _wire->read();
}

uint16_t VL53L0XSensor::readReg16(uint8_t reg, bool* ok) {
    if (ok != nullptr) {
        *ok = false;
    }

    _wire->beginTransmission(_i2cAddress);
    _wire->write(reg);
    if (_wire->endTransmission(false) != 0) {
        return 0;
    }

    if (_wire->requestFrom(static_cast<int>(_i2cAddress), 2) != 2) {
        return 0;
    }

    const uint16_t value = (static_cast<uint16_t>(_wire->read()) << 8) | _wire->read();
    if (ok != nullptr) {
        *ok = true;
    }
    return value;
}

void VL53L0XSensor::writeReg8(uint8_t reg, uint8_t value, bool* ok) {
    _wire->beginTransmission(_i2cAddress);
    _wire->write(reg);
    _wire->write(value);
    const bool success = (_wire->endTransmission() == 0);
    if (ok != nullptr) {
        *ok = *ok && success;
    }
}

void VL53L0XSensor::writeReg16(uint8_t reg, uint16_t value, bool* ok) {
    _wire->beginTransmission(_i2cAddress);
    _wire->write(reg);
    _wire->write(static_cast<uint8_t>((value >> 8) & 0xFF));
    _wire->write(static_cast<uint8_t>(value & 0xFF));
    const bool success = (_wire->endTransmission() == 0);
    if (ok != nullptr) {
        *ok = *ok && success;
    }
}

void VL53L0XSensor::writeReg32(uint8_t reg, uint32_t value, bool* ok) {
    _wire->beginTransmission(_i2cAddress);
    _wire->write(reg);
    _wire->write(static_cast<uint8_t>((value >> 24) & 0xFF));
    _wire->write(static_cast<uint8_t>((value >> 16) & 0xFF));
    _wire->write(static_cast<uint8_t>((value >> 8) & 0xFF));
    _wire->write(static_cast<uint8_t>(value & 0xFF));
    const bool success = (_wire->endTransmission() == 0);
    if (ok != nullptr) {
        *ok = *ok && success;
    }
}

bool VL53L0XSensor::dataReady() {
    bool ok = false;
    const uint8_t status = readReg8(REG_RESULT_INTERRUPT_STATUS, &ok);
    return ok && ((status & 0x07U) != 0U);
}

bool VL53L0XSensor::minimalInitSequence() {
    bool ok = true;

    writeReg8(0x88, 0x00, &ok);

    writeReg8(0x80, 0x01, &ok);
    writeReg8(0xFF, 0x01, &ok);
    writeReg8(0x00, 0x00, &ok);
    _stopVariable = readReg8(0x91, &ok);
    writeReg8(0x00, 0x01, &ok);
    writeReg8(0xFF, 0x00, &ok);
    writeReg8(0x80, 0x00, &ok);

    const uint8_t msrcConfig = readReg8(REG_MSRC_CONFIG_CONTROL, &ok);
    writeReg8(REG_MSRC_CONFIG_CONTROL, static_cast<uint8_t>(msrcConfig | 0x12U), &ok);

    // Default sequence enables TCC, DSS, MSRC, PRE_RANGE and FINAL_RANGE.
    writeReg8(REG_SYSTEM_SEQUENCE_CONFIG, 0xFF, &ok);

    // Conservative defaults that work well for many modules.
    writeReg8(REG_MSRC_CONFIG_TIMEOUT_MACROP, 0x0A, &ok);
    writeReg16(REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, 0x0060, &ok);
    writeReg16(REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, 0x0040, &ok);

    // Common default used after static init in many implementations.
    writeReg8(REG_SYSTEM_SEQUENCE_CONFIG, 0xE8, &ok);

    if (!ok) {
        _lastStatus = Status::BusError;
        return false;
    }

    _lastStatus = Status::Ok;
    return true;
}
