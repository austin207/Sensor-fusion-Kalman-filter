#pragma once

#include <Arduino.h>

class HCSR04 {
public:
    HCSR04(uint8_t trigPin, uint8_t echoPin, uint32_t timeoutUs = 30000UL);

    void begin();
    float readDistanceCm();
    float readDistanceIn();
    uint32_t readPulseUs();

    void setTimeoutUs(uint32_t timeoutUs);
    void setSpeedOfSoundMps(float speedMps);

private:
    uint8_t _trigPin;
    uint8_t _echoPin;
    uint32_t _timeoutUs;
    float _speedOfSoundMps;
};
