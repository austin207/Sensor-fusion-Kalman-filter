#include <Arduino.h>

#include "HCSR04.h"

HCSR04::HCSR04(uint8_t trigPin, uint8_t echoPin, uint32_t timeoutUs)
    : _trigPin(trigPin),
      _echoPin(echoPin),
      _timeoutUs(timeoutUs),
      _speedOfSoundMps(343.0f) {}

void HCSR04::begin() {
    pinMode(_trigPin, OUTPUT);
    pinMode(_echoPin, INPUT_PULLDOWN);
    digitalWrite(_trigPin, LOW);
}

uint32_t HCSR04::readPulseUs() {
    digitalWrite(_trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(_trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(_trigPin, LOW);

    return pulseIn(_echoPin, HIGH, _timeoutUs);
}

float HCSR04::readDistanceCm() {
    const uint32_t durationUs = readPulseUs();
    if (durationUs == 0U) {
        return -1.0f;
    }

    const float speedCmPerUs = _speedOfSoundMps * 100.0f / 1000000.0f;
    return (durationUs * speedCmPerUs) * 0.5f;
}

float HCSR04::readDistanceIn() {
    const float cm = readDistanceCm();
    return (cm < 0.0f) ? -1.0f : (cm / 2.54f);
}

void HCSR04::setTimeoutUs(uint32_t timeoutUs) {
    _timeoutUs = timeoutUs;
}

void HCSR04::setSpeedOfSoundMps(float speedMps) {
    if (speedMps > 0.0f) {
        _speedOfSoundMps = speedMps;
    }
}
