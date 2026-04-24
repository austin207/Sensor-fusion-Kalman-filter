#pragma once

#include <Arduino.h>

class RCWL0516 {
public:
    explicit RCWL0516(uint8_t signalPin);

    void begin();
    void update();

    bool isMotionDetected() const;
    bool risingEdgeDetected() const;
    bool fallingEdgeDetected() const;
    uint32_t lastMotionMs() const;

    int rawState() const;

private:
    uint8_t _signalPin;
    bool _currentState;
    bool _previousState;
    bool _risingEdge;
    bool _fallingEdge;
    uint32_t _lastMotionMs;
};
