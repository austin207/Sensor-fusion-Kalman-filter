#include <Arduino.h>

#include "RCWL0516.h"

RCWL0516::RCWL0516(uint8_t signalPin)
    : _signalPin(signalPin),
      _currentState(false),
      _previousState(false),
      _risingEdge(false),
      _fallingEdge(false),
      _lastMotionMs(0) {}

void RCWL0516::begin() {
    pinMode(_signalPin, INPUT_PULLDOWN);
    _currentState = (digitalRead(_signalPin) == HIGH);
    _previousState = _currentState;
    _risingEdge = false;
    _fallingEdge = false;
    if (_currentState) {
        _lastMotionMs = millis();
    }
}

void RCWL0516::update() {
    _previousState = _currentState;
    _currentState = (digitalRead(_signalPin) == HIGH);

    _risingEdge = (!_previousState && _currentState);
    _fallingEdge = (_previousState && !_currentState);

    if (_currentState) {
        _lastMotionMs = millis();
    }
}

bool RCWL0516::isMotionDetected() const {
    return _currentState;
}

bool RCWL0516::risingEdgeDetected() const {
    return _risingEdge;
}

bool RCWL0516::fallingEdgeDetected() const {
    return _fallingEdge;
}

uint32_t RCWL0516::lastMotionMs() const {
    return _lastMotionMs;
}

int RCWL0516::rawState() const {
    return digitalRead(_signalPin);
}
