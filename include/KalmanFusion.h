#pragma once

#include <Arduino.h>
#include <math.h>

struct FusionResult {
    bool initialized;
    bool hasMeasurement;
    bool objectDetected;
    bool inDetectionRange;
    float ultraCm;
    float tofCm;
    float fusedCm;
    float filteredCm;
    float predictedCm;
    float velocityCmS;
    float confidence;
};

class KalmanObjectDetector {
public:
    KalmanObjectDetector()
        : _x(0.0f),
          _v(0.0f),
          _p00(0.0f),
          _p01(0.0f),
          _p10(0.0f),
          _p11(0.0f),
          _initialized(false),
          _lastUpdateMs(0),
          _smoothedConfidence(0.0f),
          _stableDetectionCount(0) {}

    void begin(uint32_t nowMs) {
        _lastUpdateMs = nowMs;
    }

    FusionResult process(bool motion, float ultraCm, int tofMm, uint32_t nowMs) {
        FusionResult out = {};
        out.initialized = _initialized;
        out.ultraCm = ultraCm;
        out.tofCm = (tofMm >= 0) ? (static_cast<float>(tofMm) * 0.1f) : kInvalidDistanceCm;

        float dt = static_cast<float>(nowMs - _lastUpdateMs) * 0.001f;
        _lastUpdateMs = nowMs;
        if (dt <= 0.0f || dt > 0.5f) {
            dt = 0.05f;
        }

        float fusedVarianceCm2 = 0.0f;
        float agreementScore = 0.0f;
        out.hasMeasurement =
            fuseMeasurements(out.ultraCm, out.tofCm, &out.fusedCm, &fusedVarianceCm2, &agreementScore);

        if (out.hasMeasurement && !_initialized) {
            reset(out.fusedCm);
        }

        out.initialized = _initialized;
        if (!_initialized) {
            out.objectDetected = false;
            out.inDetectionRange = false;
            out.filteredCm = 0.0f;
            out.predictedCm = 0.0f;
            out.velocityCmS = 0.0f;
            out.confidence = _smoothedConfidence;
            return out;
        }

        const float qPos = motion ? kProcessNoisePosMove : kProcessNoisePosStill;
        const float qVel = motion ? kProcessNoiseVelMove : kProcessNoiseVelStill;
        predict(dt, qPos, qVel);

        out.predictedCm = _x;

        if (out.hasMeasurement) {
            const float innovation = update(out.fusedCm, fusedVarianceCm2);
            const float residualNorm = fabsf(innovation) / sqrtf(fusedVarianceCm2 + _p00 + 0.001f);

            float confidence = 0.0f;
            confidence += 0.35f * agreementScore;
            confidence += 0.35f * clamp01(1.0f - residualNorm / 3.0f);
            confidence += motion ? 0.20f : 0.05f;

            out.inDetectionRange = _x > 0.0f && _x <= kDetectionDistanceLimitCm;
            confidence += out.inDetectionRange ? 0.10f : 0.0f;

            _smoothedConfidence = 0.80f * _smoothedConfidence + 0.20f * clamp01(confidence);

            const bool objectDetectedNow =
                out.inDetectionRange && (_smoothedConfidence >= kDetectionThreshold);

            if (objectDetectedNow) {
                if (_stableDetectionCount < 10) {
                    _stableDetectionCount++;
                }
            } else {
                _stableDetectionCount = 0;
            }
        } else {
            _smoothedConfidence *= 0.95f;
            _stableDetectionCount = 0;
            out.inDetectionRange = _x > 0.0f && _x <= kDetectionDistanceLimitCm;
        }

        out.objectDetected = (_stableDetectionCount >= 2);
        out.filteredCm = _x;
        out.velocityCmS = _v;
        out.confidence = _smoothedConfidence;
        return out;
    }

private:
    static constexpr float kInvalidDistanceCm = -1.0f;
    static constexpr float kUltraMinCm = 2.0f;
    static constexpr float kUltraMaxCm = 400.0f;
    static constexpr float kTofMinCm = 3.0f;
    static constexpr float kTofMaxCm = 200.0f;

    static constexpr float kUltraVarianceCm2 = 9.0f;
    static constexpr float kTofVarianceCm2 = 4.0f;

    static constexpr float kProcessNoisePosMove = 15.0f;
    static constexpr float kProcessNoiseVelMove = 25.0f;
    static constexpr float kProcessNoisePosStill = 3.0f;
    static constexpr float kProcessNoiseVelStill = 5.0f;

    static constexpr float kDetectionDistanceLimitCm = 180.0f;
    static constexpr float kDetectionThreshold = 0.68f;

    float _x;
    float _v;
    float _p00;
    float _p01;
    float _p10;
    float _p11;
    bool _initialized;
    uint32_t _lastUpdateMs;
    float _smoothedConfidence;
    uint8_t _stableDetectionCount;

    void reset(float initialPositionCm) {
        _x = initialPositionCm;
        _v = 0.0f;
        _p00 = 200.0f;
        _p01 = 0.0f;
        _p10 = 0.0f;
        _p11 = 200.0f;
        _initialized = true;
    }

    void predict(float dt, float qPos, float qVel) {
        _x = _x + (_v * dt);

        const float p00New = _p00 + dt * (_p10 + _p01) + (dt * dt * _p11) + qPos;
        const float p01New = _p01 + dt * _p11;
        const float p10New = _p10 + dt * _p11;
        const float p11New = _p11 + qVel;

        _p00 = p00New;
        _p01 = p01New;
        _p10 = p10New;
        _p11 = p11New;
    }

    float update(float z, float r) {
        const float innovation = z - _x;
        const float s = _p00 + r;
        const float k0 = _p00 / s;
        const float k1 = _p10 / s;

        _x = _x + k0 * innovation;
        _v = _v + k1 * innovation;

        const float p00New = (1.0f - k0) * _p00;
        const float p01New = (1.0f - k0) * _p01;
        const float p10New = _p10 - k1 * _p00;
        const float p11New = _p11 - k1 * _p01;

        _p00 = p00New;
        _p01 = p01New;
        _p10 = p10New;
        _p11 = p11New;

        return innovation;
    }

    static bool isValidDistance(float valueCm, float minCm, float maxCm) {
        return isfinite(valueCm) && valueCm >= minCm && valueCm <= maxCm;
    }

    static float clamp01(float value) {
        if (value < 0.0f) {
            return 0.0f;
        }
        if (value > 1.0f) {
            return 1.0f;
        }
        return value;
    }

    static bool fuseMeasurements(
        float ultraCm,
        float tofCm,
        float* fusedCm,
        float* fusedVarianceCm2,
        float* agreementScore) {

        const bool ultraValid = isValidDistance(ultraCm, kUltraMinCm, kUltraMaxCm);
        const bool tofValid = isValidDistance(tofCm, kTofMinCm, kTofMaxCm);

        if (!ultraValid && !tofValid) {
            return false;
        }

        if (ultraValid && !tofValid) {
            *fusedCm = ultraCm;
            *fusedVarianceCm2 = kUltraVarianceCm2;
            *agreementScore = 0.55f;
            return true;
        }

        if (!ultraValid && tofValid) {
            *fusedCm = tofCm;
            *fusedVarianceCm2 = kTofVarianceCm2;
            *agreementScore = 0.70f;
            return true;
        }

        const float wUltra = 1.0f / kUltraVarianceCm2;
        const float wTof = 1.0f / kTofVarianceCm2;
        const float wSum = wUltra + wTof;

        *fusedCm = (wUltra * ultraCm + wTof * tofCm) / wSum;
        *fusedVarianceCm2 = 1.0f / wSum;

        const float disagreementCm = fabsf(ultraCm - tofCm);
        *agreementScore = clamp01(1.0f - (disagreementCm / 40.0f));
        return true;
    }
};
