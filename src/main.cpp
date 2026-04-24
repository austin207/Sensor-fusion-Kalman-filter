#include <Arduino.h>

#include "HCSR04.h"
#include "KalmanFusion.h"
#include "PinConfig.h"
#include "RCWL0516.h"
#include "VL53L0XSensor.h"

RCWL0516 motionSensor(Pins::RCWL_SIGNAL);
HCSR04 ultrasonic(Pins::HCSR04_TRIG, Pins::HCSR04_ECHO);
VL53L0XSensor tof(Pins::VL53_XSHUT);
KalmanObjectDetector fusion;
bool tofReady = false;

void setup() {
    Serial.begin(115200);
    delay(1000);

    motionSensor.begin();
    ultrasonic.begin();
    Wire.begin(Pins::I2C_SDA, Pins::I2C_SCL);
    tofReady = tof.begin();

    fusion.begin(millis());
}

void loop() {
    motionSensor.update();

    const bool motion = motionSensor.isMotionDetected();
    const float ultraCm = ultrasonic.readDistanceCm();
    const int tofMm = tofReady ? tof.readDistanceMm() : -1;
    const FusionResult result = fusion.process(motion, ultraCm, tofMm, millis());

    const float fusedCm = result.hasMeasurement ? result.fusedCm : -1.0f;
    const float kalmanCm = result.initialized ? result.filteredCm : -1.0f;
    const float velocityCmS = result.initialized ? result.velocityCmS : 0.0f;
    const float confidence = result.initialized ? result.confidence : 0.0f;

    // Arduino Serial Plotter format: Label:value pairs on one line.
    Serial.print(">");
    Serial.print("Ultra:");
    Serial.print(result.ultraCm, 2);
    Serial.print(",ToF:");
    Serial.print(result.tofCm, 2);
    Serial.print(",Fused:");
    Serial.print(fusedCm, 2);
    Serial.print(",Kalman:");
    Serial.print(kalmanCm, 2);
    Serial.print(",Vel:");
    Serial.print(velocityCmS, 2);
    Serial.print(",Conf:");
    Serial.print(confidence, 3);
    Serial.print(",Motion:");
    Serial.print(motion ? 1 : 0);
    Serial.print(",Det:");
    Serial.println(result.objectDetected ? 1 : 0);

    delay(60);
}
