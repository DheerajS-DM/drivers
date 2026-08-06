#include <Wire.h>
#include "mpu.h"

CustomMPU mpu;
float ekfEstimate = 0.0;
float ekfErrorEstimate = 1.0;
float ekfProcessNoise = 0.01;
float ekfMeasurementNoise = 2.0;

float f(float x) {
    return x;
}

float df_dx(float x) {
    return 1.0;
}

float h(float x) {
    return x;
}

float dh_dx(float x) {
    return 1.0;
}

float EKalmanFilter(float measurement) {
    float x_pred = f(ekfEstimate);
    float F = df_dx(ekfEstimate);
    float P_pred = F * ekfErrorEstimate * F + ekfProcessNoise;

    float H = dh_dx(x_pred);
    float y = measurement - h(x_pred);
    float S = H * P_pred * H + ekfMeasurementNoise;
    float K = (P_pred * H) / S;

    ekfEstimate = x_pred + K * y;
    ekfErrorEstimate = (1.0 - K * H) * P_pred;

    return ekfEstimate;
}

void setup() {
  Wire.begin();
  Serial.begin(115200);
  while (!Serial);

  Serial.print("Compile Date: ");
  Serial.println(__DATE__);

  // Initialize MPU6050
  mpu.beginI2C(0x68);
  Serial.println("Devices initialized successfully!");
  Serial.println();
}

void loop() {

  // Read MPU6050
  mpu.readData();

  Serial.println("--------------------------------");

  Serial.println("Accelerometer");
  Serial.print("X:");
  Serial.print(mpu.accelX);
  Serial.println();
  Serial.print("Y:");
  Serial.print(mpu.accelY);
  Serial.println();
  Serial.print("Raw Z:");
  Serial.print(mpu.accelZ);
  Serial.println();
  Serial.print("Filtered_Z:");
  Serial.print(EKalmanFilter(mpu.accelZ));
  Serial.println("Gyroscope");
  Serial.print("X:");
  Serial.print(mpu.gyroX);
  Serial.println();
  Serial.print("Y:");
  Serial.print(mpu.gyroY);
  Serial.println();
  Serial.print("Z:");
  Serial.print(mpu.gyroZ);
  Serial.println();
  delay(100);
}