#include <SUVO_MPU6050.h>

SUVO_MPU6050 imu;

void setup() {
  Serial.begin(115200);

  // Pass your MPU6050-specific accelerometer biases
  // Format: AccXerror, AccYerror, AccZerror
  imu.begin(0.01, 0.00, -0.21);
}

void loop() {
  GyroAngles angles = imu.getRollPitch();
  Serial.print("Roll: "); Serial.print(angles.roll);
  Serial.print("  Pitch: "); Serial.println(angles.pitch);
}
