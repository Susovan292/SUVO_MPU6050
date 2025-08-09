#include <SUVO_MPU6050.h>

SUVO_MPU6050 imu;

void setup() {
  Serial.begin(115200);

  // Pass your MPU6050-specific accelerometer biases
  // Format: AccXerror, AccYerror, AccZerror
  imu.begin(0.01, 0.00, -0.21);
}

void loop() {
  GyroRawData data = imu.getRawData();
  Serial.print("gX:");
  Serial.print(data.gx);
  Serial.print(",");
  Serial.print("gY:");
  Serial.print(data.gy);
  Serial.print(",");
  Serial.print("gZ:");
  Serial.print(data.gz);
  Serial.print(",");
  Serial.print("aX:");
  Serial.print(data.ax);
  Serial.print(",");
  Serial.print("aY:");
  Serial.print(data.ay);
  Serial.print(",");
  Serial.print("aZ:");
  Serial.println(data.az);
}
