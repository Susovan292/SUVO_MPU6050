#include "SUVO_MPU6050.h"

SUVO_MPU6050::SUVO_MPU6050() {
    RateCalibrationRoll = 0;
    RateCalibrationPitch = 0;
    RateCalibrationYaw = 0;
    KalmanAngleRoll = 0;
    KalmanUncertaintyAngleRoll = 4;
    KalmanAnglePitch = 0;
    KalmanUncertaintyAnglePitch = 4;
    AccXerror = 0.0;
    AccYerror = 0.0;
    AccZerror = 0.0;
}

void SUVO_MPU6050::kalman_1d(float &KalmanState, float &KalmanUncertainty, float KalmanInput, float KalmanMeasurement) {
    KalmanState += 0.004 * KalmanInput;
    KalmanUncertainty += 0.004 * 0.004 * 16;
    float KalmanGain = KalmanUncertainty / (KalmanUncertainty + 9);
    KalmanState += KalmanGain * (KalmanMeasurement - KalmanState);
    KalmanUncertainty *= (1 - KalmanGain);
}

void SUVO_MPU6050::gyro_signals() {
    // Read gyro
    Wire.beginTransmission(0x68);
    Wire.write(0x43);
    Wire.endTransmission();
    Wire.requestFrom(0x68, 6);
    int16_t GyroX = Wire.read() << 8 | Wire.read();
    int16_t GyroY = Wire.read() << 8 | Wire.read();
    int16_t GyroZ = Wire.read() << 8 | Wire.read();
    RateRoll = -(float)GyroX / 65.5;
    RatePitch = (float)GyroY / 65.5;
    RateYaw = (float)GyroZ / 65.5;

    // Read accel
    Wire.beginTransmission(0x68);
    Wire.write(0x3B);
    Wire.endTransmission();
    Wire.requestFrom(0x68, 6);
    int16_t AccXLSB = Wire.read() << 8 | Wire.read();
    int16_t AccYLSB = Wire.read() << 8 | Wire.read();
    int16_t AccZLSB = Wire.read() << 8 | Wire.read();

    AccX = -(float)AccXLSB / 4096 + AccXerror;
    AccY = -(float)AccYLSB / 4096 + AccYerror;
    AccZ = (float)AccZLSB / 4096 + AccZerror;

    // Convert to degrees
    AngleRoll = atan2(AccY, sqrt(AccX * AccX + AccZ * AccZ)) * 180 / PI;
    AnglePitch = atan2(AccX, sqrt(AccY * AccY + AccZ * AccZ)) * 180 / PI;
}

void SUVO_MPU6050::begin(float AccXbias, float AccYbias, float AccZbias) {
    AccXerror = AccXbias;
    AccYerror = AccYbias;
    AccZerror = AccZbias;

    Wire.begin();
    Wire.setClock(400000);
    delay(250);

    // Wake up MPU6050
    Wire.beginTransmission(0x68);
    Wire.write(0x6B);
    Wire.write(0x00);
    Wire.endTransmission();

    // LPF
    Wire.beginTransmission(0x68);
    Wire.write(0x1A);
    Wire.write(0x05);
    Wire.endTransmission();

    // Gyro ±500°/s
    Wire.beginTransmission(0x68);
    Wire.write(0x1B);
    Wire.write(0x08);
    Wire.endTransmission();

    // Acc ±8g
    Wire.beginTransmission(0x68);
    Wire.write(0x1C);
    Wire.write(0x10);
    Wire.endTransmission();

    // Calibration
    LoopTimer = micros();
    for (int i = 0; i < 500; i++) {
        gyro_signals();
        RateCalibrationRoll += RateRoll;
        RateCalibrationPitch += RatePitch;
        RateCalibrationYaw += RateYaw;
        while (micros() - LoopTimer < 4000);
        LoopTimer = micros();
    }
    RateCalibrationRoll /= 500;
    RateCalibrationPitch /= 500;
    RateCalibrationYaw /= 500;

    LoopTimer = micros();
}

GyroAngles SUVO_MPU6050::getRollPitch() {
    gyro_signals();
    RateRoll -= RateCalibrationRoll;
    RatePitch -= RateCalibrationPitch;
    RateYaw -= RateCalibrationYaw;
    kalman_1d(KalmanAngleRoll, KalmanUncertaintyAngleRoll, RateRoll, AngleRoll);
    kalman_1d(KalmanAnglePitch, KalmanUncertaintyAnglePitch, RatePitch, AnglePitch);
    GyroAngles angles = { KalmanAngleRoll, KalmanAnglePitch };
    while (micros() - LoopTimer < 4000);
    LoopTimer = micros();
    return angles;
}

GyroRawData SUVO_MPU6050::getRawData() {
    gyro_signals();
    RateRoll -= RateCalibrationRoll;
    RatePitch -= RateCalibrationPitch;
    RateYaw -= RateCalibrationYaw;
	
    GyroRawData data = {RateRoll, RatePitch, RateYaw, AccX, AccY, AccZ};
    return data;
}
