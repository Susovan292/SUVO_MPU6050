#ifndef SUVO_MPU6050_H
#define SUVO_MPU6050_H

#include <Arduino.h>
#include <Wire.h>

struct GyroAngles {
    float roll;
    float pitch;
};

struct GyroRawData {
    float gx;
    float gy;
    float gz;
    float ax;
    float ay;
    float az;
};

class SUVO_MPU6050 {
public:
    SUVO_MPU6050();
    void begin(float AccXbias = 0.0, float AccYbias = 0.0, float AccZbias = 0.0);
    GyroAngles getRollPitch();
    GyroRawData getRawData();

private:
    // Gyro variables
    float RateRoll, RatePitch, RateYaw;
    float RateCalibrationRoll, RateCalibrationPitch, RateCalibrationYaw;

    // Accelerometer variables
    float AccX, AccY, AccZ;
    float AngleRoll, AnglePitch;

    // Accelerometer bias
    float AccXerror, AccYerror, AccZerror;

    // Kalman variables
    float KalmanAngleRoll, KalmanUncertaintyAngleRoll;
    float KalmanAnglePitch, KalmanUncertaintyAnglePitch;

    // Timing
    uint32_t LoopTimer;

    // Internal functions
    void kalman_1d(float &KalmanState, float &KalmanUncertainty, float KalmanInput, float KalmanMeasurement);
    void gyro_signals();
};

#endif
