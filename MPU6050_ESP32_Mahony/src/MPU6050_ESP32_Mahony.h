#ifndef MPU6050_ESP32_MAHONY_H
#define MPU6050_ESP32_MAHONY_H

#include <Arduino.h>
#include <Wire.h>

class MPU6050_ESP32_Mahony {
public:
    MPU6050_ESP32_Mahony(TwoWire &w = Wire);

    bool begin(int sda = 21, int scl = 22, uint32_t freq = 400000);
    void update();

    float getRoll();    // degrees
    float getPitch();   // degrees
    float getYaw();     // degrees (relative, will drift)

    void setGains(float kp, float ki);

private:
    TwoWire* _wire;

    // Raw data
    int16_t ax, ay, az;
    int16_t gx, gy, gz;

    // Quaternion
    float q0 = 1.0f;
    float q1 = 0.0f;
    float q2 = 0.0f;
    float q3 = 0.0f;

    // Mahony filter parameters
    float twoKp = 2.0f * 1.0f;
    float twoKi = 2.0f * 0.0f;

    float integralFBx = 0.0f;
    float integralFBy = 0.0f;
    float integralFBz = 0.0f;

    unsigned long lastUpdate = 0;

    void readMPU();
    void computeMahony(float dt);
};

#endif
