#include "MPU6050_ESP32_Mahony.h"

#define MPU_ADDR 0x68

MPU6050_ESP32_Mahony::MPU6050_ESP32_Mahony(TwoWire &w) {
    _wire = &w;
}

bool MPU6050_ESP32_Mahony::begin(int sda, int scl, uint32_t freq) {
    _wire->begin(sda, scl, freq);

    _wire->beginTransmission(MPU_ADDR);
    _wire->write(0x6B);
    _wire->write(0x00);
    if (_wire->endTransmission() != 0) return false;

    lastUpdate = micros();
    return true;
}

void MPU6050_ESP32_Mahony::readMPU() {
    _wire->beginTransmission(MPU_ADDR);
    _wire->write(0x3B);
    _wire->endTransmission(false);
    _wire->requestFrom(MPU_ADDR, 14);

    ax = (_wire->read() << 8) | _wire->read();
    ay = (_wire->read() << 8) | _wire->read();
    az = (_wire->read() << 8) | _wire->read();

    _wire->read(); _wire->read(); // skip temp

    gx = (_wire->read() << 8) | _wire->read();
    gy = (_wire->read() << 8) | _wire->read();
    gz = (_wire->read() << 8) | _wire->read();
}

void MPU6050_ESP32_Mahony::update() {
    readMPU();

    unsigned long now = micros();
    float dt = (now - lastUpdate) * 1e-6f;
    lastUpdate = now;

    computeMahony(dt);
}

void MPU6050_ESP32_Mahony::computeMahony(float dt) {

    float gx_r = gx * DEG_TO_RAD / 131.0f;
    float gy_r = gy * DEG_TO_RAD / 131.0f;
    float gz_r = gz * DEG_TO_RAD / 131.0f;

    float axf = ax;
    float ayf = ay;
    float azf = az;

    float norm = sqrt(axf*axf + ayf*ayf + azf*azf);
    if (norm == 0.0f) return;

    axf /= norm;
    ayf /= norm;
    azf /= norm;

    float vx = 2.0f*(q1*q3 - q0*q2);
    float vy = 2.0f*(q0*q1 + q2*q3);
    float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

    float ex = (ayf*vz - azf*vy);
    float ey = (azf*vx - axf*vz);
    float ez = (axf*vy - ayf*vx);

    integralFBx += twoKi * ex * dt;
    integralFBy += twoKi * ey * dt;
    integralFBz += twoKi * ez * dt;

    gx_r += twoKp * ex + integralFBx;
    gy_r += twoKp * ey + integralFBy;
    gz_r += twoKp * ez + integralFBz;

    gx_r *= 0.5f * dt;
    gy_r *= 0.5f * dt;
    gz_r *= 0.5f * dt;

    float qa = q0;
    float qb = q1;
    float qc = q2;

    q0 += (-qb * gx_r - qc * gy_r - q3 * gz_r);
    q1 += ( qa * gx_r + qc * gz_r - q3 * gy_r);
    q2 += ( qa * gy_r - qb * gz_r + q3 * gx_r);
    q3 += ( qa * gz_r + qb * gy_r - qc * gx_r);

    norm = sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    q0 /= norm;
    q1 /= norm;
    q2 /= norm;
    q3 /= norm;
}

float MPU6050_ESP32_Mahony::getRoll() {

    float roll = atan2(2*(q0*q1 + q2*q3),
                       1 - 2*(q1*q1 + q2*q2)) * RAD_TO_DEG;

    if (roll < 0.0f)
        roll += 360.0f;

    return roll;
}

float MPU6050_ESP32_Mahony::getPitch() {
    return asin(2*(q0*q2 - q3*q1)) * RAD_TO_DEG;
}

float MPU6050_ESP32_Mahony::getYaw() {

    float yaw = atan2(2*(q0*q3 + q1*q2),
                      1 - 2*(q2*q2 + q3*q3)) * RAD_TO_DEG;

    if (yaw < 0.0f)
        yaw += 360.0f;

    return yaw;
}

void MPU6050_ESP32_Mahony::setGains(float kp, float ki) {
    twoKp = 2.0f * kp;
    twoKi = 2.0f * ki;
}
