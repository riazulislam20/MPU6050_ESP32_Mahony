# MPU6050_ESP32_Mahony

ESP32-optimized MPU6050 library using Mahony quaternion sensor fusion.

## Features

- Quaternion-based orientation
- No gimbal lock
- Stable roll and pitch (gravity corrected)
- Yaw output (relative, may drift)
- Roll & Yaw output in 0–360° scale
- 400kHz I2C support
- Designed specifically for ESP32

---

## Installation

### Method 1: Install from ZIP

1. Download repository ZIP
2. Arduino IDE → Sketch → Include Library → Add ZIP Library
3. Select downloaded file

### Method 2: Manual Install

Place folder inside:
Documents/Arduino/libraries/


---

## Basic Usage

```cpp
#include <MPU6050_ESP32_Mahony.h>

MPU6050_ESP32_Mahony imu;

void setup() {
    Serial.begin(115200);
    imu.begin(21, 22, 400000);
}

void loop() {
    imu.update();

    Serial.print("Roll: ");
    Serial.println(imu.getRoll());
}