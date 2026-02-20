#include "MPU6050_ESP32_Mahony.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_ADDR 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
MPU6050_ESP32_Mahony imu;

// Timing
unsigned long imuTimer = 0;
unsigned long oledTimer = 0;
unsigned long serialTimer = 0;

float roll, pitch, yaw;

void setup() {
    Serial.begin(115200);

    // IMU
    if (!imu.begin(21, 22, 400000)) {
        Serial.println("MPU6050 not found!");
        while (1);
    }

    imu.setGains(0.2f, 0.0f);   // Smooth slow motion (good for EQ)

    // OLED
    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        Serial.println("OLED failed");
        while (1);
    }

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.display();

    Serial.println("System Ready");
}

void loop() {

    unsigned long now = micros();

    // -------- IMU UPDATE (200 Hz) --------
    if (now - imuTimer >= 5000) {
        imuTimer += 5000;

        imu.update();

        roll  = imu.getRoll();
        pitch = imu.getPitch();
        yaw   = imu.getYaw();
    }

    // -------- OLED UPDATE (25 Hz) --------
    if (millis() - oledTimer >= 40) {
        oledTimer = millis();

        display.clearDisplay();

        display.setCursor(0, 0);
        display.print("ROLL : ");
        display.print(roll, 1);

        display.setCursor(0, 10);
        display.print("PITCH: ");
        display.print(pitch, 1);

        display.setCursor(0, 20);
        display.print("YAW  : ");
        display.print(yaw, 1);

        display.display();
    }

    // -------- SERIAL PRINT (10 Hz) --------
    if (millis() - serialTimer >= 100) {
        serialTimer = millis();

        Serial.print("Roll: ");
        Serial.print(roll, 2);
        Serial.print("  Pitch: ");
        Serial.print(pitch, 2);
        Serial.print("  Yaw: ");
        Serial.println(yaw, 2);
    }
}