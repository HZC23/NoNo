#ifndef HARDWARE_H
#define HARDWARE_H

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SdFat.h>
#include "motor_driver.h"
#include <Esp32Servo.h>
#include <LSM303.h>
#include <VL53L1X.h>
#include <DFRobot_RGBLCD1602.h>
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>

// Forward Declaration
struct Robot;

// --- Tourelle Class Definition ---
class Tourelle {
private:
    Servo servoH;
    Servo servoV;
    int servoH_pin;
    int servoV_pin;
    bool attached = false;  // Track attachment state

public:
    Tourelle(int pinH, int pinV);
    void attach();
    void detach();
    void write(int angleH, int angleV);
    int getAngleHorizontal();
    int getAngleVertical();
    bool isAttached() const { return attached; }  // Check if servos are attached
};


// --- RTOS ---
extern SemaphoreHandle_t robotMutex;
extern SemaphoreHandle_t i2cMutex;

// --- BUMPER INTERRUPT ---
extern volatile bool bumperPressed;
extern volatile uint32_t lastBumperPressTime;  // Use uint32_t to match xTaskGetTickCountFromISR()
void IRAM_ATTR onBumperPress();

// --- ULTRASONIC INTERRUPT ---
extern volatile unsigned long echo_start_time;
extern volatile unsigned long echo_end_time;
extern volatile bool echo_received;
extern volatile bool is_measuring;
void IRAM_ATTR onEcho();


// --- HARDWARE OBJECTS (EXTERN) ---
extern Tb6612Motor motorA;
extern Tb6612Motor motorB;
extern Servo Servodirection;
extern Tourelle tourelle;
extern LSM303 *compass;
extern DFRobot_RGBLCD1602 *lcd;
extern VL53L1X *vl53;
extern Adafruit_NeoPixel pixels;
extern Preferences preferences;
extern SdFat sd;


// --- HARDWARE-RELATED FUNCTION PROTOTYPES ---

// General
void clearI2CBus();
int scanI2CBus();
void Arret();
void buzzerBeep(uint32_t freqHz, uint32_t durationMs);   // sans canal PWM : voir hardware.cpp
void buzzerOff();
bool runSelfTest(Robot& robot);
void updateBatteryStatus(Robot& robot);

// Compass
bool isNVSDataValid();
void saveCompassCalibration(const Robot& robot);
void loadCompassCalibration(Robot& robot);
void compass_init(Robot& robot);
float calculateHeading(float y, float x);
float calculateHeading(const LSM303& compass);
float getCalibratedHeading(Robot& robot);
void calibrateCompass(Robot& robot);
float getPitch(Robot& robot);
bool detectImpactOrStall(Robot& robot);

// LED FX
void led_fx_init();
void led_fx_startup_test();
void led_fx_update(const Robot& robot);
void led_fx_set_all(uint8_t r, uint8_t g, uint8_t b);
void led_fx_off();
void led_fx_command(const char* arg); // "test", "auto" ou "R,G,B"

// SD Utils
bool setupSDCard();
// Tire au hasard une ligne acceptee par fits() ; false si aucune
bool getRandomJokeFromSD(Robot& robot, const char* filename, char* buffer, size_t bufferSize,
                         bool (*fits)(const char*));
bool loadConfig(Robot& robot);
SdFat* get_sd_card();

// Sensor Task
void sensor_init();
void updateMotorSwitch(Robot& robot);
void sensor_update_task(Robot& robot);
void perception_update(Robot& robot);

// Headlight Control
void headlightOn();
void headlightOff();

// Turret Control
void updateTurret(Robot& robot);
void syncTurretWithSteering(int steeringAngle);
int setAckermannAngle(Robot& robot);

// LCD availability flag
extern bool lcdAvailable;

#endif // HARDWARE_H