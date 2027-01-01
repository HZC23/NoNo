#ifndef LED_LOGIC_H
#define LED_LOGIC_H

#include <stdint.h>
#include "config.h"

// Calcul des couleurs des 4 LED, sans acces au materiel (testable sur PC).
struct LedInput {
    RobotState state = IDLE;
    bool autonomous = false;
    bool batteryCritical = false;
    bool batteryLow = false;
    int  batteryPercent = 100;
    bool stuck = false;
    bool motorPower = true;
    bool gamepadMissing = false;   // mode Xbox sans manette
    bool laserFault = false;
    bool obstacle = false;
    bool headlight = false;
    bool sentryTracking = false;
    bool sentryAlarm = false;
    int  pwmA = 0, pwmB = 0;
    bool showSpeed = false;        // jauge affichee apres un changement de vitesse
    int  speed = 0;                // 0..255
};

struct LedColor { uint8_t r, g, b; };

void ledRender(const LedInput& in, uint32_t now, LedColor out[NEOPIXEL_COUNT]);

#endif // LED_LOGIC_H
