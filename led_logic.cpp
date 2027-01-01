#include "led_logic.h"

static_assert(NEOPIXEL_COUNT == 4, "Les roles des LED supposent 4 LED");

namespace {

const LedColor OFF     = {0, 0, 0};
const LedColor RED     = {255, 0, 0};
const LedColor GREEN   = {0, 255, 0};
const LedColor BLUE    = {0, 0, 255};
const LedColor YELLOW  = {255, 180, 0};
const LedColor ORANGE  = {255, 80, 0};
const LedColor WHITE   = {255, 255, 255};
const LedColor PURPLE  = {140, 0, 200};
const LedColor CYAN    = {0, 200, 200};
const LedColor MAGENTA = {255, 0, 180};

LedColor dim(LedColor c, uint32_t level) {   // level 0..255
    return {(uint8_t)(c.r * level / 255), (uint8_t)(c.g * level / 255), (uint8_t)(c.b * level / 255)};
}

bool blink(uint32_t now, uint32_t period) { return now % period < period / 2; }

// Respiration : triangle au carre, plus douce a l'oeil qu'une sinusoide
uint32_t breath(uint32_t now, uint32_t period) {
    uint32_t t = now % period, half = period / 2;
    uint32_t x = (t < half ? t : period - t) * 255 / half;
    return 12 + x * x * 243 / (255 * 255);
}

void fill(LedColor out[], LedColor c) {
    for (int i = 0; i < NEOPIXEL_COUNT; i++) out[i] = c;
}

// Point qui va et vient, avec une courte trainee
void scanner(LedColor out[], LedColor c, uint32_t now, uint32_t stepMs) {
    int step = (now / stepMs) % (2 * NEOPIXEL_COUNT - 2);
    int pos = step < NEOPIXEL_COUNT ? step : 2 * NEOPIXEL_COUNT - 2 - step;
    for (int i = 0; i < NEOPIXEL_COUNT; i++) {
        int d = i > pos ? i - pos : pos - i;
        out[i] = d == 0 ? c : (d == 1 ? dim(c, 40) : OFF);
    }
}

LedColor wheel(uint8_t h) {
    if (h < 85)  return {(uint8_t)(255 - h * 3), (uint8_t)(h * 3), 0};
    if (h < 170) { h -= 85; return {0, (uint8_t)(255 - h * 3), (uint8_t)(h * 3)}; }
    h -= 170;
    return {(uint8_t)(h * 3), 0, (uint8_t)(255 - h * 3)};
}

LedColor systemLed(const LedInput& in, uint32_t now) {
    if (!in.motorPower)    return blink(now, 1000) ? YELLOW : OFF;
    if (in.laserFault)     return blink(now, 600) ? MAGENTA : OFF;
    if (in.gamepadMissing) return dim(BLUE, breath(now, 1600));
    return dim(GREEN, breath(now, 3000));
}

LedColor batteryLed(const LedInput& in, uint32_t now) {
    if (in.batteryLow) return blink(now, 1200) ? ORANGE : dim(ORANGE, 40);
    int p = in.batteryPercent < 0 ? 0 : (in.batteryPercent > 100 ? 100 : in.batteryPercent);
    // vert (plein) vers jaune (a moitie) puis orange
    if (p >= 50) return {(uint8_t)((100 - p) * 255 / 50), 255, 0};
    return {255, (uint8_t)(80 + p * 175 / 50), 0};
}

LedColor activityLed(const LedInput& in, uint32_t now) {
    if (in.obstacle) return blink(now, 240) ? WHITE : OFF;
    if (in.state == CHECKING_GROUND) return CYAN;
    if (in.pwmA > 0 && in.pwmB > 0) return GREEN;
    if (in.pwmA < 0 && in.pwmB < 0) return RED;
    if (in.pwmA != 0 || in.pwmB != 0) return blink(now, 400) ? YELLOW : OFF;
    return in.headlight ? dim(WHITE, 60) : OFF;
}

} // namespace

void ledRender(const LedInput& in, uint32_t now, LedColor out[NEOPIXEL_COUNT]) {
    // Alertes sur les 4 LED, de la plus grave a la moins grave
    if (in.batteryCritical) { fill(out, blink(now, 1000) ? RED : OFF); return; }
    if (in.state == EMERGENCY_EVASION || in.state == STUCK || in.stuck) {
        fill(out, blink(now, 200) ? WHITE : RED);
        return;
    }
    if (in.state == CLIFF_DETECTED) { fill(out, blink(now, 400) ? ORANGE : OFF); return; }
    if (in.sentryAlarm) {
        bool phase = blink(now, 240);
        for (int i = 0; i < NEOPIXEL_COUNT; i++) out[i] = ((i < NEOPIXEL_COUNT / 2) == phase) ? RED : BLUE;
        return;
    }
    if (in.state == CALIBRATING_COMPASS) {
        for (int i = 0; i < NEOPIXEL_COUNT; i++) out[i] = wheel((uint8_t)(now / 8 + i * 64));
        return;
    }
    if (in.showSpeed) {
        int level = in.speed * NEOPIXEL_COUNT;   // 0 .. 255 * 4
        for (int i = 0; i < NEOPIXEL_COUNT; i++) {
            int part = level - i * 255;
            out[i] = part <= 0 ? OFF : dim(CYAN, part >= 255 ? 255 : part);
        }
        return;
    }
    if (in.state == SMART_AVOIDANCE || in.state == OBSTACLE_AVOIDANCE) { scanner(out, RED, now, 90); return; }
    if (in.state == SENTRY_MODE) {
        if (in.sentryTracking) scanner(out, ORANGE, now, 90);
        else scanner(out, dim(CYAN, 90), now, 250);
        return;
    }

    // Fonctionnement normal : un role par LED
    out[0] = systemLed(in, now);
    out[1] = in.autonomous ? PURPLE : BLUE;
    out[2] = batteryLed(in, now);
    out[3] = activityLed(in, now);
}
