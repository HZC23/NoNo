#include "hardware.h"
#include "robot.h"
#include "logger.h"
#include "comms.h"
#include "battery_utils.h"
#include "led_logic.h"

static const uint32_t COLOR_RED    = Adafruit_NeoPixel::Color(255, 0, 0);
static const uint32_t COLOR_GREEN  = Adafruit_NeoPixel::Color(0, 255, 0);
static const uint32_t COLOR_BLUE   = Adafruit_NeoPixel::Color(0, 0, 255);
static const uint32_t COLOR_ORANGE = Adafruit_NeoPixel::Color(255, 100, 0);
static const uint32_t COLOR_WHITE  = Adafruit_NeoPixel::Color(255, 255, 255);
static const uint32_t COLOR_PURPLE = Adafruit_NeoPixel::Color(128, 0, 128);
static const uint32_t COLOR_OFF    = 0;

void led_fx_init() {
    LOG_INFO("LED FX: Starting NeoPixel initialization on pin %d with %d LEDs", NEOPIXEL_PIN, NEOPIXEL_COUNT);
    pixels.begin();
    pixels.setBrightness(100); 
    pixels.clear();
    pixels.show();
}

void led_fx_off() {
    pixels.clear();
    pixels.show();
}

void led_fx_set_all(uint8_t r, uint8_t g, uint8_t b) {
    uint32_t color = pixels.Color(r, g, b);
    for(int i=0; i < NEOPIXEL_COUNT; i++) {
        pixels.setPixelColor(i, color);
    }
    pixels.show();
}

static void effect_rainbow_all() {
    for (int i = 0; i < NEOPIXEL_COUNT; i++) {
        uint16_t hue = ((i * 65536 / NEOPIXEL_COUNT) + (millis() * 40)) % 65536;
        pixels.setPixelColor(i, pixels.gamma32(pixels.ColorHSV(hue, 255, 255)));
    }
}

// --- Diagnostic par port serie (led:test, led:R,G,B, led:auto) ---

enum LedOverride { LED_AUTO, LED_FIXED, LED_TEST };
static LedOverride ledOverride = LED_AUTO;
static uint32_t ledTestStart = 0;
static int ledTestStep = -1;
static uint32_t ledFixedColor = 0;

void led_fx_command(const char* arg) {
    int r, g, b;
    if (arg != nullptr && strcasecmp(arg, "test") == 0) {
        ledOverride = LED_TEST;
        ledTestStart = millis();
        ledTestStep = -1;
        LOG_INFO("LED test : broche GPIO%d, %d LED, rouge/vert/bleu une par une", NEOPIXEL_PIN, NEOPIXEL_COUNT);
    } else if (arg != nullptr && sscanf(arg, "%d,%d,%d", &r, &g, &b) == 3) {
        ledOverride = LED_FIXED;
        ledFixedColor = pixels.Color(constrain(r, 0, 255), constrain(g, 0, 255), constrain(b, 0, 255));
        LOG_INFO("LED : couleur fixe %d,%d,%d (led:auto pour revenir)", r, g, b);
    } else if (arg != nullptr && strcasecmp(arg, "auto") == 0) {
        ledOverride = LED_AUTO;
        LOG_INFO("LED : mode automatique");
    } else {
        LOG_WARN("Syntaxe : led:test, led:R,G,B ou led:auto");
    }
}

static void led_fx_draw_override() {
    pixels.clear();
    if (ledOverride == LED_FIXED) {
        for (int i = 0; i < NEOPIXEL_COUNT; i++) pixels.setPixelColor(i, ledFixedColor);
    } else {
        static const char* const names[] = {"ROUGE", "VERT", "BLEU"};
        const uint32_t colors[] = {COLOR_RED, COLOR_GREEN, COLOR_BLUE};
        int step = (millis() - ledTestStart) / 700;
        if (step >= NEOPIXEL_COUNT * 3) {
            ledOverride = LED_AUTO;
            LOG_INFO("LED test termine");
        } else {
            if (step != ledTestStep) {
                ledTestStep = step;
                LOG_INFO("LED %d/%d : %s", step / 3 + 1, NEOPIXEL_COUNT, names[step % 3]);
            }
            pixels.setPixelColor(step / 3, colors[step % 3]);
        }
    }
}

// --- Tache d'affichage (50 images par seconde) ---

extern Robot robot;

static void readRobot(LedInput& in) {
    // Si le mutex est pris, on garde l'image precedente : l'animation continue
    if (xSemaphoreTake(robotMutex, pdMS_TO_TICKS(5)) != pdTRUE) return;
    in.state           = robot.currentState;
    in.autonomous      = robot.currentNavMode == AUTONOMOUS_CONTROL;
    in.batteryCritical = robot.batteryIsCritical;
    in.batteryLow      = robot.batteryIsLow;
    in.batteryPercent  = robot.batteryPercent;
    in.stuck           = robot.isStuckConfirmed;
    in.motorPower      = robot.motorPowerOn;
    in.gamepadMissing  = robot.activeCommMode == COMM_MODE_XBOX && !xboxController.isConnected();
    in.laserFault      = !robot.laserInitialized || robot.laserStale;
    in.obstacle        = robot.obstacleDetectedByLaser || (robot.dusm > 0 && robot.dusm < 15);
    in.headlight       = robot.headlightOn;
    in.sentryTracking  = robot.sentryState == SENTRY_TRACKING;
    in.sentryAlarm     = robot.currentState == SENTRY_MODE && robot.sentryState == SENTRY_ALARM;
    in.pwmA            = (int)robot.currentPwmA;
    in.pwmB            = (int)robot.currentPwmB;
    in.showSpeed       = (int32_t)(robot.speedGaugeUntil - millis()) > 0;
    in.speed           = robot.targetSpeed;
    xSemaphoreGive(robotMutex);
}

static void ledTask(void*) {
    LedInput in;
    LedColor frame[NEOPIXEL_COUNT];
    uint32_t shown[NEOPIXEL_COUNT] = {0};
    uint32_t lastShow = 0;
    int brightness = -1;
    TickType_t wake = xTaskGetTickCount();

    while (true) {
        readRobot(in);

        bool changed = false;
        if (robot.ledBrightness != brightness) {
            brightness = robot.ledBrightness;
            pixels.setBrightness(brightness);
            changed = true;
        }

        if (ledOverride != LED_AUTO) {
            led_fx_draw_override();
        } else {
            ledRender(in, millis(), frame);
            for (int i = 0; i < NEOPIXEL_COUNT; i++) {
                pixels.setPixelColor(i, pixels.Color(frame[i].r, frame[i].g, frame[i].b));
            }
        }
        for (int i = 0; i < NEOPIXEL_COUNT; i++) {
            if (pixels.getPixelColor(i) != shown[i]) { shown[i] = pixels.getPixelColor(i); changed = true; }
        }
        // N'envoie que si l'image change ; rappel chaque seconde contre les parasites
        if (changed || millis() - lastShow > 1000) {
            pixels.show();
            lastShow = millis();
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    }
}

void led_fx_start_task() {
    xTaskCreatePinnedToCore(ledTask, "LedTask", 4096, NULL, 2, NULL, 0);
}

// Legacy blocking version (only call from setup BEFORE tasks start)
void led_fx_startup_test() {
    LOG_INFO("LED FX: Starting enhanced LED startup sequence...");
    
    // 1. Mode LED Test (Blue then Purple)
    pixels.clear();
    pixels.setPixelColor(1, COLOR_BLUE); pixels.show(); vTaskDelay(pdMS_TO_TICKS(300));
    pixels.setPixelColor(1, COLOR_PURPLE); pixels.show(); vTaskDelay(pdMS_TO_TICKS(300));
    
    // 2. Battery LED Test (Red -> Orange -> Green)
    pixels.clear();
    pixels.setPixelColor(2, COLOR_RED);    pixels.show(); vTaskDelay(pdMS_TO_TICKS(200));
    pixels.setPixelColor(2, COLOR_ORANGE); pixels.show(); vTaskDelay(pdMS_TO_TICKS(200));
    pixels.setPixelColor(2, COLOR_GREEN);  pixels.show(); vTaskDelay(pdMS_TO_TICKS(200));

    // 3. Activity LED Test (two white pulses)
    for (int i = 0; i < 2; i++) {
        pixels.setPixelColor(3, COLOR_WHITE); pixels.show(); vTaskDelay(pdMS_TO_TICKS(100));
        pixels.setPixelColor(3, COLOR_OFF);   pixels.show(); vTaskDelay(pdMS_TO_TICKS(100));
    }

    // 4. Final Rainbow Wipe (800 ms)
    unsigned long start = millis();
    while (millis() - start < 800) {
        effect_rainbow_all();
        pixels.show();
        vTaskDelay(pdMS_TO_TICKS(20)); // yield to IDLE task — avoids WDT in single-task setup
    }
    
    led_fx_off();
    LOG_INFO("LED FX: Startup sequence complete.");
}

