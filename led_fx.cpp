#include "hardware.h"
#include "robot.h"
#include "logger.h"
#include <math.h>

// Color Constants
const uint32_t COLOR_OFF = 0;
const uint32_t COLOR_RED = pixels.Color(255, 0, 0);
const uint32_t COLOR_GREEN = pixels.Color(0, 255, 0);
const uint32_t COLOR_BLUE = pixels.Color(0, 0, 255);
const uint32_t COLOR_YELLOW = pixels.Color(255, 255, 0);
const uint32_t COLOR_ORANGE = pixels.Color(255, 100, 0);
const uint32_t COLOR_WHITE = pixels.Color(255, 255, 255);
const uint32_t COLOR_PURPLE = pixels.Color(128, 0, 128);
const uint32_t COLOR_CYAN = pixels.Color(0, 255, 255);
const uint32_t COLOR_MAGENTA = pixels.Color(255, 0, 255);

// Internal state for animations
static unsigned long last_anim_tick = 0;
static int scanner_pos = 0;
static int scanner_dir = 1;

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

// --- Animation Helpers ---

void effect_breathing(int led_idx, uint32_t base_color, float speed = 2000.0) {
    float breath = (sin(millis() / speed * 2 * PI) + 1) / 2;
    uint8_t r = (base_color >> 16) & 0xFF;
    uint8_t g = (base_color >> 8) & 0xFF;
    uint8_t b = base_color & 0xFF;
    pixels.setPixelColor(led_idx, pixels.Color(r * breath, g * breath, b * breath));
}

void effect_flashing(int led_idx, uint32_t color1, uint32_t color2, int period) {
    uint32_t color = (millis() % period < period / 2) ? color1 : color2;
    pixels.setPixelColor(led_idx, color);
}

void effect_scanner_all(uint32_t color, int speed_ms) {
    if (millis() - last_anim_tick > speed_ms) {
        scanner_pos += scanner_dir;
        if (scanner_pos >= NEOPIXEL_COUNT - 1 || scanner_pos <= 0) {
            scanner_dir *= -1;
        }
        last_anim_tick = millis();
    }
    pixels.clear();
    pixels.setPixelColor(scanner_pos, color);
}

void effect_rainbow_all() {
    for(int i=0; i<NEOPIXEL_COUNT; i++) {
        uint16_t hue = (((i * 65536 / NEOPIXEL_COUNT) + (millis()/10)) % 65536);
        pixels.setPixelColor(i, pixels.gamma32(pixels.ColorHSV(hue, 255, 255)));
    }
}

// --- Individual LED Handlers ---

// LED 0: System Heartbeat / Global Status
void update_led_system(const Robot& robot) {
    if (robot.batteryIsCritical || robot.isStuckConfirmed) {
        effect_flashing(0, COLOR_RED, COLOR_OFF, 200);
    } else if (robot.currentState == CLIFF_DETECTED) {
        effect_flashing(0, COLOR_ORANGE, COLOR_OFF, 400);
    } else {
        // Heartbeat green
        effect_breathing(0, COLOR_GREEN, 3000.0);
    }
}

// LED 1: Navigation Mode
void update_led_mode(const Robot& robot) {
    switch (robot.currentNavMode) {
        case MANUAL_CONTROL:
            pixels.setPixelColor(1, COLOR_BLUE);
            break;
        case AUTONOMOUS_CONTROL:
            if (robot.currentState == SENTRY_MODE) {
                pixels.setPixelColor(1, COLOR_CYAN);
            } else {
                pixels.setPixelColor(1, COLOR_PURPLE);
            }
            break;
        default:
            pixels.setPixelColor(1, COLOR_OFF);
            break;
    }
}

// LED 2: Battery Status
void update_led_battery(const Robot& robot) {
    if (robot.batteryIsCritical) {
        effect_flashing(2, COLOR_RED, COLOR_OFF, 400);
    } else if (robot.batteryIsLow) {
        pixels.setPixelColor(2, COLOR_ORANGE);
    } else {
        pixels.setPixelColor(2, COLOR_GREEN);
    }
}

// LED 3: Activity / Movement / Sensors
void update_led_activity(const Robot& robot) {
    // Flash white if an obstacle is very close
    if (robot.obstacleDetectedByLaser || (robot.dusm > 0 && robot.dusm < 15)) {
        effect_flashing(3, COLOR_WHITE, COLOR_OFF, 200);
        return;
    }

    switch (robot.currentState) {
        case IDLE:
            pixels.setPixelColor(3, COLOR_OFF);
            break;
        case MOVING_FORWARD:
        case FOLLOW_HEADING:
        case MAINTAIN_HEADING:
        case SMART_AVOIDANCE:
            pixels.setPixelColor(3, COLOR_GREEN);
            break;
        case MOVING_BACKWARD:
        case BACKING_UP_OBSTACLE:
            pixels.setPixelColor(3, COLOR_RED);
            break;
        case TURNING_LEFT:
        case TURNING_RIGHT:
        case SMART_TURNING:
            pixels.setPixelColor(3, COLOR_YELLOW);
            break;
        case SCANNING_FOR_PATH:
        case WAITING_FOR_TURRET:
            pixels.setPixelColor(3, COLOR_BLUE);
            break;
        default:
            pixels.setPixelColor(3, COLOR_OFF);
            break;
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
    pixels.show();
}

// --- Main Update Function ---

void led_fx_update(const Robot& robot) {
    static unsigned long last_update = 0;
    const int update_interval = 40; 

    if (millis() - last_update < update_interval) {
        return;
    }
    last_update = millis();

    if (ledOverride != LED_AUTO) {
        led_fx_draw_override();
        return;
    }

    // 1. Check for High-Priority Global Events (Full LED Combinations)
    
    // Priority 1: Emergency / Impact / Stuck
    if (robot.currentState == EMERGENCY_EVASION || robot.isStuckConfirmed) {
        uint32_t flash_color = (millis() % 200 < 100) ? COLOR_WHITE : COLOR_RED;
        for(int i=0; i<NEOPIXEL_COUNT; i++) pixels.setPixelColor(i, flash_color);
        pixels.show();
        return;
    }
    
    // Priority 2: Cliff detected
    if (robot.currentState == CLIFF_DETECTED) {
        uint32_t flash_color = (millis() % 400 < 200) ? COLOR_ORANGE : COLOR_OFF;
        for(int i=0; i<NEOPIXEL_COUNT; i++) pixels.setPixelColor(i, flash_color);
        pixels.show();
        return;
    }

    // Priority 3: Calibration
    if (robot.currentState == CALIBRATING_COMPASS) {
        effect_rainbow_all();
        pixels.show();
        return;
    }

    // Priority 4: Obstacle Avoidance Scan
    if (robot.currentState == OBSTACLE_AVOIDANCE || robot.currentState == SMART_AVOIDANCE) {
        effect_scanner_all(COLOR_RED, 80);
        pixels.show();
        return;
    }

    // 2. Standard Mode: Individual LED roles
    pixels.clear();
    update_led_system(robot);
    update_led_mode(robot);
    update_led_battery(robot);
    update_led_activity(robot);
    
    pixels.show();
}

// ============================================================
// STARTUP LED TEST — Non-blocking state machine
//
// Call led_fx_startup_test_tick() every loop tick from setup().
// Returns true once the sequence is complete, allowing setup()
// to proceed without calling delay() at all.
// ============================================================
static uint8_t  startupStep      = 0;
static uint32_t startupStepStart = 0;

bool led_fx_startup_test_tick() {
    unsigned long now = millis();

    switch (startupStep) {
        // Step 0: Mode LED test — BLUE
        case 0:
            pixels.clear();
            pixels.setPixelColor(1, COLOR_BLUE);
            pixels.show();
            startupStepStart = now;
            startupStep++;
            break;
        case 1:
            if (now - startupStepStart >= 300) startupStep++;
            break;

        // Step 2: Mode LED test — PURPLE
        case 2:
            pixels.clear();
            pixels.setPixelColor(1, COLOR_PURPLE);
            pixels.show();
            startupStepStart = now;
            startupStep++;
            break;
        case 3:
            if (now - startupStepStart >= 300) startupStep++;
            break;

        // Step 4: Battery LED RED
        case 4:
            pixels.clear();
            pixels.setPixelColor(2, COLOR_RED);
            pixels.show();
            startupStepStart = now;
            startupStep++;
            break;
        case 5:
            if (now - startupStepStart >= 200) startupStep++;
            break;

        // Step 6: Battery LED ORANGE
        case 6:
            pixels.setPixelColor(2, COLOR_ORANGE);
            pixels.show();
            startupStepStart = now;
            startupStep++;
            break;
        case 7:
            if (now - startupStepStart >= 200) startupStep++;
            break;

        // Step 8: Battery LED GREEN
        case 8:
            pixels.setPixelColor(2, COLOR_GREEN);
            pixels.show();
            startupStepStart = now;
            startupStep++;
            break;
        case 9:
            if (now - startupStepStart >= 200) startupStep++;
            break;

        // Step 10: Activity LED — three blinks
        case 10:
            pixels.clear();
            pixels.setPixelColor(3, COLOR_WHITE);
            pixels.show();
            startupStepStart = now;
            startupStep++;
            break;
        case 11:
            if (now - startupStepStart >= 80) { startupStep++; }
            break;
        case 12:
            pixels.setPixelColor(3, COLOR_OFF);
            pixels.show();
            startupStepStart = now;
            startupStep++;
            break;
        case 13:
            if (now - startupStepStart >= 80) { startupStep = 10; startupStep = 14; } // only 1 pulse for speed
            break;
        case 14:
            if (now - startupStepStart >= 80) startupStep++;
            break;

        // Step 15: Rainbow sweep for 800 ms
        case 15:
            startupStepStart = now;
            startupStep++;
            break;
        case 16:
            effect_rainbow_all();
            pixels.show();
            if (now - startupStepStart >= 800) startupStep++;
            break;

        // Step 17: Done — clear LEDs
        case 17:
            led_fx_off();
            LOG_INFO("LED FX: Startup sequence complete (non-blocking).");
            startupStep++;   // Advance past the final state
            return true;     // Signal: done

        default:
            return true;     // Already finished
    }
    return false; // Still running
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

