#include "hardware.h"
#include "robot.h"
#include "config.h"

// ---------------------------------------------------------------------------
// BATTERY VOLTAGE — Circular moving average (20 samples)
//
// Warm-start: on the very first call the buffer is pre-filled with the
// first real ADC measurement instead of zeros.  This prevents the filter
// from reporting ~0 V during the first 20 ticks and triggering a false
// low-battery / critical-battery alert at boot.
// ---------------------------------------------------------------------------

static const int  BATTERY_READINGS_COUNT = 20;
static float      batteryReadings[BATTERY_READINGS_COUNT] = {0};
static int        readingsIndex  = 0;
static bool       initialized    = false; // True after the warm-start fill
static float      runningSum     = 0.0f;

/** Convert a single raw ADC reading to volts (voltage divider 10k / 28k). */
static float adcToVoltage(int raw) {
    // Divider factor = (R_top + R_bot) / R_bot = (18k+10k)/10k = 2.8
    return (raw * 3.3f / 4095.0f) * 2.8f;
}

float readBatteryVoltage() {
    int   rawReading     = analogRead(VBAT);
    float currentVoltage = adcToVoltage(rawReading);

    if (!initialized) {
        // Warm-start: fill the entire buffer with the first real measurement.
        // This means the filter is instantly stable and won't report 0 V.
        for (int i = 0; i < BATTERY_READINGS_COUNT; i++) {
            batteryReadings[i] = currentVoltage;
        }
        runningSum  = currentVoltage * BATTERY_READINGS_COUNT;
        readingsIndex = 0;
        initialized = true;
    }

    // Standard circular buffer update
    runningSum -= batteryReadings[readingsIndex]; // Remove oldest sample
    batteryReadings[readingsIndex] = currentVoltage;
    runningSum += currentVoltage;                 // Add newest sample

    readingsIndex = (readingsIndex + 1) % BATTERY_READINGS_COUNT;

    return runningSum / BATTERY_READINGS_COUNT;
}

// ---------------------------------------------------------------------------
// BATTERY PERCENTAGE
// Maps the filtered voltage to 0–100 % using per-chemistry thresholds.
// ---------------------------------------------------------------------------
int readBatteryPercentage() {
    float voltage    = readBatteryVoltage();
    float minVoltage, maxVoltage;

    #if SELECTED_BATTERY_TYPE == BATTERY_TYPE_LIPO
        minVoltage = LIPO_MIN_VOLTAGE;
        maxVoltage = LIPO_MAX_VOLTAGE;
    #else // Default: NiMH
        minVoltage = NIMH_MIN_VOLTAGE;
        maxVoltage = NIMH_MAX_VOLTAGE;
    #endif

    if (voltage <= minVoltage) return 0;
    if (voltage >= maxVoltage) return 100;

    return (int)(((voltage - minVoltage) / (maxVoltage - minVoltage)) * 100.0f);
}

