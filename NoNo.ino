// --- INCLUDES ---
#include <Arduino.h>
#include <cmath>
#include "robot.h"
#include "logger.h"
#include "config.h"
#include "hardware.h"
#include "battery_utils.h"
#include "comms.h"
#include "fonctions_motrices.h"
#include "navigation.h"
#include "config_store.h"
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_idf_version.h>

// --- Global Robot Instance Definition ---
Robot robot;

// --- Task Prototypes ---
void controlTask(void* pvParameters);
void uiTelemetryTask(void* pvParameters);

// Si la tache moteurs se bloque 5 s, le robot redemarre : STBY retombe, moteurs coupes.
static void watchdogStart() {
#if ESP_IDF_VERSION_MAJOR >= 5
    esp_task_wdt_config_t cfg = {};
    cfg.timeout_ms = 5000;
    cfg.idle_core_mask = 1;
    cfg.trigger_panic = true;
    if (esp_task_wdt_reconfigure(&cfg) == ESP_ERR_INVALID_STATE) esp_task_wdt_init(&cfg);
#else
    esp_task_wdt_init(5, true);
#endif
    esp_task_wdt_add(NULL);
}

// Cause du dernier redemarrage, si ce n'etait pas voulu
static const char* abnormalReset() {
    switch (esp_reset_reason()) {
        case ESP_RST_BROWNOUT: return "Redemarrage :\nchute de tension";
        case ESP_RST_PANIC:    return "Redemarrage :\nplantage";
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:      return "Redemarrage :\nblocage";
        default:               return nullptr;
    }
}

// --- SETUP ---
void setup() {
    motorsInit();   // en premier : moteurs a l'arret des le demarrage
    autoLogInit();
    Serial.setRxBufferSize(4096); // un bloc cfg: colle d'un coup depasse les 256 octets par defaut
    Serial.begin(SERIAL_BAUD_RATE);
    logger_init(DEBUG_MODE ? LOG_LEVEL_DEBUG : LOG_LEVEL_INFO); // Initialize logger based on DEBUG_MODE
    LOG_INFO("--- NONO BOOTING ---");
    
    initializeRobot(robot); // Initialize robot state with default values
    robot.startTime = millis();

    pinMode(VBAT, INPUT);
    analogSetPinAttenuation(VBAT, ADC_11db); // Set attenuation for 0-3.3V range
    
    led_fx_init(); // Initialize LEDs early

    // Try to recover the I2C bus before initializing devices
    clearI2CBus();

    // Initialize I2C and LCD early for debugging the battery check.
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setTimeOut(10); // Set global Wire timeout (10ms) to prevent I2C hangs
    delay(200); // Allow I2C bus to stabilize LONGER before setting clock
    Wire.setClock(400000); // Set I2C clock BEFORE initializing devices
    delay(100); // Additional delay for clock to stabilize
    
    LOG_INFO("I2C initialized on pins SDA=%d, SCL=%d at 400kHz with 10ms timeout", SDA_PIN, SCL_PIN);
    
    delay(50);
    lcd = new DFRobot_RGBLCD1602(LCD_I2C_ADDR, LCD_LINE_LENGTH, LCD_ROWS, &Wire);
    
    // Verify LCD is present BEFORE calling init() (which may timeout)
    LOG_INFO("Checking if LCD is present at address 0x%02x...", LCD_I2C_ADDR);
    Wire.beginTransmission(LCD_I2C_ADDR);
    byte error = Wire.endTransmission(true);
    
    if (error == 0) {
      LOG_INFO("LCD found at address 0x%02x - initializing display", LCD_I2C_ADDR);
      // Now safe to call init() since device responded
      lcd->init();
      lcd->setBacklight(true);
      lcdAvailable = true;
      LOG_INFO("LCD initialized successfully");
    } else {
      LOG_ERROR("LCD NOT found at address 0x%02x (error=%d) - LCD disabled", LCD_I2C_ADDR, error);
      LOG_WARN("Make sure LCD is properly connected to SDA=%d, SCL=%d", SDA_PIN, SCL_PIN);
      lcdAvailable = false;
    }

    while (readBatteryPercentage() < CRITICAL_BATTERY_LEVEL) {
      LOG_ERROR("Batterie trop faible pour initialiser. Chargez SVP!");
      
      // Display current voltage on the LCD for debugging
      if (lcdAvailable) {
        float voltage = readBatteryVoltage();
        char buffer[16];
        snprintf(buffer, sizeof(buffer), "Batt: %.2fV", voltage);
        lcd->clear();
        lcd->print(buffer);
      }

      // Flash red on all LEDs using the new system logic if possible
      led_fx_set_all( (millis() % 1000 < 500) ? 255 : 0, 0, 0);
      delay(1000);
    }
    led_fx_off();
    LOG_INFO("Batterie OK pour l'initialisation.");

    preferences.begin(NVS_NAMESPACE, false);
    // Load communication mode from NVS, fallback to DEFAULT_COMM_MODE from config.h
    int savedCommMode = preferences.getInt(NVS_COMM_MODE_KEY, -1);  // -1 = not found in NVS
    robot.activeCommMode = (savedCommMode >= 0) ? (CommunicationMode)savedCommMode : (CommunicationMode)DEFAULT_COMM_MODE;
    bool commModeFromNVS = (savedCommMode >= 0);  // Track source
    preferences.end();

    nav_init();

    robotMutex = xSemaphoreCreateMutex();
    i2cMutex = xSemaphoreCreateMutex();
    delay(500);

    compass = new LSM303();
    vl53 = new VL53L1X();

    if (setupSDCard()) {
      robot.sdCardReady = true;
      loadConfig(robot);
      // Moteur A branche a droite au lieu de gauche (ou l'inverse)
      if (robot.swapMotors) { Tb6612Motor t = motorA; motorA = motorB; motorB = t; }
    } else {
      // Le robot reste pilotable avec les reglages du programme
      LOG_ERROR("Carte SD illisible : reglages par defaut");
      setLcdText(robot, "Pas de carte SD\nReglages defaut");
      delay(2000);
    }
    robot.initialSpeedAvg = robot.speedAvg;
    robot.initialSpeedSlow = robot.speedSlow;
    
    if (robot.activeCommMode == COMM_MODE_XBOX) {
        LOG_INFO("COMM MODE: Xbox Controller (from %s)", commModeFromNVS ? "NVS" : "config DEFAULT_COMM_MODE");
        xboxController.begin();
    } else {
        LOG_INFO("COMM MODE: Serial Only (from %s)", commModeFromNVS ? "NVS" : "config DEFAULT_COMM_MODE");
    }

    setLcdText(robot, LCD_STARTUP_MESSAGE_1);

    pinMode(PIR, INPUT);
    pinMode(INTERUPTPIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(INTERUPTPIN), onBumperPress, FALLING);
    pinMode(PIN_PHARE, OUTPUT);
    digitalWrite(PIN_PHARE, HIGH);
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
    
    sensor_init();
    compass_init(robot);

    vl53->setTimeout(100);   // sans cela un laser absent peut bloquer
    if (!vl53->init()) {
      LOG_ERROR("Failed to detect and initialize VL53L1X sensor!");
      setLcdText(robot, "Laser en panne\nManuel seul");
      delay(2000);
    } else {
      LOG_INFO("VL53L1X sensor initialized.");
      robot.laserInitialized = true;
      vl53->setDistanceMode(VL53L1X::Medium);
      vl53->setMeasurementTimingBudget(robot.laserTimingBudget);
      vl53->startContinuous(robot.laserInterMeasurementPeriod);
    }

    // Allocate dedicated LEDC timers for ESP32Servo so Pan, Tilt and Steering don't collide
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);
    Servodirection.setPeriodHertz(50);
    int dirCh = Servodirection.attach(PINDIRECTION, 500, 2400);
    LOG_DEBUG("Steering servo attached (pin %d -> ch %d)", PINDIRECTION, dirCh);
    Servodirection.write(robot.servoNeutralDir);

    // Run formal self-test before proceeding
    bool selfTestPassed = runSelfTest(robot);
    if (!selfTestPassed) {
        LOG_WARN("Self-test reported failures - proceeding anyway");
    }
    
    // Test turret servo at startup to verify it's working
    LOG_INFO("Testing turret servo at neutral position...");
    tourelle.attach();
    tourelle.write(robot.servoNeutralTurret, robot.servoNeutralTurret);
    delay(500);
    tourelle.detach(); // Detach it for power saving in IDLE
    LOG_INFO("Turret servo test complete");

    // LED startup test sequence
    led_fx_startup_test();

    LOG_INFO("--- SETUP COMPLETE ---");
    setLcdText(robot, LCD_STARTUP_MESSAGE_2);
    delay(1000);
    setLcdText(robot, LCD_STARTUP_MESSAGE_3);
    delay(1000);
    digitalWrite(PIN_PHARE, LOW);

    if (const char* why = abnormalReset()) {
        LOG_WARN("%s", why);
        setLcdText(robot, why);
        delay(2500);
    }

    // Create FreeRTOS Tasks
    led_fx_start_task();
    xTaskCreatePinnedToCore(
        controlTask,
        "ControlTask",
        8192,
        NULL,
        5, // High priority
        NULL,
        1  // Core 1
    );

    xTaskCreatePinnedToCore(
        uiTelemetryTask,
        "UiTelemetryTask",
        8192,
        NULL,
        1, // Low priority
        NULL,
        0  // Core 0
    );
}

// --- MAIN LOOP (IDLE SLEEP) ---
void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}

// --- High Priority Control & Safety Task (Core 1) ---
void controlTask(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // 100Hz (10ms)
    watchdogStart();

    while (true) {
        esp_task_wdt_reset();
        if (xSemaphoreTake(robotMutex, portMAX_DELAY) == pdTRUE) {
            // 1. Process controller input if Xbox mode is active
            if (robot.activeCommMode == COMM_MODE_XBOX) {
                xboxController.processControllers();
            }

            // 2. Hard Safety override: check hardware bumper from ISR immediately
            if (bumperPressed) {
                bumperPressed = false;
                if (robot.brainEnabled && robot.currentNavMode == AUTONOMOUS_CONTROL &&
                    robot.currentState == MOVING_FORWARD) {
                    nav_bump(robot);          // le cerveau mémorise l'obstacle
                } else if (robot.currentState != EMERGENCY_EVASION && robot.currentState != IDLE &&
                    robot.currentState != SENTRY_MODE && robot.currentState != CALIBRATING_COMPASS) {
                    rumble_alert();
                    robot.stateBeforeEvasion = robot.currentState;
                    robot.evasionState = EVADE_START;
                    changeState(robot, EMERGENCY_EVASION, AVOID_IDLE);
                }
            }

            // 2.5. Always read motor power switch so it can recover when turned back on
            updateMotorSwitch(robot);

            // 3. Absolute safety overrides: critical battery or emergency power cutoff (switch)
            if (robot.batteryIsCritical || !robot.motorPowerOn) {
                Arret();
                robot.currentPwmA = 0;
                robot.currentPwmB = 0;
            }

            // L'interrupteur moteurs ne doit PAS couper les capteurs (ultrason, laser, compas)
            if (!robot.batteryIsCritical) {
                // 4. Update non-blocking sensors (ultrasonic)
                sensor_update_task(robot);

                // 5. Update I2C sensors with dedicated mutex & short timeouts
                if (robot.currentState != IDLE || (millis() - robot.lastCompassReadTime > COMPASS_READ_INTERVAL_MS)) {
                    float heading = getCalibratedHeading(robot);
                    if (!std::isnan(heading)) {
                        robot.cap = heading;
                    }
                    robot.lastCompassReadTime = millis();
                }
                robot.currentPitch = getPitch(robot);

                // 6. Update Turret stabilization/movements (uses robot.currentPitch)
                updateTurret(robot);

                perception_update(robot);

                // 7. State machine dispatch & motor control routing
                if (robot.motorPowerOn) {
                    // Sécurité : commande série non renouvelée
                    if (robot.serialDriving && millis() - robot.lastAppCommandTime > robot.serialFailsafeMs) {
                        LOG_WARN("Failsafe serie : arret");
                        changeState(robot, IDLE);
                    }

                    dispatchMode(robot);
                }
            }

            nav_odometry(robot);
            if (robot.compassInitialized && robot.motorPowerOn &&
                xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
                compass->readAcc();
                float ax = compass->a.x, ay = compass->a.y, az = compass->a.z;
                xSemaphoreGive(i2cMutex);
                nav_accel_sample(ax, ay, az);
            }
            autoLogTick(robot);
            xSemaphoreGive(robotMutex);
        }

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// --- Low Priority UI & Telemetry Task (Core 0) ---
void uiTelemetryTask(void* pvParameters) {
    const TickType_t xFrequency = pdMS_TO_TICKS(100); // 10Hz (100ms)

    while (true) {
        // 1. Check serial input (takes robotMutex internally during parsing)
        checkSerial();
        if (robot.mapRequested) nav_print_map(robot);

        // 2. Battery monitoring & LCD updates
        if (xSemaphoreTake(robotMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            updateBatteryStatus(robot);
            nav_save_if_changed(robot);

            // Check if we need to send telemetry (every 2 seconds)
            bool timeToReport = (millis() - robot.lastReportTime > robot.reportInterval);
            TelemetryData tData;
            if (timeToReport) {
                robot.lastReportTime = millis();
                tData.currentState = robot.currentState;
                tData.cap = robot.cap;
                tData.dusm = robot.dusm;
                tData.distanceLaser = robot.distanceLaser;
                tData.batteryPercentage = readBatteryPercentage();
                tData.targetSpeed = robot.targetSpeed;
            }

            if (robot.batteryIsCritical) {
                setLcdText(robot, "Batterie Vide!");
            } else {
                displayJokesIfIdle(robot);
                updateLcdDisplay(robot);
            }

            handleLcdAnimations(robot);
            feedback_update(robot);

            xSemaphoreGive(robotMutex);

            // 3. Print Telemetry (executed outside robotMutex to avoid blocking high-priority tasks)
            if (timeToReport && !configBlockOpen()) {
                sendTelemetry(tData);
            }
        }

        // Journal du mode auto : ecriture sur la carte hors robotMutex
        if (const char* file = autoLogFlush()) {
            if (xSemaphoreTake(robotMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                char text[40];
                snprintf(text, sizeof(text), "Journal pret\n%s", file);
                setLcdText(robot, text);
                xSemaphoreGive(robotMutex);
            }
        }

        // Nourrir le watchdog sur le Cœur 0
        vTaskDelay(xFrequency);
    }
}
