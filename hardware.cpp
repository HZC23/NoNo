#include "config.h"
#include "hardware.h"
#include "robot.h"
#include "battery_utils.h"
#include "comms.h" // For setLcdText
#include "logger.h" // Include the new logger
#include <EEPROM.h>
#include <SPI.h>
#include <driver/gpio.h>
#include <esp_timer.h>


// --- HARDWARE OBJECTS DEFINITIONS ---
Tb6612Motor motorA(AIN1, AIN2, PWMA);
Tb6612Motor motorB(BIN1, BIN2, PWMB);
Servo Servodirection;
Tourelle tourelle(PINTOURELLE_H, PINTOURELLE_V);
LSM303 *compass;
DFRobot_RGBLCD1602 *lcd;
VL53L1X *vl53;
Adafruit_NeoPixel pixels(NEOPIXEL_COUNT, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);
Preferences preferences;

// LCD availability flag - set to false by default, only true if LCD responds on I2C
bool lcdAvailable = false;


// --- RTOS & INTERRUPT ---
SemaphoreHandle_t robotMutex = NULL;
SemaphoreHandle_t i2cMutex = NULL;
volatile bool bumperPressed = false;
volatile uint32_t lastBumperPressTime = 0;

void IRAM_ATTR onBumperPress() {
  // Use FreeRTOS tick count instead of millis() in ISR
  // millis() is not safe to call from ISR on some platforms
  uint32_t currentTicks = xTaskGetTickCountFromISR();
  uint32_t debounceDelayTicks = pdMS_TO_TICKS(BUMPER_DEBOUNCE_DELAY_MS);
  
  if ((currentTicks - lastBumperPressTime) > debounceDelayTicks) {
    bumperPressed = true;
    lastBumperPressTime = currentTicks;
  }
}

// --- ULTRASONIC INTERRUPT ---
volatile unsigned long echo_start_time = 0;
volatile unsigned long echo_end_time = 0;
volatile bool echo_received = false;
volatile bool is_measuring = false;

void IRAM_ATTR onEcho() {
  if (digitalRead(ECHO) == HIGH) {
    echo_start_time = micros();
    is_measuring = true;
  } else {
    if(is_measuring) {
      echo_end_time = micros();
      echo_received = true;
      is_measuring = false;
    }
  }
}


// --- Tourelle Class Implementation ---
Tourelle::Tourelle(int pinH, int pinV) : servoH_pin(pinH), servoV_pin(pinV) {}

void Tourelle::attach() {
    servoH.setPeriodHertz(50);
    servoV.setPeriodHertz(50);
    int chH = servoH.attach(servoH_pin, 500, 2400);
    int chV = servoV.attach(servoV_pin, 500, 2400);
    attached = true;
    LOG_DEBUG("Tourelle servos attached (H pin %d -> ch %d, V pin %d -> ch %d)", servoH_pin, chH, servoV_pin, chV);
}

// ESP32Servo (mode MCPWM) ne deconnecte pas la broche au detach() : elle continue
// alors de recevoir le signal du prochain servo attache sur le meme canal.
static void releaseServoPin(int pin) {
    gpio_reset_pin((gpio_num_t)pin);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
}

void Tourelle::detach() {
    if (!attached) return;
    servoH.detach();
    servoV.detach();
    releaseServoPin(servoH_pin);
    releaseServoPin(servoV_pin);
    attached = false;
    LOG_DEBUG("Tourelle servos detached");
}

void Tourelle::write(int angleH, int angleV) {
    servoH.write(angleH);
    // Partout dans le code, un angle plus grand que 90 regarde vers le bas
    servoV.write(TURRET_TILT_INVERTED ? 180 - angleV : angleV);
}

// --- BUZZER ---
// Pas de tone() : il prend le canal PWM 0, celui du servo de direction.
static esp_timer_handle_t buzzerTimer = NULL;
static volatile uint32_t buzzerToggles = 0;

static void buzzerTick(void*) {
    if (buzzerToggles == 0) {
        esp_timer_stop(buzzerTimer);
        digitalWrite(BUZZER_PIN, LOW);
        return;
    }
    buzzerToggles = buzzerToggles - 1;
    digitalWrite(BUZZER_PIN, buzzerToggles & 1);
}

void buzzerBeep(uint32_t freqHz, uint32_t durationMs) {
    if (buzzerTimer == NULL) {
        esp_timer_create_args_t args = {};
        args.callback = buzzerTick;
        args.name = "buzzer";
        if (esp_timer_create(&args, &buzzerTimer) != ESP_OK) return;
    }
    esp_timer_stop(buzzerTimer);
    buzzerToggles = 2 * freqHz * durationMs / 1000;
    esp_timer_start_periodic(buzzerTimer, 500000 / freqHz);
}

void buzzerOff() {
    if (buzzerTimer != NULL) esp_timer_stop(buzzerTimer);
    buzzerToggles = 0;
    digitalWrite(BUZZER_PIN, LOW);
}

// --- GENERAL ---
void Arret() {
    motorA.motorStop();
    motorB.motorStop();
}

bool runSelfTest(Robot& robot) {
    LOG_INFO("--- STARTING SELF TEST ---");
    setLcdText(robot, "Self-Test...");
    led_fx_set_all(255, 255, 255); // White during test
    delay(500);
    
    bool all_ok = true;

    // 1. Check I2C Devices
    LOG_INFO("1. Testing I2C Devices...");
    int i2c_count = scanI2CBus();
    if (i2c_count <= 0) {
        LOG_ERROR("I2C test FAILED: no devices found");
        all_ok = false;
    }

    // 2. Test Servos
    LOG_INFO("2. Testing Servos...");
    setLcdText(robot, "Test: Servos");
    
    // Direction Servo
    LOG_INFO(" - Steering Servo...");
    Servodirection.write(robot.servoDirMin);
    delay(300);
    Servodirection.write(robot.servoDirMax);
    delay(300);
    Servodirection.write(robot.servoNeutralDir);
    delay(300);

    // Turret Servos : les deux attaches (canaux distincts), on n'en bouge qu'un a la fois
    LOG_INFO(" - Turret Servos (one at a time)...");
    tourelle.attach();
    tourelle.write(robot.servoNeutralTurret, 90);
    delay(400);

    LOG_INFO("   * Pan ONLY (gauche-droite, pin %d)", PINTOURELLE_H);
    tourelle.write(45, 90);
    delay(500);
    tourelle.write(135, 90);
    delay(500);
    tourelle.write(robot.servoNeutralTurret, 90);
    delay(500);

    LOG_INFO("   * Tilt ONLY (haut-bas, pin %d)", PINTOURELLE_V);
    tourelle.write(robot.servoNeutralTurret, 70);   // 70-110 : butees utilisees par la stabilisation
    delay(400);
    tourelle.write(robot.servoNeutralTurret, 110);
    delay(400);
    tourelle.write(robot.servoNeutralTurret, 90);
    delay(400);
    tourelle.detach();

    // 3. Test Motors (Very brief pulse)
    LOG_INFO("3. Testing Motors...");
    setLcdText(robot, "Test: Moteurs");
    motorA.motorGo(100);
    motorB.motorGo(100);
    delay(150);
    Arret();
    delay(200);
    motorA.motorGo(-100);
    motorB.motorGo(-100);
    delay(150);
    Arret();

    // 4. Check Sensors
    LOG_INFO("4. Testing Sensors...");
    setLcdText(robot, "Test: Capteurs");
    
    // Laser
    if (robot.laserInitialized) {
        int d = vl53->readRangeContinuousMillimeters() / MM_PER_CM;
        LOG_INFO(" - Laser check: %d cm", d);
        if (d <= 0 || d > 400) {  // Sanity check: VL53L1X valid range is up to ~400cm
            LOG_ERROR("Laser test FAILED: range %d cm out of bounds", d);
            all_ok = false;
        }
    }
    
    // Ultrasonic: jusqu'a 5 pings (le premier echo est parfois perdu)
    for (int i = 0; i < 5 && robot.dusm <= 0; i++) {
        sensor_update_task(robot);
        delay(70);
        sensor_update_task(robot);
    }
    LOG_INFO(" - Ultrasonic check: %d cm", robot.dusm);
    if (robot.dusm <= 0) {
        LOG_ERROR("Ultrasonic test FAILED: distance %d cm invalid", robot.dusm);
        if (robot.dusm == 0) {
            LOG_ERROR("Aucune impulsion recue : verifier alim 5V, TRIG=GPIO%d, ECHO=GPIO%d", TRIGGER, ECHO);
        }
        all_ok = false;
    }

    // 5. Completion
    LOG_INFO("--- SELF TEST COMPLETE ---");
    if (all_ok) {
        led_fx_set_all(0, 255, 0); // Green for success
        setLcdText(robot, "Self-Test OK");
    } else {
        led_fx_set_all(255, 0, 0); // Red for failure
        setLcdText(robot, "Self-Test FAIL");
    }
    delay(1000);
    led_fx_off();
    
    return all_ok;
}

void updateBatteryStatus(Robot& robot) {
  static unsigned long low_battery_start_time = 0;
  static bool is_critical_pending = false;
  
  int batteryLevel = readBatteryPercentage();
  robot.batteryPercent = batteryLevel;
  // "Faible" : 5 s sous le seuil moteurs au repos, ou 8 s sous 5 % en roulant
  static unsigned long low_since = 0, moved_at = 0, empty_since = 0;
  if (robot.currentPwmA != 0 || robot.currentPwmB != 0) moved_at = millis();
  bool resting = millis() - moved_at > 2000;          // le temps que la tension remonte
  if (!resting || batteryLevel >= LOW_BATTERY_THRESHOLD) low_since = 0;
  else if (low_since == 0) low_since = millis() | 1;
  if (batteryLevel >= 5) empty_since = 0;
  else if (empty_since == 0) empty_since = millis() | 1;

  // --- Critical Battery Check with Hysteresis ---
  if (batteryLevel < CRITICAL_BATTERY_LEVEL) {
    if (!is_critical_pending && !robot.batteryIsCritical) {
      is_critical_pending = true;
      low_battery_start_time = millis();
    } else if (is_critical_pending && !robot.batteryIsCritical) {
      if (millis() - low_battery_start_time > CRITICAL_BATTERY_HYSTERESIS_MS) {
        robot.batteryIsCritical = true;
        robot.batteryIsLow = true;
        is_critical_pending = false;
      }
    }
    return;
  } 
  else {
    if (is_critical_pending) {
      is_critical_pending = false;
    }
  }

  if (robot.batteryIsLow || robot.batteryIsCritical) {
    if (batteryLevel >= RECHARGED_THRESHOLD) {
      LOG_INFO("Batterie OK. Reprise des operations.");
      robot.speedAvg = robot.initialSpeedAvg;
      robot.speedSlow = robot.initialSpeedSlow;
      robot.batteryIsLow = false;
      robot.batteryIsCritical = false;
    }
  } 
  else {
    if ((low_since != 0 && millis() - low_since > 5000) ||
        (empty_since != 0 && millis() - empty_since > 8000)) {
      if (!robot.batteryIsLow) {
        LOG_INFO("Batterie faible. Vitesse reduite.");
        robot.speedAvg = robot.speedSlow; 
        robot.speedSlow = robot.speedSlow / 2; 
        robot.batteryIsLow = true;
      }
    }
  }
}



// Function to clear a stuck I2C bus.
// To be called before Wire.begin()
void clearI2CBus() {
  // Set pins to INPUT_PULLUP to allow pull-up resistors to work
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, INPUT_PULLUP);
  delay(10); // Allow pins to settle

  // Check if bus is already clear
  if (digitalRead(SDA_PIN) == 1 && digitalRead(SCL_PIN) == 1) {
    LOG_DEBUG("I2C bus is clear.");
    return;
  }

  LOG_INFO("I2C bus is stuck. Attempting to clear...");

  // Toggle SCL to try to unstick SDA
  pinMode(SCL_PIN, OUTPUT);
  digitalWrite(SCL_PIN, LOW);
  delayMicroseconds(10);
  
  for (int i = 0; i < 9 && digitalRead(SDA_PIN) == 0; i++) {
    // Toggle SCL clock 9 times (standard I2C recovery)
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(5);
    digitalWrite(SCL_PIN, LOW);
    delayMicroseconds(5);
  }

  // Generate STOP condition
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(5);
  
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, INPUT_PULLUP);
  delay(10);

  if (digitalRead(SDA_PIN) == 0) {
    LOG_ERROR("Failed to clear I2C bus. SDA is still stuck. Check hardware for short circuit.");
  } else {
    LOG_INFO("I2C bus unstuck successfully.");
  }
}

// Function to scan the I2C bus for connected devices WITH TIMEOUT PROTECTION
int scanI2CBus() {
  LOG_DEBUG("Scanning I2C bus (with timeout protection)...");
  
  // Set I2C timeout to prevent hanging on unresponsive devices
  // ESP32 Wire library timeout: default is very large, limit it to 50ms
  Wire.setTimeOut(50);  // 50ms timeout
  
  byte error, address;
  int nDevices = 0;
  
  for(address = 1; address < 127; address++ ) {
    Wire.beginTransmission(address);
    error = Wire.endTransmission(true);  // true = send STOP condition
    
    if (error == 0) {
      LOG_DEBUG("I2C device found at address 0x%02x", address);
      nDevices++;
    } else if (error == 4) {
      LOG_DEBUG("Unknown error at address 0x%02x", address);
    }
    // Other error codes: 1=data too long, 2=address NACK, 3=data NACK, 4=other
    
    delay(5); // Small delay between probes
  }
  
  if (nDevices == 0) {
    LOG_WARN("No I2C devices found.");
  } else {
    LOG_DEBUG("I2C scan complete: found %d devices.", nDevices);
  }
  
  return nDevices;
}

// Headlight control
void headlightOn() {
  digitalWrite(PIN_PHARE, HIGH);
}

void headlightOff() {
  digitalWrite(PIN_PHARE, LOW);
}

// Initialize LCD without calling Wire.begin() (which blocks if device doesn't respond)
// This is a workaround for DFRobot_RGBLCD1602::init() calling Wire.begin()
void initializeLCD_Safe() {
  if (!lcd) {
    LOG_ERROR("LCD object is NULL!");
    return;
  }
  
  // DFRobot init() would call Wire.begin() here which blocks
  // Instead, we manually do what init() does but skip Wire.begin()
  LOG_INFO("Initializing LCD display...");
  
  // Call the begin() method directly (inherited from LiquidCrystal)
  // This sets up the LCD communication but won't re-init Wire
  // We need to use reflection or call it through the LCD object
  
  // For DFRobot at 0x60, these are the color registers
  if (LCD_I2C_ADDR == 0x60) {
    // Perform I2C ACK probe to verify LCD is present
    LOG_INFO("Probing LCD at 0x%02x...", LCD_I2C_ADDR);
    Wire.beginTransmission(LCD_I2C_ADDR);
    byte error = Wire.endTransmission(true);  // Send STOP condition
    
    if (error == 0) {
      // Device responded, now call init()
      LOG_INFO("LCD found at 0x%02x - calling init()", LCD_I2C_ADDR);
      lcd->init();
      lcd->setBacklight(true);
      LOG_INFO("LCD initialized successfully");
      lcdAvailable = true;
    } else {
      LOG_ERROR("LCD NOT responding at 0x%02x (I2C error=%d)", LCD_I2C_ADDR, error);
      lcdAvailable = false;
    }
  } else {
    LOG_WARN("LCD at unusual address 0x%02x, may not work", LCD_I2C_ADDR);
    lcdAvailable = false;
  }
}