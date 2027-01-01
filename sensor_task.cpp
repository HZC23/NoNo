#include "hardware.h"
#include "robot.h"
#include "logger.h"
#include "navigation.h"

// Initialize sensor pins and interrupts
void sensor_init() {
  pinMode(TRIGGER, OUTPUT);
  pinMode(ECHO, INPUT);
  pinMode(PIN_MOTOR_SWITCH, INPUT_PULLUP);
  // The interrupt is now CHANGE, so it fires on both RISING and FALLING edges.
  attachInterrupt(digitalPinToInterrupt(ECHO), onEcho, CHANGE);
  LOG_DEBUG("Ultrasonic sensor and motor switch initialized.");
}

void updateMotorSwitch(Robot& robot) {
  static unsigned long last_switch_check_time = 0;
  unsigned long current_time_ms = millis();

  if (current_time_ms - last_switch_check_time > 100) {
    last_switch_check_time = current_time_ms;
    // Assuming active-low (switch connects to GND when motors are powered)
    bool currentSwitchState = (digitalRead(PIN_MOTOR_SWITCH) == LOW);
    if (robot.motorPowerOn != currentSwitchState) {
        robot.motorPowerOn = currentSwitchState;
        if (!robot.motorPowerOn) {
            LOG_WARN("ALIMENTATION MOTEURS COUPEE!");
        } else {
            LOG_INFO("Alimentation moteurs rétablie.");
        }
    }
  }
}

// Non-blocking task to update sensor readings
void sensor_update_task(Robot& robot) {
  static unsigned long last_ping_time = 0;
  unsigned long current_time_micros = micros();

  // 1. Check if a new echo has been received from the ISR
  if (echo_received) {
    // Disable interrupts while copying ISR-shared variables to avoid torn/race reads
    noInterrupts();
    unsigned long local_echo_start = echo_start_time;
    unsigned long local_echo_end = echo_end_time;
    echo_received = false; // Reset the flag inside critical section
    interrupts();
    
    unsigned long duration = local_echo_end - local_echo_start;

    // Check for a valid duration. Anything over the timeout is invalid.
    if (duration >= 2 * ULTRASONIC_DURATION_TO_CM_DIVISOR && duration < ULTRASONIC_PULSE_TIMEOUT_US) {
      robot.dusm = duration / ULTRASONIC_DURATION_TO_CM_DIVISOR;
      percAddUltrasonic(robot.perc, robot.dusm, millis());
      nav_sense_sonar(robot.dusm);
    } else {
      robot.dusm = ULTRASONIC_ERROR_VALUE;
    }
  }

  // 2. Trigger a new ping at a fixed interval
  // Cast to unsigned long to avoid overflow in multiplication
  if (current_time_micros - last_ping_time > ((unsigned long)ULTRASONIC_PING_INTERVAL_MS * 1000UL)) {
    last_ping_time = current_time_micros;

    // If we are still "measuring" from the last ping, it means the FALLING edge was never detected.
    // This is a timeout condition. Protect access to is_measuring.
    noInterrupts();
    if (is_measuring) {
      is_measuring = false; // Reset the measurement state
      interrupts();
      robot.dusm = ULTRASONIC_ERROR_VALUE; // Report an error
      LOG_DEBUG("Ultrasonic sensor timeout.");
    } else {
      interrupts();
    }

    // Trigger the ultrasonic pulse for a new measurement
    digitalWrite(TRIGGER, LOW);
    delayMicroseconds(ULTRASONIC_TRIGGER_PULSE_LOW_US);
    digitalWrite(TRIGGER, HIGH);
    delayMicroseconds(ULTRASONIC_TRIGGER_PULSE_HIGH_US);
    digitalWrite(TRIGGER, LOW);
  }
}

// Unique lecteur du VL53L1X : valide la mesure, la date et la range dans la carte.
void perception_update(Robot& robot) {
  static int prevPan = 90, prevTilt = 90;
  static uint32_t stableFrom = 0;
  uint32_t now = millis();
  turretLowIsLeft = !robot.turretInverted;

  int dPan = abs(robot.turretPanAngle - prevPan);
  int dTilt = abs(robot.turretTiltAngle - prevTilt);
  if (dPan >= 4 || dTilt >= 8) {
    // trajet du servo (~2 ms/deg) + amortissement + un cycle de mesure complet
    stableFrom = now + 2 * max(dPan, dTilt) + 40 + robot.laserTimingBudget / 1000;
  }
  prevPan = robot.turretPanAngle;
  prevTilt = robot.turretTiltAngle;

  if (!robot.laserInitialized) return;

  // Sans mesure depuis 2 s, le laser est considere en panne (il peut revenir)
  static uint32_t lastData = 0, lastCall = 0;
  if (lastData == 0 || now - lastCall > 500) lastData = now;   // reprise apres une pause
  lastCall = now;
  if (now - lastData > 2000 && !robot.laserStale) {
    robot.laserStale = true;
    robot.obstacleDetectedByLaser = false;
    LOG_ERROR("Laser muet : autonomie bloquee");
  }

  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(2)) != pdTRUE) return;
  bool ready = vl53->dataReady();
  if (ready) vl53->read(false);
  xSemaphoreGive(i2cMutex);
  if (!ready) return;
  lastData = now;
  robot.laserStale = false;

  int cm;
  switch (vl53->ranging_data.range_status) {
    case VL53L1X::RangeValid:
    case VL53L1X::RangeValidMinRangeClipped:
    case VL53L1X::RangeValidNoWrapCheckFail:
      cm = max(1, vl53->ranging_data.range_mm / MM_PER_CM);
      break;
    case VL53L1X::SignalFail:
    case VL53L1X::OutOfBoundsFail:
      cm = PERC_FAR_CM;           // rien à portée
      break;
    default:
      return;                     // mesure douteuse : ignorée
  }
  robot.distanceLaser = cm;

  if ((int32_t)(now - stableFrom) >= 0) {
    robot.settledCm = cm;
    robot.settledSampleMs = now;
    if (robot.currentState != CHECKING_GROUND &&
        robot.turretTiltAngle <= robot.servoNeutralTurret + 20) {
      percAddLaser(robot.perc, robot.turretPanAngle, cm, now);
      nav_sense_laser(robot, cm);
    }
  }
  int ahead = percSector(robot.perc, 80, 100, now);
  robot.obstacleDetectedByLaser = (ahead != PERC_UNKNOWN && ahead <= PERC_STOP_CM);
}
