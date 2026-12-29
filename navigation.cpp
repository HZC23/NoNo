#include "navigation.h"
#include "brain.h"
#include "hardware.h"
#include "robot.h"
#include "logger.h"
#include <math.h>

#define BRAIN_STEER_MAX_DEG 30     // braquage du servo en autonome ; 0 pour le désactiver
#define BRAIN_USE_COMPASS   true   // false si le cap du cerveau part à l'envers

static Brain brain;
static int gazeDeg = 0;
static uint32_t lastThink = 0;
static float savedScale = 1.0f;

void nav_init() {
  Preferences p;
  p.begin(NVS_NAMESPACE, true);
  savedScale = p.getFloat("spd_scale", 1.0f);
  p.end();
  brain.speedScale = savedScale;
  brainReset(brain);
}

void nav_reset() { brainReset(brain); lastThink = 0; gazeDeg = 0; }

void nav_save_if_changed(const Robot& robot) {
  if (robot.currentState != IDLE || fabsf(brain.speedScale - savedScale) < 0.05f) return;
  savedScale = brain.speedScale;
  Preferences p;
  p.begin(NVS_NAMESPACE, false);
  p.putFloat("spd_scale", savedScale);
  p.end();
}

void nav_run(Robot& robot, int& targetA, int& targetB) {
  uint32_t now = millis();
  uint32_t gap = lastThink ? now - lastThink : 0;
  lastThink = now;
  if (gap > 1000) {                 // le robot a fait autre chose : on regarde à nouveau
    brain.mode = BR_SCAN;
    brain.modeAt = now;
  } else if (gap > 50) {            // courte pause (contrôle du sol) : on gèle les chronos
    brain.modeAt += gap;
    brain.stallAt += gap;
    brain.learnAt = 0;
  }

  BrainCmd c = brainThink(brain, now, percFront(robot.perc, now));
  gazeDeg = c.gazeDeg;

  int speed = robot.targetSpeed > 0 ? robot.targetSpeed : robot.speedAvg;
  if (robot.batteryIsLow) speed = min(speed, robot.speedSlow);
  if (brain.mode == BR_PIVOT) speed = robot.speedRotation;

  auto pwm = [&](float k) {
    if (fabsf(k) < 0.05f) return 0;
    int v = (int)(fabsf(k) * speed);
    v = constrain(v, robot.minSpeedToMove + 5, PWM_MAX);
    return k < 0 ? -v : v;
  };
  targetA = pwm(c.left);
  targetB = pwm(c.right);

  float steer = brain.mode == BR_DRIVE ? c.steer : 0.0f;
  int angle = robot.servoNeutralDir - (int)(steer * BRAIN_STEER_MAX_DEG);
  Servodirection.write(constrain(angle, robot.servoDirMin, robot.servoDirMax));
}

void nav_odometry(Robot& robot) {
  if (!robot.motorPowerOn) {        // robot peut-être déplacé à la main
    if (brain.started) nav_reset();
    return;
  }
  float compass = (BRAIN_USE_COMPASS && robot.compassCalibrated) ? (float)robot.cap : NAN;
  brainOdometry(brain, (int)robot.currentPwmA, (int)robot.currentPwmB, 0.01f, compass);
}

void nav_sense_laser(const Robot& robot, int cm) {
  int off = robot.turretPanAngle - 90;
  brainSenseLaser(brain, TURRET_LOW_ANGLE_IS_LEFT ? off : -off, cm);
}

void nav_sense_sonar(int cm) { brainSenseSonar(brain, cm); }

void nav_hazard(int cm) { brainObstacleAt(brain, 0, cm); }

void nav_bump(Robot& robot) {
  brainObstacleAt(brain, 0, 14);
  brain.escapes++;
  brain.mode = BR_REVERSE;
  brain.modeAt = millis();
  Arret();
  robot.currentPwmA = 0;
  robot.currentPwmB = 0;
}

int nav_gaze_pan() { return 90 + (TURRET_LOW_ANGLE_IS_LEFT ? gazeDeg : -gazeDeg); }

bool nav_is_driving() { return brain.mode == BR_DRIVE; }

void nav_print_map(Robot& robot) {
  static Brain copy;                // copie rapide, impression hors mutex
  if (xSemaphoreTake(robotMutex, pdMS_TO_TICKS(50)) != pdTRUE) return;
  copy = brain;
  robot.mapRequested = false;
  xSemaphoreGive(robotMutex);

  Serial.printf("--- CARTE (nord en haut, 1 car = 5 cm) vitesse x%.2f ---\n", copy.speedScale);
  char line[GRID_N + 1];
  for (int row = 0; row < GRID_N; row += 2) {   // une ligne sur deux : proportions du terminal
    for (int col = 0; col < GRID_N; col++) {
      char a = brainMapChar(copy, col, row), b = brainMapChar(copy, col, row + 1);
      line[col] = (a == 'R' || b == 'R') ? 'R' : (a == '#' || b == '#') ? '#' : a;
    }
    line[GRID_N] = '\0';
    Serial.println(line);
  }
}
