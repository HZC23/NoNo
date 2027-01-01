#include "navigation.h"
#include "brain.h"
#include "accel_odo.h"
#include "hardware.h"
#include "robot.h"
#include "fonctions_motrices.h"
#include "logger.h"
#include "comms.h"
#include <math.h>
#include <strings.h>

static Brain brain;
static int gazeDeg = 0;
static int percFrontNow = -1;        // dernier « devant » donne au cerveau
static uint32_t lastThink = 0, nodAt = 0;
static float savedSpeed = 1.0f, savedYaw = 1.0f, savedTrim = 0.0f;
static bool brainSteers = false;     // vrai quand les PWM en cours viennent du cerveau
static bool wasOff = false;
static uint32_t holdTextUntil = 0;   // un message important reste lisible
static int lastPwmA = 0, lastPwmB = 0;
static float checkedOdo = -1000.0f, checkedHeading = 0.0f;   // dernier controle du sol
static uint32_t homeSince = 0;       // debut du retour, pour ne pas chercher sans fin
static bool lowBatteryHandled = false;

void nav_init() {
  Preferences p;
  p.begin(NVS_NAMESPACE, true);
  savedSpeed = p.getFloat("spd_scale", 1.0f);
  savedYaw   = p.getFloat("yaw_scale", 1.0f);
  savedTrim  = p.getFloat("mot_trim", 0.0f);
  p.end();
  brain.speedScale = savedSpeed;
  brain.yawScale = savedYaw;
  brain.trim = savedTrim;
  brain.par = BrainParams();
  brainReset(brain);
}

void nav_reset() { brainReset(brain); lastThink = 0; gazeDeg = 0; checkedOdo = -1000.0f; }

bool nav_ground_check_due() {
  float turned = fabsf(brain.heading - checkedHeading);
  if (turned > 180) turned = 360 - turned;
  return brain.odo - checkedOdo >= CLIFF_CHECK_DISTANCE_CM || turned > CLIFF_CHECK_TURN_DEG;
}

void nav_ground_checked() { checkedOdo = brain.odo; checkedHeading = brain.heading; }

void nav_explore() {
  if (wasOff) { nav_reset(); wasOff = false; }
  brainSetMission(brain, MIS_EXPLORE, millis());
  lastThink = 0;
}

void nav_save_if_changed(const Robot& robot) {
  if (robot.currentState != IDLE) return;
  if (fabsf(brain.speedScale - savedSpeed) < 0.05f && fabsf(brain.yawScale - savedYaw) < 0.05f &&
      fabsf(brain.trim - savedTrim) < 0.02f) return;
  savedSpeed = brain.speedScale;
  savedYaw = brain.yawScale;
  savedTrim = brain.trim;
  Preferences p;
  p.begin(NVS_NAMESPACE, false);
  p.putFloat("spd_scale", savedSpeed);
  p.putFloat("yaw_scale", savedYaw);
  p.putFloat("mot_trim", savedTrim);
  p.end();
}

static void announce(Robot& robot) {
  switch (brain.event) {
    case EV_ARRIVED: setLcdText(robot, "De retour !"); nodAt = millis(); break;
    case EV_DEADEND: setLcdText(robot, "Cul-de-sac...\nJe fais demi-tour"); break;
    case EV_FOUND:   setLcdText(robot, "Je te suis !"); break;
    case EV_LOST:    setLcdText(robot, "Ou es-tu ?"); break;
    case EV_PIVOT_REVERSED:
      setLcdText(robot, "Pivot inverse ?\nVoir journal");
      LOG_WARN("NAV: les pivots vont a l'envers de la boussole (controlInverted, moteurs ou compas)");
      break;
    default: return;
  }
  brain.event = EV_NONE;
}

void nav_run(Robot& robot, int& targetA, int& targetB) {
  uint32_t now = millis();
  uint32_t gap = lastThink ? now - lastThink : 0;
  lastThink = now;
  if (gap > 2000) {                 // le robot a fait autre chose : on regarde à nouveau
    if (brain.mode != BR_IDLE) {
      brain.mode = brain.mission == MIS_FOLLOW ? BR_FOLLOW : BR_SCAN;
      brain.modeAt = now;
    }
  } else if (gap > 50) {            // courte pause (contrôle du sol) : on gèle les chronos
    brain.modeAt += gap;
    brain.stallAt += gap;
    if (brain.learnAt) brain.learnAt += gap;
  }

  if (!robot.batteryIsLow) lowBatteryHandled = false;
  else if (!lowBatteryHandled) {
    lowBatteryHandled = true;
    if (brain.mission != MIS_HOME) {
      rumble_alert();
      nav_return_home(robot);
      setLcdText(robot, "Batterie faible\nJe rentre");
      holdTextUntil = now + 4000;
      return;
    }
  }
  if (brain.mission == MIS_HOME) {
    bool arrived = brain.mode == BR_IDLE && millis() - nodAt > 1200;   // apres le "oui" de la tete
    bool givingUp = brain.mode != BR_IDLE && millis() - homeSince > HOME_TIMEOUT_MS;
    if (arrived || givingUp) {
      if (givingUp) { rumble_alert(); setLcdText(robot, "Maison\nintrouvable"); }
      robot.currentNavMode = MANUAL_CONTROL;
      changeState(robot, IDLE);
      return;
    }
  }

  brain.par.halfWidth = robot.brainHalfWidth;
  brain.par.track = robot.brainTrack;
  percFrontNow = percFront(robot.perc, now);
  BrainCmd c = brainThink(brain, now, percFrontNow);
  gazeDeg = c.gazeDeg;
  static BrainMode shown = BR_IDLE;
  static uint32_t shownAt = 0;
  if (brain.mode != shown && brain.event == EV_NONE && now - shownAt > 1500 &&
      (int32_t)(now - holdTextUntil) > 0) {
    const char* text = brain.mode == BR_SCAN ? "Je cherche" : brain.mode == BR_REVERSE ? "Je recule"
                     : brain.mode != BR_DRIVE ? nullptr
                     : brain.mission == MIS_HOME ? "Je rentre" : "En route";
    if (text) { setLcdText(robot, text); shown = brain.mode; shownAt = now; }
  }
  // Temps passe a pivoter ; une courte avance entre deux pivots ne le remet pas a zero
  static uint32_t pivotMs = 0, freeMs = 0;
  uint32_t step = gap < 100 ? gap : 0;
  if (gap > 2000) pivotMs = freeMs = 0;
  if (brain.mode == BR_PIVOT) { pivotMs += step; freeMs = 0; }
  else if ((freeMs += step) > 1000) pivotMs = 0;

  if (pivotMs > 7000 || brain.event == EV_PIVOT_REVERSED) {
    pivotMs = 0;
    brain.event = EV_NONE;
    brain.mode = BR_IDLE;
    LOG_ERROR("NAV: pivot sans fin, arret. Verifier MOTEURS_PERMUTES et BOUSSOLE_MIROIR");
    rumble_alert();
    robot.currentNavMode = MANUAL_CONTROL;
    changeState(robot, IDLE);
    setLcdText(robot, "Pivot sans fin\nArret");
    targetA = targetB = 0;
    return;
  }
  announce(robot);

  int speed = robot.targetSpeed > 0 ? robot.targetSpeed : robot.speedAvg;
  if (robot.batteryIsLow) speed = min(speed, robot.speedSlow);
  if (brain.mode == BR_PIVOT) speed = robot.speedRotation;

  auto pwm = [&](float k, float gain) {
    if (fabsf(k) < 0.05f) return 0;
    int v = (int)(fabsf(k) * speed * gain);
    v = constrain(v, robot.minSpeedToMove + 5, PWM_MAX);
    return k < 0 ? -v : v;
  };
  targetA = pwm(c.left,  1.0f - brain.trim);   // compense la dissymétrie apprise
  targetB = pwm(c.right, 1.0f + brain.trim);
  brainSteers = true;

  bool driving = brain.mode == BR_DRIVE || brain.mode == BR_FOLLOW;
  int angle = robot.servoNeutralDir - (int)((driving ? c.steer : 0.0f) * robot.brainSteerMax);
  Servodirection.write(constrain(angle, robot.servoDirMin, robot.servoDirMax));
}

void nav_odometry(Robot& robot) {
  if (!robot.motorPowerOn) {        // robot peut-être déplacé à la main : carte périmée
    wasOff = true;
    return;
  }
  if (wasOff) { nav_reset(); wasOff = false; }

  float a = robot.currentPwmA, b = robot.currentPwmB;
  lastPwmA = (int)a;
  lastPwmB = (int)b;
  if (brainSteers && robot.currentNavMode == AUTONOMOUS_CONTROL && robot.currentState == MOVING_FORWARD) {
    a /= 1.0f - brain.trim;         // l'odométrie raisonne sans la compensation
    b /= 1.0f + brain.trim;
  } else {
    brainSteers = false;
  }
  float compass = (robot.brainUseCompass && robot.compassCalibrated) ? (float)robot.cap : NAN;
  brainOdometry(brain, (int)a, (int)b, 0.01f, compass);
}

// Compare chaque trajet droit (arret -> arret) a l'estimation par les moteurs
void nav_accel_sample(float ax, float ay, float az) {
  static AccelOdo odo;
  static float startOdo = 0, startHeading = 0, ratios[5];
  static int count = 0;
  static bool wasMoving = false, straight = false;

  bool motorsOn = lastPwmA != 0 || lastPwmB != 0;
  float cm = accelOdoStep(odo, ax, ay, az, motorsOn, 0.01f);
  if (odo.moving && !wasMoving) { startOdo = brain.odo; startHeading = brain.heading; straight = true; }
  wasMoving = odo.moving;
  if (motorsOn && (lastPwmA <= 0 || lastPwmB <= 0)) straight = false;   // recul ou pivot
  if (cm < 0) return;

  float est = brain.odo - startOdo;
  float turned = fabsf(brain.heading - startHeading);
  if (turned > 180) turned = 360 - turned;
  if (!straight || turned > 20 || est < 8) return;
  LOG_INFO("ACCEL: %.0f cm mesures, %.0f cm estimes par les moteurs", cm, est);

  float r = cm / est;
  if (r < 0.5f || r > 2.0f) return;              // mesure aberrante
  ratios[count++] = r;
  if (count < 5) return;
  count = 0;
  for (int i = 1; i < 5; i++)
    for (int j = i; j > 0 && ratios[j] < ratios[j - 1]; j--) { float t = ratios[j]; ratios[j] = ratios[j - 1]; ratios[j - 1] = t; }
  float spread = ratios[3] - ratios[1];          // sans les deux extremes
  LOG_INFO("ACCEL: rapport median %.2f, dispersion %.2f", ratios[2], spread);
  if (ACCEL_ODO_CORRECT && spread < 0.3f) {      // on ne corrige que si les mesures concordent
    float k = brain.speedScale * (1.0f + 0.2f * (ratios[2] - 1.0f));
    brain.speedScale = constrain(k, 0.4f, 2.5f);
  }
}

void nav_sense_laser(const Robot& robot, int cm) {
  if (!robot.motorPowerOn) return;
  int off = robot.turretPanAngle - 90;
  brainSenseLaser(brain, TURRET_LOW_ANGLE_IS_LEFT ? off : -off, cm);
}

void nav_sense_sonar(int cm) { if (!wasOff) brainSenseSonar(brain, cm); }

void nav_hazard(int cm, int offsetDeg) { brainObstacleAt(brain, offsetDeg, cm); }

void nav_bump(Robot& robot) {
  brainObstacleAt(brain, 0, 14);
  brain.escapes++;
  brain.mode = BR_REVERSE;
  brain.modeAt = millis();
  Arret();
  robot.currentPwmA = 0;
  robot.currentPwmB = 0;
  rumble_alert();
}

int nav_gaze_pan() { return 90 + (TURRET_LOW_ANGLE_IS_LEFT ? gazeDeg : -gazeDeg); }

int nav_gaze_tilt(int tilt) {
  uint32_t t = millis() - nodAt;
  if (!nodAt || t > 1200) return tilt;
  return (t / 200) % 2 ? tilt + 15 : tilt - 5;
}

bool nav_is_driving() { return brain.mode == BR_DRIVE || brain.mode == BR_FOLLOW; }

static void startMission(Robot& robot, Mission m, const char* label) {
  if (!robot.motorPowerOn) { setLcdText(robot, "Moteurs coupes"); return; }
  if (wasOff) { nav_reset(); wasOff = false; }
  robot.brainEnabled = 1;
  robot.currentNavMode = AUTONOMOUS_CONTROL;
  robot.targetSpeed = robot.speedAvg;
  brainSetMission(brain, m, millis());
  if (m == MIS_HOME) homeSince = millis();
  lastThink = 0;
  setLcdText(robot, label);
  holdTextUntil = millis() + 4000;
  changeState(robot, MOVING_FORWARD);
}

void nav_command(Robot& robot, const char* name) {
  if (!name) name = "";
  if (!strcasecmp(name, "explore"))     startMission(robot, MIS_EXPLORE, "J'explore");
  else if (!strcasecmp(name, "home"))   startMission(robot, MIS_HOME, "Retour maison");
  else if (!strcasecmp(name, "follow")) startMission(robot, MIS_FOLLOW, "Mode suivi");
  else if (!strcasecmp(name, "here"))  { brainSetHome(brain); setLcdText(robot, "Maison = ici"); }
  else if (!strcasecmp(name, "reset")) { nav_reset(); setLcdText(robot, "Carte effacee"); }
  else LOG_WARN("Syntaxe : go:explore, go:home, go:follow, go:here, go:reset");
}

void nav_return_home(Robot& robot) {
  holdTextUntil = millis() + 4000;        // l'appelant affiche la raison
  RobotState s = robot.currentState;
  if (s == CHECKING_GROUND || s == CLIFF_DETECTED || s == EMERGENCY_EVASION) {
    // ne pas couper une manoeuvre de securite : seule la destination change
    brainSetMission(brain, MIS_HOME, millis());
    homeSince = millis();
  } else {
    startMission(robot, MIS_HOME, "Retour maison");
  }
}

void nav_print_map(Robot& robot) {
  static Brain copy;                // copie rapide, impression hors mutex
  if (xSemaphoreTake(robotMutex, pdMS_TO_TICKS(50)) != pdTRUE) return;
  copy = brain;
  robot.mapRequested = false;
  xSemaphoreGive(robotMutex);

  Serial.printf("--- CARTE (nord en haut, 1 car = 5 cm, M = maison) ---\n");
  Serial.printf("appris : vitesse x%.2f, rotation x%.2f, dissymetrie %+.1f %%\n",
                copy.speedScale, copy.yawScale, 100.0f * copy.trim);
  char line[GRID_N + 1];
  for (int row = 0; row < GRID_N; row += 2) {   // une ligne sur deux : proportions du terminal
    for (int col = 0; col < GRID_N; col++) {
      char a = brainMapChar(copy, col, row), b = brainMapChar(copy, col, row + 1);
      line[col] = (a == 'R' || b == 'R') ? 'R' : (a == 'M' || b == 'M') ? 'M'
                : (a == '!' || b == '!') ? '!'
                : (a == '#' || b == '#') ? '#' : a;
    }
    line[GRID_N] = '\0';
    Serial.println(line);
  }
}

void nav_debug(char* buf, unsigned size) {
  static const char* const modes[] = {"SCAN", "AVANCE", "PIVOT", "RECUL", "ARRET", "SUIVI"};
  static const char* const missions[] = {"EXPLORE", "MAISON", "SUIVI"};
  snprintf(buf, size, "%s,%s,%.0f,%.0f,%.0f,%d,%d,%d,%.0f,%.0f,%d,%.2f,%.2f,%.2f",
           modes[brain.mode], missions[brain.mission], brain.x, brain.y, brain.heading,
           percFrontNow, gazeDeg, brain.hasWay ? 1 : 0, brain.wayBearing, brain.planClear,
           brain.escapes, brain.speedScale, brain.yawScale, brain.trim);
}

void nav_map_lines(void (*fn)(const char* line)) {
  char line[GRID_N + 3] = "M,";
  for (int row = 0; row < GRID_N; row += 2) {
    for (int col = 0; col < GRID_N; col++) {
      char a = brainMapChar(brain, col, row), b = brainMapChar(brain, col, row + 1);
      line[col + 2] = (a == 'R' || b == 'R') ? 'R' : (a == 'M' || b == 'M') ? 'M'
                    : (a == '!' || b == '!') ? '!' : (a == '#' || b == '#') ? '#' : a;
    }
    line[GRID_N + 2] = '\0';
    fn(line);
  }
}
