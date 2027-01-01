#include "fonctions_motrices.h"
#include "robot.h"
#include "logger.h"
#include "comms.h"
#include "navigation.h"
#include <cmath>

// Forward declaration
void calculateManualPwm(Robot& robot, int& outPwmA, int& outPwmB);
void handleEmergencyEvasionState(Robot& robot, int& pwmA, int& pwmB);
void handleStuckState(Robot& robot, int& pwmA, int& pwmB);
void handleSentryModeState(Robot& robot);
void handleSmartAvoidanceState(Robot& robot, int& targetA, int& targetB);
void toggleAutonomousMode(Robot& robot);

// --- Function Implementations ---
const char* stateToString(RobotState state) {
  switch (state) {
    case IDLE: return "IDLE";
    case MOVING_FORWARD: return "MOVING_FORWARD";
    case MOVING_BACKWARD: return "MOVING_BACKWARD";
    case TURNING_LEFT: return "TURNING_LEFT";
    case TURNING_RIGHT: return "TURNING_RIGHT";
    case OBSTACLE_AVOIDANCE: return "OBSTACLE_AVOIDANCE";
    case WAITING_FOR_TURRET: return "WAITING_FOR_TURRET";
    case FOLLOW_HEADING: return "FOLLOW_HEADING";
    case MAINTAIN_HEADING: return "MAINTAIN_HEADING";
    case BACKING_UP_OBSTACLE: return "BACKING_UP_OBSTACLE";
    case SCANNING_FOR_PATH: return "SCANNING_FOR_PATH";
    case TURNING_TO_PATH: return "TURNING_TO_PATH";
    case SMART_TURNING: return "SMART_TURNING";
    case CALIBRATING_COMPASS: return "CALIBRATING_COMPASS";
    case SMART_AVOIDANCE: return "SMART_AVOIDANCE";
    case SENTRY_MODE: return "SENTRY_MODE";
    case CHECKING_GROUND: return "CHECKING_GROUND";
    case CLIFF_DETECTED: return "CLIFF_DETECTED";
    case ANIMATING_HEAD: return "ANIMATING_HEAD";
    case GAMEPAD_CONTROL: return "GAMEPAD_CONTROL";
    case MANUAL_COMMAND_MODE: return "MANUAL_COMMAND_MODE";
    case EMERGENCY_EVASION: return "EMERGENCY_EVASION";
    case STUCK: return "STUCK";
    default: return "UNKNOWN_STATE";
  }
}

void changeState(Robot& robot, RobotState newState, ObstacleAvoidanceState avoidState) {
  if (robot.currentState == newState && newState != OBSTACLE_AVOIDANCE) return;
  
  // Le controle du sol est silencieux : il revient sans cesse
  if (newState == CLIFF_DETECTED || newState == STUCK) rumble_alert();
  else if (newState != CHECKING_GROUND && robot.currentState != CHECKING_GROUND) rumble_soft();

  // --- Servo Power Management ---
  if (newState == IDLE) {
    LOG_DEBUG("Detaching servos for IDLE state.");
    tourelle.detach();
  } else if (robot.currentState == IDLE) {
    LOG_DEBUG("Re-attaching servos and setting to neutral.");
    tourelle.attach();
    tourelle.write(robot.servoNeutralTurret, robot.servoNeutralTurret);
  }
  
  if (newState != MANUAL_COMMAND_MODE) robot.serialDriving = false;
  if (newState != MOVING_FORWARD) Servodirection.write(robot.servoNeutralDir);
  robot.currentState = newState;
  robot.actionStarted = false;
  robot.lastActionTime = millis();
  
  if (newState == IDLE) {
    Arret();
    robot.currentPwmA = 0;
    robot.currentPwmB = 0;
    robot.curiousTargetH = robot.servoNeutralTurret;
    robot.curiousTargetV = robot.servoNeutralTurret;
  }

  if (newState == OBSTACLE_AVOIDANCE || newState == SMART_AVOIDANCE) {
    robot.consecutiveAvoidManeuvers++;
    robot.obstacleAvoidanceState = AVOID_INIT;
  } else {
    robot.consecutiveAvoidManeuvers = 0;
    robot.obstacleAvoidanceState = avoidState;
  }

  LOG_INFO("State -> %s", stateToString(newState));
}

int applySpeedRamp(Robot& robot, float target, float current) {
    if (abs(target - current) < 1.0) return (int)target;
    return (int)(current + (target - current) * robot.accelRate);
}

static bool frontBlocked(const Robot& robot) {
    int front = percFront(robot.perc, millis());
    return front != PERC_UNKNOWN && front <= PERC_STOP_CM;
}

float calculateHeadingError(float target, float current) {
  float error = target - current;
  if (error > 180) error -= 360;
  else if (error < -180) error += 360;
  return error;
}

// true si l'on doit s'arrêter et chercher un passage
static bool mustStop(const Robot& robot, int& front, int& left, int& right) {
    uint32_t now = millis();
    front = percFront(robot.perc, now);
    left  = percLeft(robot.perc, now);
    right = percRight(robot.perc, now);
    bool enclosed = left != PERC_UNKNOWN && right != PERC_UNKNOWN &&
                    left <= PERC_SIDE_STOP_CM && right <= PERC_SIDE_STOP_CM;
    return (front != PERC_UNKNOWN && front <= PERC_STOP_CM) || enclosed;
}

static void stopAndSearch(Robot& robot) {
    Arret();                         // arrêt net, sans rampe
    robot.currentPwmA = 0;
    robot.currentPwmB = 0;
    changeState(robot, SMART_AVOIDANCE);
}

void handleMovingForwardState(Robot& robot, int& targetA, int& targetB) {
    if (robot.brainEnabled) {
        nav_run(robot, targetA, targetB);
        return;
    }
    int front, left, right;
    if (mustStop(robot, front, left, right)) {
        LOG_INFO("AUTO: obstacle (devant=%d g=%d d=%d)", front, left, right);
        stopAndSearch(robot);
        return;
    }

    // Vitesse selon la place libre ; prudence si on ne voit rien
    int speed = robot.targetSpeed;
    if (front == PERC_UNKNOWN) {
        speed = min(speed, robot.speedSlow);
    } else if (front < PERC_SLOW_CM) {
        float k = 0.3f + 0.7f * (float)(front - PERC_STOP_CM) / (PERC_SLOW_CM - PERC_STOP_CM);
        speed = (int)(speed * constrain(k, 0.3f, 1.0f));
    }
    if (speed > 0 && speed < robot.minSpeedToMove) speed = robot.minSpeedToMove;

    float pLeft  = (left  != PERC_UNKNOWN && left  < 50) ? (50 - left)  / 36.0f : 0.0f;
    float pRight = (right != PERC_UNKNOWN && right < 50) ? (50 - right) / 36.0f : 0.0f;
    int correction = (int)(speed * (pLeft - pRight) * 0.6f);   // + : virer à droite

    targetA = constrain(speed + correction, -PWM_MAX, PWM_MAX);
    targetB = constrain(speed - correction, -PWM_MAX, PWM_MAX);
}

// Prépare un pivot relatif (+ = droite), avec ou sans boussole
static void preparePivot(Robot& robot, float offsetDeg) {
    float heading = getCalibratedHeading(robot);
    float target = (std::isnan(heading) ? robot.cap : heading) + offsetDeg;
    while (target < 0.0f) target += 360.0f;
    while (target >= 360.0f) target -= 360.0f;
    robot.evadeOffsetDeg = offsetDeg;
    robot.capCibleRotation = target;
    robot.lastActionTime = millis();
    robot.evasionState = EVADE_PIVOT;
}

void handleFollowHeadingState(Robot& robot, int& targetA, int& targetB) {
  int front, left, right;
  if (mustStop(robot, front, left, right)) { stopAndSearch(robot); return; }

  float currentHeading = getCalibratedHeading(robot);
  if (std::isnan(currentHeading)) { changeState(robot, MOVING_FORWARD); return; }
  float error = calculateHeadingError(robot.capCibleRotation, currentHeading);
  if (abs(error) < robot.turnTolerance) {
      changeState(robot, MOVING_FORWARD);
      return;
  }
  int pivotSpeed = robot.targetSpeed;
  if (error > 0) { targetA = pivotSpeed; targetB = -pivotSpeed; }
  else { targetA = -pivotSpeed; targetB = pivotSpeed; }
}

void handleSmartAvoidanceState(Robot& robot, int& targetA, int& targetB) {
  const int SCAN_FROM = 20, SCAN_TO = 160, SCAN_STEP = 10;
  targetA = 0;
  targetB = 0;

  auto pointTurret = [&robot](int pan) {
    robot.turretPanAngle = pan;
    if (tourelle.isAttached()) tourelle.write(pan, robot.turretTiltAngle);
  };

  switch (robot.obstacleAvoidanceState) {
    case AVOID_INIT: {
      Arret();
      uint32_t now = millis();
      robot.blockedCount = (now - robot.lastBlockedMs < 8000) ? robot.blockedCount + 1 : 1;
      robot.lastBlockedMs = now;
      int front = percFront(robot.perc, now);
      percReset(robot.perc);
      robot.actionStarted = false;
      // trop près pour pivoter : reculer d'abord un peu
      robot.obstacleAvoidanceState = (front != PERC_UNKNOWN && front < 12) ? AVOID_BACKUP_STUCK
                                                                          : AVOID_PERFORM_FULL_SCAN;
      robot.lastActionTime = now;
      break;
    }

    case AVOID_BACKUP_STUCK:
      if (millis() - robot.lastActionTime < 350) {
        targetA = -robot.speedSlow;
        targetB = -robot.speedSlow;
      } else {
        robot.obstacleAvoidanceState = AVOID_PERFORM_FULL_SCAN;
      }
      break;

    case AVOID_PERFORM_FULL_SCAN:
      if (!robot.actionStarted) {
        robot.currentScanAngleH = SCAN_FROM;
        pointTurret(SCAN_FROM);
        robot.lastScanTime = millis();
        robot.actionStarted = true;
      } else {
        bool measured = (int32_t)(robot.settledSampleMs - robot.lastScanTime) > 0;
        if (measured || millis() - robot.lastScanTime > 500) {
          robot.currentScanAngleH += SCAN_STEP;
          if (robot.currentScanAngleH <= SCAN_TO) {
            pointTurret(robot.currentScanAngleH);
            robot.lastScanTime = millis();
          } else {
            robot.obstacleAvoidanceState = AVOID_EVALUATE_FULL_SCAN;
          }
        }
      }
      break;

    case AVOID_EVALUATE_FULL_SCAN: {
      int offset = 0;
      bool found = percBestGap(robot.perc, robot.minDistForValidPath, millis(), offset);
      pointTurret(90);
      robot.stateBeforeEvasion = MOVING_FORWARD;
      if (robot.blockedCount >= MAX_CONSECUTIVE_AVOID_MANEUVERS) {
        LOG_WARN("AVOID: cul-de-sac probable, demi-tour");
        robot.blockedCount = 0;
        preparePivot(robot, robot.alternateLeft ? -160.0f : 160.0f);
        robot.alternateLeft = !robot.alternateLeft;
      } else if (found) {
        LOG_INFO("AVOID: passage a %d deg", offset);
        preparePivot(robot, offset);
      } else {
        LOG_INFO("AVOID: aucun passage, recul");
        robot.evasionState = EVADE_START;
      }
      changeState(robot, EMERGENCY_EVASION, AVOID_IDLE);
      break;
    }

    default:
      robot.obstacleAvoidanceState = AVOID_INIT;
      break;
  }
}

void handleObstacleAvoidanceState(Robot& robot, int& targetA, int& targetB) {
    handleSmartAvoidanceState(robot, targetA, targetB);
}

void calculateManualPwm(Robot& robot, int& outPwmA, int& outPwmB) {
    int velocity = robot.manualTargetVelocity;
    int turn = robot.manualTargetTurn;

    // Safety override for manual movement
    // If moving forward, check for obstacles.
    bool obstacleAhead = (velocity > 0 && frontBlocked(robot));
    bool bumperBlocked = (velocity > 0 && bumperPressed);
    

    if (bumperBlocked || obstacleAhead) {
        velocity = 0; // Prevent forward motion
        turn = 0;     // Stop turning
        Servodirection.write(robot.servoNeutralDir); // Center steering
        rumble_alert(); // Stronger haptic notification for safety override
    }

    outPwmA = constrain(velocity - turn, -PWM_MAX, PWM_MAX);
    outPwmB = constrain(velocity + turn, -PWM_MAX, PWM_MAX);
}

float easeOutInSine(float t) { return 0.5f * (1.0f + sinf(PI * (t - 0.5f))); }

// ============================================================
// EMERGENCY EVASION STATE MACHINE
// Triggered by bumper contact. Sequence: backup → smart-pivot → resume.
// ============================================================
void handleEmergencyEvasionState(Robot& robot, int& pwmA, int& pwmB) {
    pwmA = 0; pwmB = 0; // Default: stop

    switch (robot.evasionState) {
        case EVADE_START:
            LOG_INFO("EVADE: Emergency evasion started.");
            Arret();
            robot.lastActionTime = millis();
            robot.evasionState = EVADE_BACKUP;
            robot.hasReculed = false;
            break;

        case EVADE_BACKUP:
            // Phase 1: reverse for avoidBackupDuration ms
            if (millis() - robot.lastActionTime < robot.avoidBackupDuration) {
                pwmA = -robot.speedSlow;
                pwmB = -robot.speedSlow;
            } else {
                int l = percLeft(robot.perc, millis());
                int r = percRight(robot.perc, millis());
                bool goLeft;
                if (l != PERC_UNKNOWN && r != PERC_UNKNOWN && l != r) goLeft = l > r;
                else { goLeft = robot.alternateLeft; robot.alternateLeft = !robot.alternateLeft; }
                preparePivot(robot, goLeft ? -90.0f : 90.0f);
            }
            break;

        case EVADE_PIVOT: {
            float heading = getCalibratedHeading(robot);
            uint32_t elapsed = millis() - robot.lastActionTime;
            bool done;
            float dir;
            if (std::isnan(heading)) {           // sans boussole : pivot chronométré (~6 ms/deg, à régler)
                dir = robot.evadeOffsetDeg;
                done = elapsed >= (uint32_t)(fabsf(robot.evadeOffsetDeg) * 6.0f);
            } else {
                dir = calculateHeadingError(robot.capCibleRotation, heading);
                done = fabsf(dir) <= max(robot.turnTolerance, 8.0f);
            }
            if (!done && elapsed < 3000) {
                int spd = robot.speedRotation;
                if (dir > 0) { pwmA =  spd; pwmB = -spd; }
                else         { pwmA = -spd; pwmB =  spd; }
            } else {
                if (!done) LOG_WARN("EVADE: pivot abandonne (timeout)");
                percReset(robot.perc);
                robot.evasionState = EVADE_FINISH;
            }
            break;
        }

        case EVADE_FINISH:
            robot.evasionState = EVADE_START;  // Arm for next event
            changeState(robot, (robot.currentNavMode == AUTONOMOUS_CONTROL &&
                                (robot.stateBeforeEvasion == SMART_AVOIDANCE ||
                                 robot.stateBeforeEvasion == CHECKING_GROUND))
                                   ? MOVING_FORWARD : robot.stateBeforeEvasion);
            break;
    }
}

// ============================================================
// STUCK STATE — Three-phase traction escape
// Phase 1: reverse, Phase 2: differential pivot, Phase 3: go IDLE
// ============================================================
void handleStuckState(Robot& robot, int& pwmA, int& pwmB) {
    pwmA = 0; pwmB = 0;

    if (!robot.actionStarted) {
        LOG_WARN("STUCK: Launching escape maneuver.");
        robot.lastActionTime = millis();
        robot.actionStarted = true;
    }

    unsigned long elapsed = millis() - robot.lastActionTime;

    if (elapsed < 400) {
        // Phase 1: sharp reverse
        pwmA = -(int)(robot.speedAvg * 0.8f);
        pwmB = -(int)(robot.speedAvg * 0.8f);
    } else if (elapsed < 800) {
        // Phase 2: differential pivot to break traction
        pwmA = -robot.speedSlow;
        pwmB =  robot.speedSlow;
    } else {
        LOG_INFO("STUCK: Escape complete, going IDLE.");
        robot.isStuckConfirmed = false;
        robot.actionStarted    = false;
        changeState(robot, IDLE);
    }
}

// ============================================================
// TRACTION CONTROL — Limit PWM on confirmed stall
// ============================================================
void applyTractionControl(int& pwmA, int& pwmB, Robot& robot) {
    if (robot.isStuckConfirmed) {
        pwmA = (int)(pwmA * 0.6f);
        pwmB = (int)(pwmB * 0.6f);
        LOG_DEBUG("TRACTION: Power reduced (stall detected).");
    }
}

// ============================================================
// SENTRY MODE — PIR-triggered turret tracking
// ============================================================
void handleSentryModeState(Robot& robot) {
    static unsigned long lastScanStep = 0;
    static int scanDir = 1;
    bool pirNow = (digitalRead(PIR) == HIGH);

    switch (robot.sentryState) {
        case SENTRY_IDLE:
            // Slow sweep while idle
            if (millis() - lastScanStep > SENTRY_SCAN_SPEED_MS) {
                robot.turretPanAngle = constrain(robot.turretPanAngle + scanDir, 30, 150);
                if (robot.turretPanAngle >= 150 || robot.turretPanAngle <= 30) scanDir *= -1;
                if (tourelle.isAttached()) tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);
                lastScanStep = millis();
            }

            // PIR leading edge → start tracking
            if (pirNow && !robot.lastPIRState) {
                LOG_INFO("SENTRY: Motion detected! Tracking.");
                robot.intruderAngle = robot.turretPanAngle;
                robot.sentryState = SENTRY_TRACKING;
                robot.lastActionTime = millis(); // Start tracking timer
                rumble_alert();
            }
            break;

        case SENTRY_TRACKING:
            // Slowly pan toward intruder angle
            if (robot.turretPanAngle < robot.intruderAngle)      robot.turretPanAngle++;
            else if (robot.turretPanAngle > robot.intruderAngle) robot.turretPanAngle--;
            if (tourelle.isAttached()) tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);

            // If PIR is active, track it. If active for > 1500 ms, trigger alarm.
            if (pirNow) {
                if (millis() - robot.lastActionTime > 1500) {
                    LOG_WARN("SENTRY: Intruder confirmed! Activating alarm.");
                    robot.sentryState = SENTRY_ALARM;
                    robot.lastActionTime = millis(); // Reuse for alarm duration
                }
            } else {
                // If PIR goes LOW, return to idle sweep
                if (robot.lastPIRState) {
                    LOG_INFO("SENTRY: Motion cleared, resuming sweep.");
                    robot.sentryState = SENTRY_IDLE;
                }
            }
            break;

        case SENTRY_ALARM: {
            // Alarm state: flash LEDs and play buzzer tone for 5 seconds
            if (millis() - robot.lastActionTime < 5000) {
                // Le clignotement est gere par la tache LED

                // Audible alarm: 2000Hz beeping (only trigger tone on state transition)
                static bool alarmToneActive = false;
                bool shouldBeep = (millis() % 400 < 150);
                if (shouldBeep && !alarmToneActive) {
                    buzzerBeep(2000, 150);
                    alarmToneActive = true;
                } else if (!shouldBeep && alarmToneActive) {
                    buzzerOff();
                    alarmToneActive = false;
                }
            } else {
                LOG_INFO("SENTRY: Alarm duration finished, returning to SENTRY_IDLE.");
                buzzerOff();
                robot.sentryState = SENTRY_IDLE;
            }
            break;
        }

        default:
            robot.sentryState = SENTRY_IDLE;
            break;
    }

    robot.lastPIRState = pirNow;
}

// ============================================================
// HEAD ANIMATIONS — Non-blocking timed shake / nod
// ============================================================
void handleHeadAnimation(Robot& robot, bool changeStateOnFinish) {
    if (robot.currentHeadAnimation == ANIM_NONE) return;
    if (!tourelle.isAttached())                   return;

    unsigned long elapsed = millis() - robot.headAnimStartTime;

    if (robot.currentHeadAnimation == ANIM_SHAKE_NO) {
        int phase = (elapsed / HEAD_SHAKE_NO_CYCLE_DURATION_MS) % 2;
        int angle = phase ? HEAD_SHAKE_NO_ANGLE_EXTREME_RIGHT : HEAD_SHAKE_NO_ANGLE_EXTREME_LEFT;
        tourelle.write(angle, robot.turretTiltAngle);

        if (elapsed > (unsigned long)(HEAD_SHAKE_NO_CYCLE_DURATION_MS * 2 * robot.headAnimCycles)) {
            robot.currentHeadAnimation = ANIM_NONE;
            tourelle.write(robot.servoNeutralTurret, robot.turretTiltAngle);
            if (changeStateOnFinish) changeState(robot, robot.stateBeforeHeadAnimation);
        }
    } else if (robot.currentHeadAnimation == ANIM_NOD_YES) {
        int phase = (elapsed / HEAD_NOD_YES_CYCLE_DURATION_MS) % 2;
        int tilt  = phase ? HEAD_NOD_YES_ANGLE_UP : HEAD_NOD_YES_ANGLE_DOWN;
        tourelle.write(robot.turretPanAngle, tilt);

        if (elapsed > (unsigned long)(HEAD_NOD_YES_CYCLE_DURATION_MS * 2 * robot.headAnimCycles)) {
            robot.currentHeadAnimation = ANIM_NONE;
            tourelle.write(robot.turretPanAngle, robot.servoNeutralTurret);
            if (changeStateOnFinish) changeState(robot, robot.stateBeforeHeadAnimation);
        }
    }
}

void handleAnimatingHeadState(Robot& robot) {
    handleHeadAnimation(robot, true);
}

// ============================================================
// GROUND CHECK — Tilt head down, measure cliff with laser
// ============================================================
void handleCheckingGroundState(Robot& robot, int& pwmA, int& pwmB) {
    pwmA = 0; pwmB = 0;

    switch (robot.groundCheckState) {
        case GC_START: {
            robot.lastActionTime = millis();
            static const int PAN[3] = {90, 60, 120};   // devant, puis devant chaque coin
            robot.turretPanAngle = PAN[robot.groundPoint];    // jamais la ou la tete regardait
            robot.turretTiltAngle = robot.servoAngleGround;
            if (tourelle.isAttached()) tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);
            robot.groundCheckState = GC_WAIT;
            break;
        }

        case GC_WAIT:
        case GC_CHECK: {
            // Il faut des mesures prises APRES l'arrivée du servo
            bool fresh = (int32_t)(robot.settledSampleMs - robot.lastActionTime) > 0;
            if (fresh && robot.settledCm <= robot.seuilVide) {
                // point suivant, ou fini si les trois voient le sol
                robot.groundCheckState = (++robot.groundPoint < 3) ? GC_START : GC_LOOK_UP;
                LOG_INFO("GC: sol vu au point %d : %d cm", robot.groundPoint, robot.settledCm);
            } else if (millis() - robot.lastActionTime > 800) {
                LOG_WARN("GC: vide (ou sol illisible) : %d cm", robot.settledCm);
                robot.cliffOffsetDeg = TURRET_LOW_ANGLE_IS_LEFT ? robot.turretPanAngle - 90
                                                                : 90 - robot.turretPanAngle;
                robot.groundCheckState = GC_START;
                robot.lastCliffCheckTime = millis();
                robot.turretTiltAngle = robot.servoNeutralTurret;
                if (tourelle.isAttached()) tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);
                changeState(robot, CLIFF_DETECTED);
                setLcdText(robot, "Vide devant !");
            }
            break;
        }

        case GC_LOOK_UP:
            robot.turretTiltAngle = robot.servoNeutralTurret;
            if (tourelle.isAttached()) tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);
            robot.lastActionTime   = millis();
            robot.groundCheckState = GC_FINISH;
            break;

        case GC_FINISH:
            if (millis() - robot.lastActionTime > 200) {
                robot.lastCliffCheckTime = millis();
                changeState(robot, robot.stateBeforeGroundCheck);
                robot.groundCheckState = GC_START;
            }
            break;
    }
}

// ============================================================
// STUCK DETECTION HELPER
// Returns true if the robot has been commanding movement for
// more than STUCK_DETECTION_TIMEOUT_MS without the ultrasonic
// distance changing — a reliable proxy for a physical stall.
// ============================================================
static bool detectStuck(Robot& robot) {
    const int   STUCK_DIST_DELTA_CM  = 3;   // Minimum distance change to consider "moving"
    const int   STUCK_MIN_PWM        = 80;   // Ignore if motors are barely powered

    static int   lastDusm     = 0;
    static unsigned long stuckTimer = 0;

    // Only relevant when driving forward under meaningful power
    if ((robot.currentPwmA < STUCK_MIN_PWM && robot.currentPwmB < STUCK_MIN_PWM) || robot.dusm <= 0) {
        lastDusm   = robot.dusm;
        stuckTimer = millis();
        return false;
    }

    if (stuckTimer == 0) {
        lastDusm   = robot.dusm;
        stuckTimer = millis();
        return false;
    }

    if (abs(robot.dusm - lastDusm) > STUCK_DIST_DELTA_CM) {
        // Robot is moving: reset the timer and snapshot
        lastDusm   = robot.dusm;
        stuckTimer = millis();
        return false;
    }

    // Distance not changing — check timeout
    if (millis() - stuckTimer > STALL_DETECTION_TIMEOUT_MS) {
        LOG_WARN("STUCK: No motion for %lu ms (dUSM=%d cm, PWM A=%d B=%d).",
                 millis() - stuckTimer, robot.dusm,
                 (int)robot.currentPwmA, (int)robot.currentPwmB);
        stuckTimer = millis(); // Reset to avoid hammering the log
        return true;
    }
    return false;
}

static GwStatus watchGround(Robot& robot) {
    return gwUpdate(robot.ground, millis(), robot.settledSampleMs, robot.settledCm, robot.seuilVide);
}

// Vitesse limitee tant qu'on surveille le sol, en gardant le rapport entre les roues
static void limitGroundSpeed(const Robot& robot, int& a, int& b) {
    int top = max(abs(a), abs(b));
    if (top <= robot.groundSpeed) return;
    a = a * robot.groundSpeed / top;
    b = b * robot.groundSpeed / top;
}

static void startGroundCheck(Robot& robot) {
    nav_ground_checked();
    Arret();                          // on ne roule pas pendant qu'on regarde
    robot.currentPwmA = 0;
    robot.currentPwmB = 0;
    robot.lastCliffCheckTime     = millis();
    robot.stateBeforeGroundCheck = robot.currentState;
    robot.groundCheckState       = GC_START;
    robot.groundPoint            = 0;
    robot.ground.callMs          = 0;     // la surveillance repartira de zero
    changeState(robot, CHECKING_GROUND);
}

// ============================================================
// MACRO-MODE: AUTONOMOUS (SMART_AVOIDANCE orchestration)
//
// Called every 10 ms from dispatchMode when the robot is in
// AUTONOMOUS_CONTROL navigation mode.
//
// Responsibilities:
//   • Forward motion + continuous obstacle watch
//   • Trigger SMART_AVOIDANCE avoidance sub-FSM on obstacle
//   • Trigger EMERGENCY_EVASION on bumper (handled pre-dispatch)
//   • Detect physical stall and trigger STUCK escape
//   • Cliff check on a periodic timer
// ============================================================
static void handleModeAutonomous(Robot& robot) {
    // Sans laser, ni obstacles ni vide : pas d'autonomie
    if (!robot.laserInitialized || robot.laserStale) {
        rumble_alert();
        setLcdText(robot, "Laser en panne");
        robot.currentNavMode = MANUAL_CONTROL;
        changeState(robot, IDLE);
        Arret();
        return;
    }

    // ----- Controle du sol a l'arret (si la surveillance en roulant est desactivee) -----
    if (!robot.groundAuto &&
        robot.currentState != CHECKING_GROUND &&
        robot.currentState != EMERGENCY_EVASION &&
        robot.currentState != STUCK &&
        robot.currentState != SMART_AVOIDANCE &&
        (!robot.brainEnabled || nav_is_driving()) &&
        nav_ground_check_due())
    {
        startGroundCheck(robot);
        return;
    }

    // ----- Stuck detection (only while driving forward) -----
    if (robot.currentState == MOVING_FORWARD || robot.currentState == FOLLOW_HEADING || robot.currentState == MAINTAIN_HEADING) {
        if (!robot.brainEnabled && !robot.isStuckConfirmed && detectStuck(robot)) {
            robot.isStuckConfirmed = true;
            changeState(robot, STUCK);
            return;
        }
    }

    // ----- Choc sans pare-chocs (accelerometre) -----
    if (robot.brainEnabled && robot.currentState == MOVING_FORWARD && nav_is_driving() &&
        detectImpactOrStall(robot)) {
        nav_bump(robot);
    }

    // ----- Main autonomous state dispatch -----
    int targetA = 0, targetB = 0;

    switch (robot.currentState) {

        // ----- Idle in autonomous mode: start moving forward -----
        case IDLE:
            if (millis() - robot.startTime > robot.initialAutonomousDelay) {
                LOG_INFO("AUTO: Leaving IDLE → MOVING_FORWARD");
                changeState(robot, MOVING_FORWARD);
            }
            break;

        // ----- Moving forward (detection dans le handler) -----
        case MOVING_FORWARD:
        case MAINTAIN_HEADING:
            handleMovingForwardState(robot, targetA, targetB);
            break;

        // ----- Follow heading using compass -----
        case FOLLOW_HEADING:
            handleFollowHeadingState(robot, targetA, targetB);
            break;

        // ----- Avoidance sub-FSM (non-blocking, step-per-tick) -----
        case SMART_AVOIDANCE:
        case OBSTACLE_AVOIDANCE:
            handleSmartAvoidanceState(robot, targetA, targetB);
            break;

        // ----- Emergency evasion (bumper impact / scan evasion) -----
        case EMERGENCY_EVASION:
            handleEmergencyEvasionState(robot, targetA, targetB);
            break;

        // ----- Physical stall escape -----
        case STUCK:
            handleStuckState(robot, targetA, targetB);
            break;

        // ----- Cliff detected: stop and back up slightly -----
        case CLIFF_DETECTED:
            if (!robot.actionStarted) {
                LOG_WARN("AUTO: Cliff! Reversing.");
                nav_hazard(CLIFF_AHEAD_CM, robot.cliffOffsetDeg);
                robot.lastActionTime = millis();
                robot.actionStarted  = true;
            }
            if (millis() - robot.lastActionTime < 600) {
                targetA = -robot.speedSlow;
                targetB = -robot.speedSlow;
            } else {
                robot.actionStarted = false;
                robot.stateBeforeEvasion = MOVING_FORWARD;
                preparePivot(robot, 180.0f);
                changeState(robot, EMERGENCY_EVASION, AVOID_IDLE);
            }
            break;

        // ----- Ground check tilt animation -----
        case CHECKING_GROUND:
            handleCheckingGroundState(robot, targetA, targetB);
            break;

        default:
            targetA = 0; targetB = 0;
            break;
    }

    // ----- Surveillance du sol en avancant -----
    bool forward = targetA > 0 && targetB > 0 &&
                   (robot.currentState == MOVING_FORWARD || robot.currentState == MAINTAIN_HEADING ||
                    robot.currentState == FOLLOW_HEADING);
    if (forward && robot.groundAuto) {
        GwStatus status = watchGround(robot);
        if (status == GW_DANGER) {          // on s'arrete et on verifie avant de conclure
            LOG_WARN("SOL: arret de controle, sol=%d cm, seuil=%d, tete=%d/%d, age=%lu ms",
                     robot.settledCm, robot.seuilVide, robot.turretPanAngle, robot.turretTiltAngle,
                     (unsigned long)(millis() - robot.settledSampleMs));
            startGroundCheck(robot);
            return;
        }
        if (status == GW_WAIT) {
            targetA = 0; targetB = 0;
            robot.currentPwmA = 0; robot.currentPwmB = 0;
        } else {
            limitGroundSpeed(robot, targetA, targetB);
        }
    }

    robot.dbgTargetA = targetA;
    robot.dbgTargetB = targetB;

    // ----- Apply speed ramp + motor calibration -----
    robot.currentPwmA = applySpeedRamp(robot, targetA, robot.currentPwmA);
    robot.currentPwmB = applySpeedRamp(robot, targetB, robot.currentPwmB);

    int finalA = (int)robot.currentPwmA;
    int finalB = (int)(robot.currentPwmB * robot.motorBCalibration);
    if (robot.controlInverted) { finalA *= -1; finalB *= -1; }

    applyTractionControl(finalA, finalB, robot);

    if (abs(finalA) < robot.minSpeedToMove && targetA == 0) finalA = 0;
    if (abs(finalB) < robot.minSpeedToMove && targetB == 0) finalB = 0;

    if (finalA == 0) motorA.motorStop();
    else motorA.motorGo(constrain(finalA, -PWM_MAX, PWM_MAX));
    if (finalB == 0) motorB.motorStop();
    else motorB.motorGo(constrain(finalB, -PWM_MAX, PWM_MAX));
}

// ============================================================
// MACRO-MODE: SENTRY (sentinel / watchdog mode)
//
// Robot is stationary. The turret sweeps slowly and reacts to
// the PIR sensor. A visual/audio alert is triggered on motion.
// Returning to MANUAL instantly stops the sentry scan.
// ============================================================
static void handleModeSentry(Robot& robot) {
    // Motors always stopped in sentry mode
    Arret();
    robot.currentPwmA = 0;
    robot.currentPwmB = 0;

    // Delegate PIR logic + turret sweep to the existing sentry state machine
    handleSentryModeState(robot);

    // Visual alert: LED effect is driven by led_fx.cpp in LedTask
    // via robot.currentState == SENTRY_MODE, no extra action needed here.
}

// ============================================================
// MACRO-MODE: MANUAL (joystick / Xbox controller)
//
// Input translation is done in XboxControllerBluepad::processControllers()
// which fills robot.manualTargetVelocity / manualTargetTurn / manualTargetSteeringAngle.
// This handler applies those targets with safety overrides.
// ============================================================
// Manuel : la protection ne joue qu'en avancant, stick de tourelle au repos
static void guardManualForward(Robot& robot, int& targetA, int& targetB) {
    bool forward = targetA > 0 && targetB > 0;
    if (!forward) { robot.ground.latched = false; return; }
    bool stickBusy = abs(robot.turretStickX) >= XBOX_TURRET_DEADZONE ||
                     abs(robot.turretStickY) >= XBOX_TURRET_DEADZONE;
    if (!robot.groundManual || !robot.laserInitialized || robot.laserStale || stickBusy) return;

    robot.turretManual = false;
    GwStatus status = watchGround(robot);
    if (status == GW_DANGER && !robot.ground.latched) {
        robot.ground.latched = true;
        rumble_alert();
        setLcdText(robot, "Vide devant !");
    }
    if (status != GW_OK || robot.ground.latched) {
        targetA = 0; targetB = 0;
        robot.currentPwmA = 0; robot.currentPwmB = 0;   // arret net, sans rampe
    } else {
        limitGroundSpeed(robot, targetA, targetB);
    }
}

static void handleModeManual(Robot& robot) {
    int targetA = 0, targetB = 0;

    switch (robot.currentState) {
        case MANUAL_COMMAND_MODE: {
            // Hard safety: bumper, ultrasonic < 5 cm, laser obstacle all block forward
            bool forwardBlocked =
                (robot.manualTargetVelocity > 0) &&
                (bumperPressed || frontBlocked(robot));

            if (forwardBlocked) {
                targetA = 0; targetB = 0;
                Servodirection.write(robot.servoNeutralDir);
                rumble_alert(); // Tactile feedback to pilot
                LOG_DEBUG("MANUAL: Forward blocked by safety.");
            } else {
                // Differential turn (triggers, or serial M:velocity,turn with non-zero turn)
                if (robot.manualTargetTurn != 0) {
                    calculateManualPwm(robot, targetA, targetB);
                } else {
                    // Ackermann: both motors at same velocity, servo steers
                    targetA = robot.manualTargetVelocity;
                    targetB = robot.manualTargetVelocity;
                }
            }
            guardManualForward(robot, targetA, targetB);
            break;
        }

        case EMERGENCY_EVASION:
            // An impact happened even in manual mode: run evasion then restore MANUAL
            handleEmergencyEvasionState(robot, targetA, targetB);
            break;

        case IDLE:
        default:
            targetA = 0; targetB = 0;
            break;
    }

    // Apply ramp + calibration
    robot.currentPwmA = applySpeedRamp(robot, targetA, robot.currentPwmA);
    robot.currentPwmB = applySpeedRamp(robot, targetB, robot.currentPwmB);

    int finalA = (int)robot.currentPwmA;
    int finalB = (int)(robot.currentPwmB * robot.motorBCalibration);
    if (robot.controlInverted) { finalA *= -1; finalB *= -1; }

    if (abs(finalA) < robot.minSpeedToMove && targetA == 0) finalA = 0;
    if (abs(finalB) < robot.minSpeedToMove && targetB == 0) finalB = 0;

    if (finalA == 0) motorA.motorStop();
    else motorA.motorGo(constrain(finalA, -PWM_MAX, PWM_MAX));
    if (finalB == 0) motorB.motorStop();
    else motorB.motorGo(constrain(finalB, -PWM_MAX, PWM_MAX));
}

// ============================================================
// MAIN ORCHESTRATOR — dispatchMode()
//
// Called ONCE per ControlTask tick (every 10 ms / 100 Hz).
// Safety intercepts must happen BEFORE this call in the task loop.
//
// Routing table:
//   Global states (Compass calibration, Head animations)
//   SENTRY_MODE         → handleModeSentry
//   MANUAL_CONTROL      → handleModeManual
//   AUTONOMOUS_CONTROL  → handleModeAutonomous
// ============================================================
void dispatchMode(Robot& robot) {
    // ── 1. Absolute Emergency Stop / Motor Cutoff ──────────────────────────
    if (robot.batteryIsCritical || !robot.motorPowerOn) {
        Arret();
        robot.currentPwmA = 0;
        robot.currentPwmB = 0;
        return;
    }

    // ── 2. Global Non-Movement States (Calibration, Head Animations) ───────
    if (robot.currentState == CALIBRATING_COMPASS) {
        calibrateCompass(robot);
        Arret();
        robot.currentPwmA = 0;
        robot.currentPwmB = 0;
        return;
    }

    if (robot.currentState == ANIMATING_HEAD) {
        handleAnimatingHeadState(robot);
        Arret();
        robot.currentPwmA = 0;
        robot.currentPwmB = 0;
        return;
    }

    // ── 3. SENTRY MODE Override ─────────────────────────────────────────────
    if (robot.currentState == SENTRY_MODE) {
        handleModeSentry(robot);
        return;
    }

    // ── 4. Main Navigation Mode Routing ─────────────────────────────────────
    switch (robot.currentNavMode) {
        case MANUAL_CONTROL:
            handleModeManual(robot);
            break;

        case AUTONOMOUS_CONTROL:
            handleModeAutonomous(robot);
            break;

        default:
            // Fallback: hard stop
            Arret();
            robot.currentPwmA = 0;
            robot.currentPwmB = 0;
            break;
    }
}

// ============================================================
// MODE TRANSITION — toggleAutonomousMode()
//
// Cleanly swaps MANUAL ↔ AUTONOMOUS.  Purges ALL intermediate
// state so no stale avoidance sub-state or manual velocity
// leaks through to the new mode.
//
// Mutex contract: caller must hold robotMutex when calling this.
// ============================================================
void toggleAutonomousMode(Robot& robot) {
    if (robot.currentNavMode == MANUAL_CONTROL) {
        // ── → AUTONOMOUS ────────────────────────────────────────────────────
        LOG_INFO("TRANSITION: MANUAL → AUTONOMOUS");

        robot.currentNavMode = AUTONOMOUS_CONTROL;

        // Restore default forward speed if it was zeroed
        if (robot.targetSpeed == 0) robot.targetSpeed = robot.speedAvg;

        // Re-centre the turret (non-blocking: just set target angle)
        robot.turretPanAngle  = 90;
        robot.turretTiltAngle = robot.servoNeutralTurret;
        if (tourelle.isAttached()) {
            tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);
        }

        // Reset avoidance FSM so it starts from a clean AVOID_INIT
        robot.obstacleAvoidanceState = AVOID_IDLE;
        robot.consecutiveAvoidManeuvers = 0;
        robot.evasionState  = EVADE_START;
        robot.actionStarted = false;

        percReset(robot.perc);
        nav_explore();

        // Purge manual consigns
        robot.manualTargetVelocity     = 0;
        robot.manualTargetTurn         = 0;
        robot.manualTargetSteeringAngle = robot.servoNeutralDir;
        Servodirection.write(robot.servoNeutralDir);

        // Ramp from 0 to avoid a jerk
        robot.currentPwmA = 0;
        robot.currentPwmB = 0;

        // Display updated mode (memory buffer write)
        setLcdText(robot, "Mode: Autonomous");

        // Verify nested mutex acquisition hierarchy: robotMutex (already held) -> i2cMutex
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            LOG_DEBUG("TRANSITION: Nested locks acquired (robotMutex -> i2cMutex).");
            xSemaphoreGive(i2cMutex);
        }

        changeState(robot, MOVING_FORWARD); // Begin driving immediately

    } else {
        // ── → MANUAL ────────────────────────────────────────────────────────
        LOG_INFO("TRANSITION: AUTONOMOUS → MANUAL");

        robot.currentNavMode = MANUAL_CONTROL;

        // Hard-stop motors: pilot must deliberately engage the joystick
        Arret();
        robot.currentPwmA = 0;
        robot.currentPwmB = 0;

        // Purge all autonomous sub-states
        robot.manualTargetVelocity      = 0;
        robot.manualTargetTurn          = 0;
        robot.manualTargetSteeringAngle = robot.servoNeutralDir;
        robot.obstacleAvoidanceState    = AVOID_IDLE;
        robot.evasionState              = EVADE_START;
        robot.isStuckConfirmed          = false;
        robot.actionStarted             = false;
        robot.consecutiveAvoidManeuvers = 0;

        // Re-centre steering servo immediately for predictable manual start
        Servodirection.write(robot.servoNeutralDir);

        // Re-centre turret (non-blocking)
        robot.turretPanAngle  = 90;
        robot.turretTiltAngle = robot.servoNeutralTurret;
        if (tourelle.isAttached()) {
            tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);
        }

        // Display updated mode (memory buffer write)
        setLcdText(robot, "Mode: Manuel");

        // Verify nested mutex acquisition hierarchy: robotMutex (already held) -> i2cMutex
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            LOG_DEBUG("TRANSITION: Nested locks acquired (robotMutex -> i2cMutex).");
            xSemaphoreGive(i2cMutex);
        }

        // Park in IDLE: the pilot actively chooses the next state via controller
        changeState(robot, IDLE);
    }
}

