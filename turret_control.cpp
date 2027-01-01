#include "hardware.h"
#include "robot.h"
#include "logger.h"
#include "navigation.h"

// --- Helper for Turret Pitch Stabilization ---
void stabilizeTurretTilt(Robot& robot) {
    if (!TURRET_STABILIZE) {
        robot.turretTiltAngle = robot.servoNeutralTurret;
        return;
    }
    // Use robot.currentPitch already updated in controlTask to avoid redundant I2C reads
    int targetTilt = 90 - (int)(robot.currentPitch * 0.8);
    robot.turretTiltAngle = constrain(targetTilt, 70, 110); // Physical limits of the servo
}

// Vitesse en degres par seconde selon l'inclinaison du stick. La courbe au carre
// donne de la precision pres du centre et de la vivacite en bout de course.
static float turretStickSpeed(int value) {
    if (abs(value) < XBOX_TURRET_DEADZONE) return 0.0f;
    float x = (float)(abs(value) - XBOX_TURRET_DEADZONE) / (XBOX_JOYSTICK_MAX - XBOX_TURRET_DEADZONE);
    if (x > 1.0f) x = 1.0f;
    float speed = XBOX_TURRET_MIN_SPEED + (XBOX_TURRET_MAX_SPEED - XBOX_TURRET_MIN_SPEED) * x * x;
    return value > 0 ? speed : -speed;
}

// Stick droit, comme une camera. Retourne true tant que le pilote a la main.
static bool manualTurret(Robot& robot) {
    // En autonome et en sentinelle, le robot a besoin de sa tourelle
    if (robot.currentState != IDLE && robot.currentState != MANUAL_COMMAND_MODE) {
        robot.turretManual = false;
        return false;
    }

    float dx = turretStickSpeed(robot.turretStickX);
    float dy = turretStickSpeed(robot.turretStickY);
    if (dx != 0 || dy != 0) {
        robot.turretManual = true;
        if (!tourelle.isAttached()) tourelle.attach();   // detachee a l'arret
    }
    if (!robot.turretManual || !tourelle.isAttached()) return robot.turretManual;

    uint32_t now = millis();
    uint32_t elapsed = now - robot.lastTurretUpdateTime;
    if (elapsed >= 15) {
        robot.lastTurretUpdateTime = now;
        float dt = min(elapsed, (uint32_t)20) / 1000.0f;   // pas de saut apres une pause

        // Positions fines : a basse vitesse on avance de moins d'un degre par pas.
        // Recalees si un autre code a deplace la tourelle.
        static float pan = 90.0f, tilt = 90.0f;
        if (lroundf(pan) != robot.turretPanAngle) pan = robot.turretPanAngle;
        if (lroundf(tilt) != robot.turretTiltAngle) tilt = robot.turretTiltAngle;

        pan = constrain(pan + (TURRET_LOW_ANGLE_IS_LEFT ? dx : -dx) * dt, 30.0f, 150.0f);
        // Stick haut/bas : pousser vers le haut (dy < 0) augmente l'angle, donc baisse la tete.
        // Remplacer "- dy" par "+ dy" pour le sens contraire.
        tilt = constrain(tilt - dy * dt, 70.0f, (float)robot.servoAngleGround);   // ANGLE_SOL

        robot.turretPanAngle = lroundf(pan);
        robot.turretTiltAngle = lroundf(tilt);
        tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);
    }
    return true;
}

// --- Main Turret Update Logic ---
void updateTurret(Robot& robot) {
    if (manualTurret(robot)) return;

    // 1. Guard: Check if servos are attached
    if (!tourelle.isAttached()) {
        return;
    }

    // Surveillance du sol en roulant : elle a la tete, sans limite de cadence
    if (gwActive(robot.ground, millis()) &&
        (robot.currentState == MOVING_FORWARD || robot.currentState == MAINTAIN_HEADING ||
         robot.currentState == FOLLOW_HEADING || robot.currentState == MANUAL_COMMAND_MODE)) {
        int offset = gwPan(robot.ground) - 90;
        robot.turretPanAngle = 90 + (TURRET_LOW_ANGLE_IS_LEFT ? offset : -offset);
        robot.turretTiltAngle = gwDown(robot.ground) ? robot.servoAngleGround : robot.servoNeutralTurret;
        if (!tourelle.isAttached()) tourelle.attach();
        tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);
        return;
    }

    // Ces états pilotent eux-mêmes la tourelle : ne rien écraser
    if (robot.currentState == CHECKING_GROUND || robot.currentState == SENTRY_MODE ||
        robot.currentState == SMART_AVOIDANCE || robot.currentState == OBSTACLE_AVOIDANCE ||
        robot.currentState == ANIMATING_HEAD || robot.currentState == EMERGENCY_EVASION) {
        return;
    }

    // 3. Normal updates at a fixed interval
    if (millis() - robot.lastTurretUpdateTime > 30) {
        robot.lastTurretUpdateTime = millis();

        // Stabilize tilt based on pitch
        stabilizeTurretTilt(robot);

        // Pan logic depends on the robot's state
        switch (robot.currentState) {
            case MOVING_FORWARD:
                if (robot.brainEnabled && robot.currentNavMode == AUTONOMOUS_CONTROL) {
                    robot.turretPanAngle = nav_gaze_pan();   // le cerveau choisit où regarder
                    robot.turretTiltAngle = nav_gaze_tilt(robot.turretTiltAngle);
                    break;
                }
                // sinon : balayage normal ci-dessous
            case FOLLOW_HEADING:
            case MAINTAIN_HEADING: {
                // Balayage par paliers : devant une fois sur deux, assez long pour mesurer
                static const int pattern[] = {90, 60, 90, 120};
                static uint8_t step = 0;
                static uint32_t stepAt = 0;
                if (millis() - stepAt >= 220) {
                    stepAt = millis();
                    step = (step + 1) % 4;
                }
                robot.turretPanAngle = pattern[step];
                break;
            }

            case MANUAL_COMMAND_MODE:
                if (robot.manualTargetVelocity != 0) {
                    // Look into the turn
                    if (abs(robot.manualTargetSteeringAngle - robot.servoNeutralDir) > 5) {
                        // Map steering angle to turret angle
                        int angleOffset = (robot.manualTargetSteeringAngle - robot.servoNeutralDir);
                        // If steering left (angle < neutral), look left (turret > 90)
                        // Note: Check if steering angle and turret angle directions match
                        int targetPan = 90 + (TURRET_LOW_ANGLE_IS_LEFT ? -1.2 : 1.2) * angleOffset;
                        robot.turretPanAngle = constrain(targetPan, 30, 150);
                    } else {
                        // Forward/Backward movement - gentle scan
                        robot.turretPanAngle += (1 * robot.turretScanDirection);
                        if (robot.turretPanAngle >= 105 || robot.turretPanAngle <= 75) {
                            robot.turretScanDirection *= -1;
                        }
                    }
                } else if (robot.manualTargetTurn != 0) {
                    // Pivoting in place - look in the direction of rotation
                    bool left = robot.manualTargetTurn > 0;
                    robot.turretPanAngle = (left == TURRET_LOW_ANGLE_IS_LEFT) ? 50 : 130;
                } else {
                    // Stopped - return to center
                    if (robot.turretPanAngle > 92) robot.turretPanAngle -= 2;
                    else if (robot.turretPanAngle < 88) robot.turretPanAngle += 2;
                    else robot.turretPanAngle = 90;
                }
                break;

            case TURNING_LEFT:
                robot.turretPanAngle = TURRET_LOW_ANGLE_IS_LEFT ? 45 : 135;
                break;
            case TURNING_RIGHT:
                robot.turretPanAngle = TURRET_LOW_ANGLE_IS_LEFT ? 135 : 45;
                break;

            case CALIBRATING_COMPASS:
                // Look forward or slightly down during calibration
                robot.turretPanAngle = 90;
                robot.turretTiltAngle = 100;
                break;

            case IDLE:
            default:
                // Gently return to center
                if (robot.turretPanAngle > 92) robot.turretPanAngle -= 1;
                else if (robot.turretPanAngle < 88) robot.turretPanAngle += 1;
                else robot.turretPanAngle = 90;
                break;
        }
        
        tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);
    }
}

