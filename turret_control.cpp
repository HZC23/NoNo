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

static int turretStickStep(int value) {
    if (abs(value) < XBOX_TURRET_DEADZONE) return 0;
    int step = map(abs(value), XBOX_TURRET_DEADZONE, XBOX_JOYSTICK_MAX, 1, XBOX_TURRET_MAX_STEP);
    step = constrain(step, 1, XBOX_TURRET_MAX_STEP);
    return value > 0 ? step : -step;
}

// Stick droit, comme une camera. Retourne true tant que le pilote a la main.
static bool manualTurret(Robot& robot) {
    // En autonome et en sentinelle, le robot a besoin de sa tourelle
    if (robot.currentState != IDLE && robot.currentState != MANUAL_COMMAND_MODE) {
        robot.turretManual = false;
        return false;
    }

    int dx = turretStickStep(robot.turretStickX);
    int dy = turretStickStep(robot.turretStickY);
    if (dx != 0 || dy != 0) {
        robot.turretManual = true;
        if (!tourelle.isAttached()) tourelle.attach();   // detachee a l'arret
    }
    if (!robot.turretManual || !tourelle.isAttached()) return robot.turretManual;

    if (millis() - robot.lastTurretUpdateTime > 30) {
        robot.lastTurretUpdateTime = millis();
        robot.turretPanAngle = constrain(robot.turretPanAngle + (TURRET_LOW_ANGLE_IS_LEFT ? dx : -dx), 30, 150);
        // stick vers le haut = valeur negative = angle plus petit (ANGLE_SOL est grand)
        robot.turretTiltAngle = constrain(robot.turretTiltAngle + dy, 70, 140);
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

void syncTurretWithSteering(int steeringAngle) {
    // Deprecated in favor of internal updateTurret logic for consistency,
    // but kept for compatibility if needed.
    int headAngle = 90 + (steeringAngle - 90) * 1.2;
    tourelle.write(constrain(headAngle, 30, 150), 90);
}
