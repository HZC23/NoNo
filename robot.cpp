#include "robot.h"
#include "config.h"

void initializeRobot(Robot& robot) {
    robot.speedAvg = VITESSE_MOYENNE;
    robot.targetSpeed = 0; // Initialize at 0, will be set by modes
    robot.speedSlow = VITESSE_LENTE;
    robot.speedRotation = VITESSE_ROTATION;
    robot.turnTolerance = TOLERANCE_VIRAGE;
    robot.motorBCalibration = CALIBRATION_MOTEUR_B;
    robot.minSpeedToMove = MIN_SPEED_TO_MOVE;
    robot.accelRate = ACCEL_RATE;
    robot.servoNeutralDir = NEUTRE_DIRECTION;
    robot.servoNeutralTurret = NEUTRE_TOURELLE;
    robot.servoDirMin = SERVO_DIR_MIN;
    robot.servoDirMax = SERVO_DIR_MAX;
    robot.servoAngleGround = ANGLE_SOL;
    robot.avoidBackupDuration = AVOID_BACKUP_DURATION_MS;
    robot.minDistForValidPath = MIN_DIST_FOR_VALID_PATH;
    robot.turretScanDelay = SCAN_DELAY_MS;
    robot.turretPanAngle = 90;
    robot.turretTiltAngle = 90;
    robot.turretScanDirection = 1;
    robot.lastTurretUpdateTime = 0;
    robot.seuilVide = SEUIL_VIDE;
    robot.laserTimingBudget = VL53L1X_TIMING_BUDGET_US;
    robot.laserInterMeasurementPeriod = VL53L1X_INTER_MEASUREMENT_PERIOD_MS;
    robot.initialAutonomousDelay = INITIAL_AUTONOMOUS_DELAY_MS;
    robot.compassInverted = COMPASS_IS_INVERTED;
    robot.currentState = IDLE;
    robot.obstacleAvoidanceState = AVOID_IDLE;
    robot.activeCommMode = DEFAULT_COMM_MODE;
    robot.cap = 0;
    robot.capCibleRotation = 0.0f;
    robot.lastCliffCheckTime = 0;
    robot.lastCompassReadTime = 0;
    robot.currentScanAngleH = 90;
    robot.lastScanTime = 0;
    robot.lcdText[0] = '\0';
    percReset(robot.perc);
}
