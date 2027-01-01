#ifndef ROBOT_H
#define ROBOT_H

#include "ground_watch.h"
#include <Arduino.h>
#include "config.h"
#include "perception.h"
#include <LSM303.h> // Required for the vector type in the Robot struct

enum LcdAnimationState {

    ANIM_IDLE,

    ANIM_SCROLLING_MESSAGE,

    ANIM_JOKE_DISPLAY,

};



enum LcdInfoMode {

    LCD_INFO_SIMPLE,

    LCD_INFO_SENSORS,

};



// Structure to hold the robot's state

struct Robot {

    // State Machine

    RobotState currentState;

    ObstacleAvoidanceState obstacleAvoidanceState;

    EvasionState evasionState = EVADE_START;

    GroundCheckState groundCheckState = GC_START;

    SentryState sentryState = SENTRY_IDLE;

    RobotState stateBeforeGroundCheck = IDLE;

    RobotState stateBeforeEvasion = IDLE;



    HeadAnimationType currentHeadAnimation = ANIM_NONE;

    unsigned long headAnimStartTime = 0;

    int headAnimCycles = 0; // Number of times to repeat the animation (e.g., 1 for a single nod, 3 for three shakes)

    RobotState stateBeforeHeadAnimation = IDLE; // Store the state before starting an animation



    NavigationMode currentNavMode = MANUAL_CONTROL;

    CommunicationMode activeCommMode = COMM_MODE_SERIAL;




    unsigned long lastActionTime = 0;

    unsigned long lastAppCommandTime = 0;

    bool actionStarted = false;

    int consecutiveAvoidManeuvers = 0;

    unsigned long turretMoveStartTime = 0;




    // Motion

    int targetSpeed = 0;

    int manualTargetVelocity = 0; // New: Stores target velocity for manual commands

    int manualTargetTurn = 0;     // New: Stores target turn for manual commands

    int manualTargetSteeringAngle = 0; // Stores the target steering angle for Ackermann steering



    int speedAvg; // Default average speed

    int speedSlow;   // Default slow speed

    int initialSpeedAvg; // Stores the initial average speed (from config or default)

    int initialSpeedSlow;   // Stores the initial slow speed (from config or default)

    int speedRotation; // Default rotation speed, loaded from config

    float turnTolerance; // Default turn tolerance, loaded from config



    bool hasReculed = false;

    bool controlInverted = true; // Flag for control inversion


    // isStuckConfirmed: Flag set to true when the robot detects it is physically stuck (e.g., against a wall)

    //                   Used for traction control and escape maneuvers.

    bool isStuckConfirmed = false;


    //                      Used by power steering to provide more power during sharp turns.





    // Motion Physics

    float motorBCalibration;

    int minSpeedToMove;

    float accelRate;



    float currentPwmA = 0;

    float currentPwmB = 0;







    // Navigation

    float capCibleRotation;

    int cap;



    // Servos

    int servoNeutralDir;

    int servoNeutralTurret;

    int servoDirMin;

    int servoDirMax;


    int servoAngleGround;



    // Battery

    bool batteryIsLow = false;

    bool batteryIsCritical = false;



    // SD Card

    bool sdCardReady = false;

    // Outputs
    bool headlightOn = false;
    bool motorPowerOn = true; // State of the motor power switch

    // Sensors
    int dusm = 0; // Distance UltraSon Mesuree

    int distanceLaser = 0;

    bool obstacleDetectedByLaser = false;

    bool laserInitialized = false;

    unsigned long laserTimingBudget;

    unsigned long laserInterMeasurementPeriod;






    // Cliff Detection

    unsigned long lastCliffCheckTime;

    int seuilVide;

    

    // Horizon Stabilization

    float currentPitch = 0.0;



    // Sentry Mode

    bool lastPIRState = LOW;

    int intruderAngle = 0;



    // Curious Mode (Idle Animation)

    int curiousTargetH;

    int curiousTargetV;



    // Scanning

    int currentScanAngleH;


    unsigned long lastScanTime;








    // Perception et évitement
    Perception perc;
    uint32_t settledSampleMs = 0;   // dernière mesure laser prise tourelle immobile
    int      settledCm = 0;
    float    evadeOffsetDeg = 0;    // + = droite
    int      blockedCount = 0;
    uint32_t lastBlockedMs = 0;
    bool     alternateLeft = true;

    int      brainEnabled = 1;      // 0 : ancien évitement réactif
    int      brainHalfWidth = 12;   // demi-largeur + marge (cm)
    int      brainTrack = 15;       // voie entre roues (cm)
    int      brainSteerMax = 30;    // braquage en autonome ; négatif si le servo part à l'envers
    int      brainUseCompass = 1;
    int      ledBrightness = 100;   // cfg:LUMINOSITE_LED
    int      soundsEnabled = 1;     // cfg:SONS
    int      batteryPercent = 100;  // mis a jour par updateBatteryStatus()
    uint32_t speedGaugeUntil = 0;   // jauge de vitesse sur les LED
    bool     laserStale = false;    // plus aucune mesure depuis 2 s
    int      groundAuto = 1;        // cfg:SOL_EN_ROULANT
    int      groundManual = 1;      // cfg:SOL_EN_MANUEL
    int      groundSpeed = 160;     // cfg:VITESSE_SOL, vitesse maximale en surveillant le sol
    GroundWatch ground;
    int      autoLog = 1;           // cfg:LOG_AUTO
    int      swapMotors = 0;        // cfg:MOTEURS_PERMUTES
    int      compassMirrored = 0;   // cfg:BOUSSOLE_MIROIR
    int      dbgTargetA = 0, dbgTargetB = 0;   // consignes du mode auto, pour le journal
    int      turretInverted = 0;    // 1 si la tourelle tourne à l'envers
    unsigned long serialFailsafeMs = 2000;
    bool     mapRequested = false;
    bool     serialDriving = false;

    // Turret
    int turretPanAngle = 90;
    int turretTiltAngle = 90;
    int turretScanDirection = 1;
    int turretStickX = 0;       // stick droit (-512..511)
    int turretStickY = 0;
    int groundPoint = 0;        // controle du sol : point en cours (devant, puis les deux cotes)
    int cliffOffsetDeg = 0;     // cote du vide vu (+ = droite)
    bool turretManual = false;  // vrai : la tourelle reste ou le pilote l'a mise
    unsigned long turretScanDelay;
    unsigned long lastTurretUpdateTime;



    // Obstacle Avoidance

    unsigned long avoidBackupDuration;

    int minDistForValidPath;



    // Compass Calibration

    bool compassInitialized = false;

    bool compassCalibrated = false;



    bool compassInverted = false;

    float compassOffset = 0.0;

    LSM303::vector<int16_t> magMin = {32767, 32767, 32767};

    LSM303::vector<int16_t> magMax = {-32768, -32768, -32768};



// LCD

    char lcdText[MAX_LCD_TEXT_LENGTH + 1];

    unsigned long customMessageSetTime = 0; 

    LcdAnimationState lcdAnimationState = ANIM_IDLE;

    LcdInfoMode lcdInfoMode = LCD_INFO_SIMPLE;

    bool lcdLogsEnabled = true;

    

    unsigned long lastLcdUpdateTime = 0;

    unsigned long lastJokeDisplayTime = 0;

    unsigned long lastLcdPageTime = 0;

    int currentPage = 0;

    int lcdMessageTotalPages = 0;



    // Profiling

    unsigned long loopStartTime, loopEndTime;

    unsigned long terminalTime, sensorTaskTime, motorControlTime;

    unsigned long lastReportTime = 0;

    const unsigned long reportInterval = 2000;



    // Initialization

    unsigned long startTime;

    unsigned long initialAutonomousDelay;

    unsigned long lastCompassReadTime;

};

// --- Global Robot Instance ---
extern Robot robot;

// --- Function to initialize robot default values ---
void initializeRobot(Robot& robot);


#endif // ROBOT_H