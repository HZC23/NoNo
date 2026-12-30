#ifndef CONFIG_H
#define CONFIG_H

// === DEBUG MODE ===
#define DEBUG_MODE true // Master switch for serial debug output

// ====================================================
// === CONFIGURATION ESP32-S3 LITE ===

// --- CARTE SD (Bus SPI1) ---
#define SD_CS_PIN     41
#define SD_SCK        39
#define SD_MISO       40
#define SD_MOSI       38

// --- BUS I2C ---
#define SDA_PIN       10
#define SCL_PIN       9

// --- SERVOMOTEURS (N'importe quelle pin PWM) ---
#define PINDIRECTION  1   // Servo Direction
#define PINTOURELLE_H 4   // Pan (swapped with V: GPIO 2 was wired to Tilt)
#define PINTOURELLE_V 2   // Tilt

// --- MOTEURS DC (Pont en H) ---
#define AIN1          17
#define AIN2          18
#define BIN1          16
#define BIN2          8
#define PWMA          11  // Vitesse moteur A (TB6612FNG)
#define PWMB          12  // Vitesse moteur B
#define MOTOR_STBY    13  // HIGH = driver actif

// --- CAPTEURS ---
#define TRIGGER       6 // Moved from 38
#define ECHO          7 // Moved from 39
#define VBAT          5 // Entrée Analogique
#define PIR           14 // Moved from 40
#define INTERUPTPIN   21 // Bumper switch for collision detection
#define PIN_MOTOR_SWITCH 15 // Switch to detect motor power state

// --- SORTIES ---
#define NEOPIXEL_PIN  48   // Souvent la LED intégrée sur le S3
#define NEOPIXEL_COUNT 4
#define BUZZER_PIN    42
#define PIN_PHARE     45
// ====================================================

#define PWM_MAX 255 // Max PWM value for motors

// --- Default Movement Parameters (Overridden by config.txt) ---
#define VITESSE_LENTE 150           // Reduced speed for precision maneuvers
#define VITESSE_MOYENNE 200         // Standard forward speed (PWM 0-255)
#define VITESSE_ROTATION 200        // Speed applied during in-place rotations
#define VITESSE_ROTATION_MAX 200    // Maximum allowable rotation speed
#define MIN_SPEED_TO_MOVE 60        // Minimum PWM value required to overcome friction
#define TOLERANCE_VIRAGE 2.0        // Acceptable heading error in degrees
#define Kp_HEADING 1.5              // Proportional gain for heading correction (steering sensitivity)
#define CALIBRATION_MOTEUR_B 1.0    // Multiplier to balance Motor B speed relative to Motor A
#define SEUIL_BASCULE_DIRECTION 30.0 // Angle threshold to switch between steering and pivoting
#define ACCEL_RATE 0.15f            // Acceleration smoothing factor
#define DIFF_STRENGTH 1.2f          // Strength of the electronic differential
#define FWD_DIFF_COEFF 1.4f         // Coefficient for 4WD differential

// --- Default Servo Parameters (Overridden by config.txt) ---
#define NEUTRE_DIRECTION 93         // Servo angle for straight steering (center)
#define NEUTRE_TOURELLE 90          // Servo angle for centered turret
#define SERVO_DIR_MIN 8             // Minimum mechanical limit for steering servo
#define SERVO_DIR_MAX 172           // Maximum mechanical limit for steering servo
#define ANGLE_TETE_BASSE 120        // Angle for "head down" position
#define ANGLE_SOL 140               // Angle for looking directly at the ground

// --- Default Obstacle Avoidance Parameters (Overridden by config.txt) ---
#define AVOID_BACKUP_DURATION_MS 1000 // Time (ms) to reverse when avoiding an obstacle
#define MIN_DIST_FOR_VALID_PATH 40    // Minimum distance (cm) required to consider a path valid
#define ULTRASONIC_OBSTACLE_THRESHOLD_CM 10 // Ultrasonic obstacle threshold in cm
#define LASER_OBSTACLE_THRESHOLD_CM 20   // Laser obstacle threshold in cm

// --- Default Turret Parameters (Overridden by config.txt) ---
#define TURRET_MOVE_TIME_MS 300     // Duration (ms) allocated for turret movement
#define SCAN_DELAY_MS 50            // Delay between turret scan steps
#define ANGLE_PENALTY_FACTOR 1.5f   // Penalty for angles further from the center.

// --- Default Cliff Detection Parameters (Overridden by config.txt) ---
#define SEUIL_VIDE 50               // Sensor threshold to detect a drop-off/cliff
#define CLIFF_CHECK_DISTANCE_CM 12   // controle du sol tous les 12 cm
#define CLIFF_AHEAD_CM 30            // du centre du robot au point vise au sol : a MESURER
#define CLIFF_CHECK_TURN_DEG 30      // et apres avoir change de cap
#define TURRET_TILT_INVERTED 1       // 1 : le servo haut-bas est monte a l'envers
#define TURRET_STABILIZE 0           // 1 : tete recalee sur l'accelerometre (tremble en roulant)
#define ACCEL_ODO_CORRECT 1          // 0 : l'accelerometre mesure sans rien corriger
#define HOME_TIMEOUT_MS 300000UL     // abandon du retour apres 5 minutes
#define RUMBLE_ALERT_MS 250
#define RUMBLE_ALERT_POWER 255
#define RUMBLE_SOFT_MS 80
#define RUMBLE_SOFT_POWER 110

// --- Default Laser Sensor Parameters (Overridden by config.txt) ---
#define VL53L1X_TIMING_BUDGET_US 50000          // Time budget (us) for laser sensor measurement
#define VL53L1X_INTER_MEASUREMENT_PERIOD_MS 50  // Interval (ms) between laser measurements

// --- Default Initialization Parameters (Overridden by config.txt) ---
#define INITIAL_AUTONOMOUS_DELAY_MS 10000       // Delay (ms) before autonomous mode starts

// === Other Constants ===
#define INITIAL_CAP 0
#define INITIAL_NCAP 0
#define SCAN_H_START_ANGLE 0
#define SCAN_H_END_ANGLE 180
#define SCAN_H_STEP 10
#define SCAN_DISTANCE_ARRAY_SIZE 181 // To hold angles 0-180 inclusive
#define COMPASS_IS_INVERTED false // Mettre à true si la boussole est montée à l'envers
#define MM_PER_CM 10 // Conversion factor for millimeters to centimeters

// --- Sensor Task Parameters ---
#define ULTRASONIC_PING_INTERVAL_MS 60 // Minimum time between pings
#define ULTRASONIC_PULSE_TIMEOUT_US 25000 // Max wait time for echo in µs (25ms ~ 4.3m)
#define ULTRASONIC_TRIGGER_PULSE_LOW_US 2
#define ULTRASONIC_TRIGGER_PULSE_HIGH_US 10
#define ULTRASONIC_DURATION_TO_CM_DIVISOR 58
#define ULTRASONIC_ERROR_VALUE -1
#define MAX_ULTRASONIC_DISTANCE_CM 400

// --- Timing & Delays ---
#define CUSTOM_MESSAGE_DURATION_MS 5000 // Duration for custom LCD messages
#define STALL_DETECTION_TIMEOUT_MS 7000 // Timeout to detect if robot is stuck
#define IMPACT_DETECTION_THRESHOLD 25000 // Threshold for accelerometer jerk to detect impact. Higher value means less sensitive.
#define BUMPER_DEBOUNCE_DELAY_MS 50 // Debounce delay for the bumper interrupt
#define IMPACT_THRESHOLD_COUNT 3 // Number of consecutive high-jerk readings to trigger an impact

// --- Sentry Mode Parameters ---
#define SENTRY_SCAN_SPEED_MS 50
#define SENTRY_DETECTION_RANGE_CM 150


// === COMPASS CONSTANTS ===
#define COMPASS_READ_INTERVAL_MS 50
#define COMPASS_CALIBRATION_DURATION_MS 15000
#define COMPASS_CALIBRATION_TIMEOUT_MS 30000 // Max time to stay in calibration state
#define COMPASS_CALIBRATION_VALIDATION_THRESHOLD 500
#define COMPASS_MIN_INT16 -32768
#define COMPASS_MAX_INT16 32767
#define CARDINAL_NORTH_LOWER 337.5
#define CARDINAL_NORTH_UPPER 22.5
#define CARDINAL_NORTHEAST_UPPER 67.5
#define CARDINAL_EAST_UPPER 112.5
#define CARDINAL_SOUTHEAST_UPPER 157.5
#define CARDINAL_SOUTH_UPPER 202.5
#define CARDINAL_SOUTHWEST_UPPER 247.5
#define CARDINAL_WEST_UPPER 292.5

// === BATTERY CONFIGURATION ===
#define CRITICAL_BATTERY_LEVEL 1
#define BATTERY_TYPE_LIPO 0
#define BATTERY_TYPE_NIMH 1

// Select your battery type here
#define SELECTED_BATTERY_TYPE 1 // 0 for LiPo, 1 for NiMH
// Voltage for 2S LiPo
#define LIPO_MAX_VOLTAGE 8.4
#define LIPO_MIN_VOLTAGE 6.0

// Voltage for 6-cell NiMH (7.2V nominal)
#define NIMH_MAX_VOLTAGE 8.4 // 1.4V per cell, fully charged
#define NIMH_MIN_VOLTAGE 6.0 // 1.0V per cell, discharged

#define LOW_BATTERY_THRESHOLD 20 // %
#define RECHARGED_THRESHOLD 30   // % Threshold to exit low battery state (hysteresis)
#define CRITICAL_BATTERY_HYSTERESIS_MS 2000 // ms duration before triggering critical battery state


#define SERIAL_BAUD_RATE 115200
#define LCD_I2C_ADDR 0x60
#define LCD_ROWS 2

#define LCD_LINE_LENGTH 16
#define JSON_DOC_SIZE 200
#define CMD_BUFFER_SIZE 160 // assez pour une ligne de config.txt avec son commentaire
#define MAX_LCD_TEXT_LENGTH 256
#define SCROLL_DELAY_MS     2500 // The display time of each page (in ms)
#define LCD_IDLE_TIMEOUT_MS 10000 // 5 seconds of inactivity before jokes start
#define LCD_JOKE_INTERVAL_MS 5000 // Change joke every 5 seconds if still idle


#define MAX_CONSECUTIVE_AVOID_MANEUVERS 3

// === LCD MESSAGES ===
#define LCD_TYPEWRITER_DELAY_MS 50
#define LCD_STARTUP_MESSAGE_1 "Je suis Nono"
#define LCD_STARTUP_MESSAGE_2 "Paré à exploser"
#define LCD_STARTUP_MESSAGE_3 "...explorer pardon"


// === HEAD ANIMATIONS ===
#define HEAD_SHAKE_NO_ANGLE_EXTREME_LEFT 135
#define HEAD_SHAKE_NO_ANGLE_EXTREME_RIGHT 45
#define HEAD_SHAKE_NO_CYCLE_DURATION_MS 200
#define HEAD_NOD_YES_ANGLE_UP 70
#define HEAD_NOD_YES_ANGLE_DOWN 110
#define HEAD_NOD_YES_CYCLE_DURATION_MS 200


// === LOOP REGULATOR ===
#define LOOP_TARGET_FREQUENCY 100 // Target frequency for the main loop in Hz
#define LOOP_TARGET_PERIOD_MS (1000 / LOOP_TARGET_FREQUENCY)


// === NON-VOLATILE STORAGE (NVS) ===
#define NVS_NAMESPACE "nono-cfg"
#define NVS_COMM_MODE_KEY "comm_mode"

// === COMMUNICATION MODE CONFIGURATION ===
// Change this to select the default communication mode at startup
// See CommunicationMode enum below for valid options
// This will be defined after the enum declaration

// Keys for compass calibration data
#define NVS_COMPASS_MAGIC_KEY "cps_magic"
#define NVS_COMPASS_OFFSET_KEY "cps_offset"
#define NVS_COMPASS_CALIBRATED_KEY "cps_calib"
#define NVS_MAG_MIN_X_KEY "mag_min_x"
#define NVS_MAG_MIN_Y_KEY "mag_min_y"
#define NVS_MAG_MIN_Z_KEY "mag_min_z"
#define NVS_MAG_MAX_X_KEY "mag_max_x"
#define NVS_MAG_MAX_Y_KEY "mag_max_y"
#define NVS_MAG_MAX_Z_KEY "mag_max_z"
#define NVS_MAGIC_VALUE 12345





// === RTOS & TASK CONSTANTS ===
#define BLUETOOTH_TASK_STACK_SIZE 10000
#define BLUETOOTH_TASK_PRIORITY 1
#define BLUETOOTH_TASK_CORE_ID 0
#define BLUETOOTH_TASK_DELAY_MS 10
#define MUTEX_WAIT_TICKS 10
#define APP_FAILSAFE_TIMEOUT_MS 500

// === XBOX CONTROLLER CONSTANTS ===
#define GAMEPAD_NAME "Xbox Wireless Controller" // The name of your BLE Gamepad. Adjust if necessary.
#define XBOX_JOYSTICK_DEADZONE 10 // Deadzone for joystick to prevent drift (0-127)
#define XBOX_JOYSTICK_MIN -512
#define XBOX_JOYSTICK_MAX 511
#define XBOX_SPEED_INCREMENT 10
#define XBOX_TRIGGER_MAX 1023
#define XBOX_TRIGGER_DEADZONE 30        // gachettes (0-1023) : repos
#define XBOX_TRIGGER_WAKE 150           // gachettes : seuil pour sortir de la sentinelle
#define XBOX_TURRET_DEADZONE 80         // stick droit (-512..511) : la tourelle ne derive pas
#define XBOX_TURRET_MAX_STEP 3          // degres par pas de 30 ms, stick a fond

// === XBOX CONTROLLER BUTTON MAPPINGS ===
// Conduite : RT avancer, LT reculer, stick gauche direction, LB / RB pivoter.
// Tourelle : stick droit regarder, clic du stick droit (R3) recentrer.
// MISC_BUTTON_BACK = bouton Affichage, MISC_BUTTON_HOME = bouton Menu.
// Le bouton Xbox reste libre.
#define XBOX_BTN_EMERGENCY_STOP       BUTTON_B          // toujours actif, meme avec Affichage
#define XBOX_BTN_TOGGLE_MANUAL        BUTTON_Y
#define XBOX_BTN_TOGGLE_EXPLORE       BUTTON_A
#define XBOX_BTN_FOLLOW               BUTTON_X
#define XBOX_BTN_PIVOT_LEFT           BUTTON_SHOULDER_L
#define XBOX_BTN_PIVOT_RIGHT          BUTTON_SHOULDER_R
#define XBOX_BTN_TOGGLE_HEADLIGHT     BUTTON_THUMB_L
#define XBOX_BTN_CENTER_TURRET        BUTTON_THUMB_R
#define XBOX_BTN_TOGGLE_SENTRY        MISC_BUTTON_HOME  // Menu
#define XBOX_DPAD_SPEED_UP            DPAD_UP
#define XBOX_DPAD_SPEED_DOWN          DPAD_DOWN
#define XBOX_DPAD_GO_HOME             DPAD_LEFT
#define XBOX_DPAD_SET_HOME            DPAD_RIGHT

// --- Avec Affichage maintenu (reglages rares ou risques) ---
#define XBOX_BTN_MODIFIER             MISC_BUTTON_BACK  // Affichage
#define XBOX_VIEW_DPAD_LCD_MODE       DPAD_UP
#define XBOX_VIEW_DPAD_JOKE           DPAD_DOWN         // a l'arret seulement
#define XBOX_VIEW_BTN_CALIBRATE       BUTTON_A
#define XBOX_VIEW_BTN_ERASE_MAP       BUTTON_X
#define XBOX_VIEW_BTN_PRINT_MAP       BUTTON_Y


// === SAFETY & PERSISTENT MODE ===
#define ENABLE_PERSISTENT_MODE false // Set to true to make the robot continue its last action on disconnect. Use with caution!
#define LCD_PERSISTENT_MODE_ACTIVE "Persistent Mode!" // LCD message when persistent mode is active


// === STATE & MODE DEFINITIONS ===
enum RobotState {
  IDLE,
  MOVING_FORWARD,
  MOVING_BACKWARD,
  TURNING_LEFT,
  TURNING_RIGHT,
  OBSTACLE_AVOIDANCE,
  WAITING_FOR_TURRET,
  FOLLOW_HEADING,
  MAINTAIN_HEADING,
  
  BACKING_UP_OBSTACLE, // New state for backing up from obstacle
  SCANNING_FOR_PATH,   // New state for scanning for a new path
  TURNING_TO_PATH,     // New state for turning to the new path
  SMART_TURNING,
  CALIBRATING_COMPASS,
  SMART_AVOIDANCE,
  SENTRY_MODE,
  CHECKING_GROUND,
  CLIFF_DETECTED,
  ANIMATING_HEAD,
  GAMEPAD_CONTROL,
  MANUAL_COMMAND_MODE, // New state for unified manual command handling
  EMERGENCY_EVASION, // State for bumper-triggered escape maneuver
  STUCK                // State for when stall is detected
} ;

enum NavigationMode {
  MANUAL_CONTROL,
  AUTONOMOUS_CONTROL
};

enum ObstacleAvoidanceState {
  AVOID_IDLE,               // Not currently avoiding
  AVOID_INIT,               // Starting state, stop and prepare to scan
  AVOID_QUICK_SCAN_LEFT,    // Point turret left
  AVOID_QUICK_SCAN_RIGHT,   // Point turret right
  AVOID_EVALUATE_QUICK_SCANS, // Decide if a quick escape is possible
  AVOID_PERFORM_FULL_SCAN,  // No quick escape, do a full 180-degree scan
  AVOID_EVALUATE_FULL_SCAN, // Find the best/widest path from the full scan
  AVOID_TURN_TO_PATH,       // Turning towards the chosen escape path
  AVOID_MOVE_FORWARD,       // Moving forward through the chosen path
  AVOID_RETREAT_TURN,       // Trapped, turn around 180 degrees
  AVOID_RETREAT_MOVE,       // Trapped, move forward after turning around
  AVOID_BACKUP_STUCK        // Backup maneuver if physically stuck
};

enum GroundCheckState {
  GC_START,
  GC_LOOK_DOWN,
  GC_WAIT,
  GC_CHECK,
  GC_LOOK_UP,
  GC_FINISH
};

enum HeadAnimationType { ANIM_NONE, ANIM_SHAKE_NO, ANIM_NOD_YES };

enum SentryState {
  SENTRY_IDLE,
  SENTRY_SCAN_START,
  SENTRY_SCAN_STEP,
  SENTRY_TRACKING,
  SENTRY_ALARM
};

enum CommunicationMode {
  COMM_MODE_SERIAL,
  COMM_MODE_XBOX
};

// === COMMUNICATION MODE DEFAULT (defined after enum) ===
// Change this to select the default communication mode at startup
#define DEFAULT_COMM_MODE COMM_MODE_XBOX  // COMM_MODE_XBOX or COMM_MODE_SERIAL

// Enum for the sub-states of the emergency evasion maneuver
enum EvasionState {
  EVADE_START,
  EVADE_BACKUP,
  EVADE_PIVOT,
  EVADE_FINISH
};

#endif // CONFIG_H