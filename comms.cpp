#include "comms.h"
#include "robot.h"
#include "logger.h"
#include "navigation.h"
#include "hardware.h" // For hardware objects used by xbox controller and others
#include "battery_utils.h"
#include "config_store.h"
#include "lcd_text.h"
#include <ArduinoJson.h>
#include <Preferences.h>
#include <cstring>  // For strcasecmp, strncpy, strcmp, strchr

// --- Global Xbox Controller Instance ---
XboxControllerBluepad xboxController(robot);

// --- Xbox Controller Static Member Definitions ---
Robot* XboxControllerBluepad::robot_ptr = nullptr;
ControllerPtr XboxControllerBluepad::myControllers[BP32_MAX_CONTROLLERS];

// Struct to hold the previous state of a controller for single-press detection
struct ControllerState {
    uint8_t dpad = 0;
    uint16_t miscButtons = 0;
    uint32_t buttons = 0;
};
static ControllerState lastStates[BP32_MAX_CONTROLLERS];


// --- Haptics Implementation ---
void trigger_rumble(uint8_t duration, uint8_t weak_magnitude, uint8_t strong_magnitude) {
    for (int i = 0; i < BP32_MAX_CONTROLLERS; i++) {
        ControllerPtr ctl = XboxControllerBluepad::getController(i);
        if (ctl && ctl->isConnected()) {
            ctl->playDualRumble(0, duration, weak_magnitude, strong_magnitude);
        }
    }
}

static uint32_t alertUntil = 0;

void rumble_alert() {
    alertUntil = millis() + RUMBLE_ALERT_MS;
    trigger_rumble(RUMBLE_ALERT_MS, RUMBLE_ALERT_POWER, RUMBLE_ALERT_POWER);
}

void rumble_soft() {
    if ((int32_t)(alertUntil - millis()) > 0) return;   // ne pas couvrir une alerte
    trigger_rumble(RUMBLE_SOFT_MS, RUMBLE_SOFT_POWER, RUMBLE_SOFT_POWER);
}

// --- Terminal Implementation ---
void checkSerial() {
    static char cmdBuffer[CMD_BUFFER_SIZE];
    static uint8_t cmdIndex = 0;
    static bool truncated = false;

    configSerialTick();
    while (Serial.available() > 0) {
        char incomingChar = Serial.read();
        if (incomingChar == '\n' || incomingChar == '\r') {
            if (cmdIndex > 0) {
                cmdBuffer[cmdIndex] = '\0';
                if (!configHandleSerialLine(cmdBuffer, truncated)) {
                    processCommand(cmdBuffer);  // Pass char array directly, no String
                }
                cmdIndex = 0;
            }
            truncated = false;
        } else if (incomingChar == '\b' || incomingChar == 127) {
            if (cmdIndex > 0) cmdIndex--;       // correction au clavier
        } else if (cmdIndex < CMD_BUFFER_SIZE - 1) {
            cmdBuffer[cmdIndex++] = incomingChar;
        } else {
            truncated = true;
        }
    }
}

void processCommand(const char* command) {
    // Safety checks - use standard C functions only (no String class)
    if (command == nullptr || command[0] == '\0') return;
    
    if (xSemaphoreTake(robotMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        LOG_DEBUG("Command received: [%s]", command);
        
        // Copy to local buffer for parsing (strtok_r modifies its input)
        char cmdBuffer[CMD_BUFFER_SIZE];
        strncpy(cmdBuffer, command, sizeof(cmdBuffer) - 1);
        cmdBuffer[sizeof(cmdBuffer) - 1] = '\0';
        
        // Parse command format: "TOKEN:value_str" (e.g., "M:100,50" or "E:AVOID")
        char* strtok_state;
        char* token = strtok_r(cmdBuffer, ":", &strtok_state);
        if (token == nullptr) {
            xSemaphoreGive(robotMutex);
            return;
        }
        
        char* value_str = strtok_r(NULL, "", &strtok_state);
        int value = (value_str != nullptr) ? atoi(value_str) : 0;

        if (strcasecmp(token, "M") == 0) {
            // Manual movement command: M:velocity,turn
            if (value_str != nullptr) {
                int velocity = 0, turn = 0;
                sscanf(value_str, "%d,%d", &velocity, &turn);
                robot.currentNavMode = MANUAL_CONTROL;
                robot.manualTargetVelocity = velocity;
                robot.manualTargetTurn = turn;
                if (velocity == 0 && turn == 0) { 
                    changeState(robot, IDLE); 
                } else { 
                    changeState(robot, MANUAL_COMMAND_MODE); 
                    robot.serialDriving = true;
                    robot.lastAppCommandTime = millis();
                }
            }
        } 
        else if (strcasecmp(token, "E") == 0) {
            // State change command: E:AVOID|SENTRY|IDLE
            if (value_str != nullptr) {
                if (strcasecmp(value_str, "AVOID") == 0) {
                    robot.currentNavMode = AUTONOMOUS_CONTROL;
                    if (robot.targetSpeed == 0) robot.targetSpeed = robot.speedAvg;
                    nav_explore();
                    changeState(robot, robot.brainEnabled ? MOVING_FORWARD : SMART_AVOIDANCE);
                } else if (strcasecmp(value_str, "SENTRY") == 0) {
                    robot.currentNavMode = MANUAL_CONTROL;
                    changeState(robot, SENTRY_MODE);
                } else if (strcasecmp(value_str, "IDLE") == 0) {
                    robot.currentNavMode = MANUAL_CONTROL;
                    changeState(robot, IDLE);
                }
            }
        } 
        else if (strcasecmp(token, "go") == 0) {
            nav_command(robot, value_str);
        }
        else if (strcasecmp(token, "map") == 0) {
            robot.mapRequested = true;
        }
        else if (strcasecmp(token, "led") == 0) {
            led_fx_command(value_str);
        }
        else if (strcasecmp(token, "brain") == 0) {
            robot.brainEnabled = (value == 1);
            nav_reset();
            LOG_INFO("Cerveau : %d", robot.brainEnabled);
        }
        else if (strcasecmp(token, "lcd_log") == 0) {
            // LCD logging toggle: lcd_log:0|1
            robot.lcdLogsEnabled = (value == 1);
            LOG_INFO("LCD logs set to: %d", robot.lcdLogsEnabled);
            if (!robot.lcdLogsEnabled && lcdAvailable) {
                if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    lcd->clear();
                    lcd->setCursor(0, 0);
                    lcd->print("LCD Logs OFF");
                    xSemaphoreGive(i2cMutex);
                }
            }
        } 
        else if (strcasecmp(token, "sm") == 0) {
            // Communication mode setting: sm:xbox|serial
            if (value_str != nullptr) {
                Preferences preferences;
                CommunicationMode newMode = robot.activeCommMode;
                if (strcasecmp(value_str, "xbox") == 0) {
                    newMode = COMM_MODE_XBOX;
                } else if (strcasecmp(value_str, "serial") == 0) {
                    newMode = COMM_MODE_SERIAL;
                }

                if (newMode != robot.activeCommMode) {
                    robot.activeCommMode = newMode;
                    preferences.begin(NVS_NAMESPACE, false);
                    preferences.putInt(NVS_COMM_MODE_KEY, newMode);
                    preferences.end();
                    LOG_INFO("Comm mode set to %s. Reboot required to apply.", value_str);
                } else {
                    LOG_INFO("Comm mode is already %s.", value_str);
                }
            }
        }
        xSemaphoreGive(robotMutex);
    }
}

// --- Telemetry & State ---
void sendTelemetry(const TelemetryData& data) {
    JsonDocument doc;
    doc["state"] = stateToString(data.currentState);
    doc["heading"] = data.cap;
    doc["distance"] = data.dusm;
    doc["distanceLaser"] = data.distanceLaser;
    doc["battery"] = data.batteryPercentage;
    doc["speedTarget"] = data.targetSpeed;
    serializeJson(doc, Serial);
    Serial.println();
}

// --- Display Implementation ---

// Helper: wrap text onto 2 LCD lines (LCD_LINE_LENGTH chars each) without cutting words.
// Returns true if the entire text fit without dropping any word, false otherwise.
static bool formatLcdTwoLines(const char* text, char* line1, char* line2, size_t maxLen) {
    line1[0] = '\0';
    line2[0] = '\0';
    if (text == nullptr || maxLen == 0) return true;

    char* lines[2] = { line1, line2 };
    size_t lineLen[2] = { 0, 0 };
    int currentLine = 0;
    const char* p = text;
    bool allFit = true;

    while (*p != '\0' && currentLine < 2) {
        // Skip whitespace; treat explicit newline as a line break
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
            if (*p == '\n') {
                currentLine++;
                p++;
                if (currentLine >= 2) {
                    // Check if any non-whitespace remains after line 2
                    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
                    return (*p == '\0');
                }
                continue;
            }
            p++;
        }
        if (*p == '\0') break;

        // Measure the next word
        const char* wordStart = p;
        size_t wordLen = 0;
        while (*p != '\0' && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
            wordLen++;
            p++;
        }

        // Words longer than a full LCD line can never fit without being cut: drop them
        if (wordLen > maxLen) {
            allFit = false;
            continue;
        }

        size_t spaceNeeded = (lineLen[currentLine] > 0) ? 1 : 0;
        if (lineLen[currentLine] + spaceNeeded + wordLen <= maxLen) {
            if (spaceNeeded) {
                lines[currentLine][lineLen[currentLine]++] = ' ';
            }
            memcpy(lines[currentLine] + lineLen[currentLine], wordStart, wordLen);
            lineLen[currentLine] += wordLen;
            lines[currentLine][lineLen[currentLine]] = '\0';
        } else {
            // Word does not fit on current line: move to next line
            currentLine++;
            if (currentLine >= 2) {
                // No more lines left: drop this word and anything after it
                allFit = false;
                break;
            }
            memcpy(lines[currentLine], wordStart, wordLen);
            lineLen[currentLine] = wordLen;
            lines[currentLine][lineLen[currentLine]] = '\0';
        }
    }

    // Check if any non-whitespace remains unplaced
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p != '\0') allFit = false;

    return allFit;
}

void setLcdText(Robot& robot, const char* text, bool isContinuation) {
    // Moteurs coupes : aucun message ne remplace l'ecran d'informations
    if (!robot.motorPowerOn && !robot.batteryIsCritical) return;
    // Safety check: if LCD is not available, just log and return
    if (!lcdAvailable) {
        LOG_DEBUG("setLcdText called but LCD not available: %s", text);
        return;
    }

    char normalized[sizeof(robot.lcdText)];
    lcdNormalize(text, normalized, sizeof(normalized)); // 1 octet = 1 colonne, accents compris

    if (!isContinuation && strcmp(normalized, robot.lcdText) == 0 &&
        millis() - robot.customMessageSetTime < CUSTOM_MESSAGE_DURATION_MS) {
        return;
    }
    
    strcpy(robot.lcdText, normalized);

    robot.currentPage = 0;
    robot.customMessageSetTime = millis();
    robot.lastLcdUpdateTime = millis(); // Reset idle joke timer on new message
    robot.lastLcdPageTime = millis(); // Reset page timer

    // Display up to 2 lines with word wrap; any words that don't fit are omitted
    robot.lcdAnimationState = ANIM_IDLE;
    robot.lcdMessageTotalPages = 1;

    char line1[LCD_LINE_LENGTH + 1];
    char line2[LCD_LINE_LENGTH + 1];
    formatLcdTwoLines(robot.lcdText, line1, line2, LCD_LINE_LENGTH);

    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        lcdRender(*lcd, line1, line2);
        xSemaphoreGive(i2cMutex);
    }
}

void handleLcdAnimations(Robot& robot) {
    // Only handle scrolling of multi-page messages here.
    // Default live status display in ANIM_IDLE is managed by updateLcdDisplay().
    if (robot.lcdAnimationState != ANIM_SCROLLING_MESSAGE) return;

    if (millis() - robot.lastLcdPageTime < SCROLL_DELAY_MS) return;

    robot.currentPage++;
    if (robot.currentPage >= robot.lcdMessageTotalPages) {
        robot.currentPage = 0; // Loop back to start
    }

    int    offset  = robot.currentPage * 32;
    size_t textLen = strlen(robot.lcdText);

    // Guard: offset out of range (can happen if text was changed mid-scroll)
    if (offset >= (int)textLen) {
        robot.currentPage = 0;
        offset  = 0;
        textLen = strlen(robot.lcdText);
    }

    if (lcdAvailable && xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        char page1[LCD_LINE_LENGTH + 1] = "";
        char page2[LCD_LINE_LENGTH + 1] = "";
        size_t remaining = textLen - offset;
        strncpy(page1, robot.lcdText + offset, LCD_LINE_LENGTH);
        if (remaining > LCD_LINE_LENGTH) {
            strncpy(page2, robot.lcdText + offset + LCD_LINE_LENGTH, LCD_LINE_LENGTH);
        }
        lcdRender(*lcd, page1, page2);
        xSemaphoreGive(i2cMutex);
    }

    robot.lastLcdPageTime = millis();
}



// Une blague est retenue seulement si elle tient entiere sur 2 x 16 caracteres
static bool jokeFits(const char* raw) {
    char text[128];
    char line1[LCD_LINE_LENGTH + 1];
    char line2[LCD_LINE_LENGTH + 1];
    lcdNormalize(raw, text, sizeof(text));
    return formatLcdTwoLines(text, line1, line2, LCD_LINE_LENGTH);
}

void displayRandomJoke(Robot& robot) {
    static uint32_t retryAt = 0;    // pause apres un echec (fichier ou carte absente)
    if (retryAt != 0 && (int32_t)(millis() - retryAt) < 0) return;
    retryAt = 0;

    char jokeBuffer[128];
    if (!sdLock(0)) return;   // le journal ecrit sur la carte : la blague attendra
    bool found = getRandomJokeFromSD(robot, "/jokes.txt", jokeBuffer, sizeof(jokeBuffer), jokeFits);
    sdUnlock();
    if (found) {
        setLcdText(robot, jokeBuffer, false);
    } else {
        LOG_WARN("Aucune blague affichable, nouvel essai dans 60 s");
        retryAt = millis() + 60000;
    }
    robot.lastJokeDisplayTime = millis();
}

void displayJokesIfIdle(Robot& robot) {
    if (!robot.motorPowerOn) return;   // moteurs coupes : ecran d'informations seul
    if (robot.currentState != IDLE || robot.currentState == CALIBRATING_COMPASS) return;
    if (robot.lcdAnimationState != ANIM_IDLE || (millis() - robot.customMessageSetTime < CUSTOM_MESSAGE_DURATION_MS)) {
        return;
    }
    unsigned long currentTime = millis();
    if (currentTime - robot.lastLcdUpdateTime >= LCD_IDLE_TIMEOUT_MS) {
        if (currentTime - robot.lastJokeDisplayTime >= LCD_JOKE_INTERVAL_MS || robot.lastJokeDisplayTime == 0) {
            displayRandomJoke(robot);
        }
    }
}

// Nom court et lisible de l'etat (11 caracteres au plus)
static const char* stateLabel(const Robot& robot) {
    switch (robot.currentState) {
        case IDLE:                return "Repos";
        case MANUAL_COMMAND_MODE: return "Manuel";
        case SENTRY_MODE:         return "Sentinelle";
        case CHECKING_GROUND:
        case MOVING_FORWARD:      return robot.currentNavMode == AUTONOMOUS_CONTROL ? "Explore" : "Avance";
        case SMART_AVOIDANCE:
        case OBSTACLE_AVOIDANCE:  return "Evite";
        case EMERGENCY_EVASION:   return "Choc !";
        case CLIFF_DETECTED:      return "Vide !";
        case STUCK:               return "Bloque";
        default:                  return "En route";
    }
}

void updateLcdDisplay(Robot& robot) {
    // This function provides a default information screen.
    // It should not run if another message or animation is active, or during calibration.
    if (!robot.lcdLogsEnabled || robot.currentState == CALIBRATING_COMPASS) return;
    const bool bench = !robot.motorPowerOn;   // essais moteurs coupes : infos en permanence
    if (!bench && (robot.lcdAnimationState != ANIM_IDLE ||
        millis() - robot.customMessageSetTime < CUSTOM_MESSAGE_DURATION_MS)) {
        return;
    }

    static unsigned long lastLcdInfoTime = 0;
    if (millis() - lastLcdInfoTime < 250) return;
    lastLcdInfoTime = millis();
    if (robot.currentState != IDLE) {
        robot.lastLcdUpdateTime = millis(); // Reset the idle joke timer only when active
    }

    char line1[LCD_LINE_LENGTH + 1];
    char line2[LCD_LINE_LENGTH + 1];
    snprintf(line1, sizeof(line1), "%-11.11s%4d%%", stateLabel(robot), robot.batteryPercent);

    int us = robot.dusm > 999 ? 999 : robot.dusm;
    int laser = robot.distanceLaser > 999 ? 999 : robot.distanceLaser;
    if (bench) {
        snprintf(line1, sizeof(line1), "US%3d Laser%3d", us, laser);
        snprintf(line2, sizeof(line2), "Cap %3d Bat%3d%%", (int)robot.cap, robot.batteryPercent);
    } else if (robot.activeCommMode == COMM_MODE_XBOX && !xboxController.isConnected()) {
        snprintf(line2, sizeof(line2), "Allume manette");
    } else if (robot.lcdInfoMode == LCD_INFO_SENSORS) {
        snprintf(line2, sizeof(line2), "US%3d Laser%3d", us, laser);
    } else {
        int speed = robot.targetSpeed > 0 ? robot.targetSpeed : robot.speedAvg;
        snprintf(line2, sizeof(line2), "Vit %3d  Cap %3d", speed, (int)robot.cap);
    }

    // Reecrit seulement si le texte change ou si un message a pris l'ecran entre-temps.
    // Lignes completees par des espaces : pas besoin d'effacer, donc pas de scintillement.
    static char lastLine1[LCD_LINE_LENGTH + 1] = "";
    static char lastLine2[LCD_LINE_LENGTH + 1] = "";
    static unsigned long lastMessageSeen = 0;
    bool overwritten = lastMessageSeen != robot.customMessageSetTime;
    if (!overwritten && strcmp(line1, lastLine1) == 0 && strcmp(line2, lastLine2) == 0) return;

    if (lcdAvailable && xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        char padded[LCD_LINE_LENGTH + 1];
        snprintf(padded, sizeof(padded), "%-16.16s", line1);
        lcd->setCursor(0, 0);
        lcd->print(padded);
        snprintf(padded, sizeof(padded), "%-16.16s", line2);
        lcd->setCursor(0, 1);
        lcd->print(padded);
        xSemaphoreGive(i2cMutex);
        strcpy(lastLine1, line1);
        strcpy(lastLine2, line2);
        lastMessageSeen = robot.customMessageSetTime;
    }
}


// --- Xbox Controller Class ---
ControllerPtr XboxControllerBluepad::getController(int index) {
    if (index < 0 || index >= BP32_MAX_CONTROLLERS) return nullptr;
    return myControllers[index];
}

XboxControllerBluepad::XboxControllerBluepad(Robot& robotRef) : robot(robotRef) {
    robot_ptr = &robotRef;
}

void XboxControllerBluepad::onConnectedController(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_CONTROLLERS; i++) {
        if (myControllers[i] == nullptr) {
            LOG_INFO("CALLBACK: Controller connected, index=%d", i);
            myControllers[i] = ctl;
            lastStates[i] = ControllerState();
            rumble_soft();
            break;
        }
    }
}

void XboxControllerBluepad::onDisconnectedController(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_CONTROLLERS; i++) {
        if (myControllers[i] == ctl) {
            LOG_INFO("CALLBACK: Controller disconnected, index=%d", i);
            myControllers[i] = nullptr;
            robot_ptr->turretStickX = 0;
            robot_ptr->turretStickY = 0;
            if (robot_ptr->currentState == MANUAL_COMMAND_MODE) {
                changeState(*robot_ptr, IDLE);
            } else if (robot_ptr->currentNavMode == AUTONOMOUS_CONTROL && !xboxController.isConnected()) {
                LOG_WARN("Manette perdue en autonome : retour maison");
                nav_return_home(*robot_ptr);
                setLcdText(*robot_ptr, "Manette perdue\nJe rentre");
            }
            break;
        }
    }
}

void XboxControllerBluepad::begin() {
    LOG_INFO("Initializing Bluepad32...");
    BP32.setup(&XboxControllerBluepad::onConnectedController, &XboxControllerBluepad::onDisconnectedController);
}

bool XboxControllerBluepad::isConnected() {
    for (int i = 0; i < BP32_MAX_CONTROLLERS; i++) {
        if (myControllers[i] && myControllers[i]->isConnected()) return true;
    }
    return false;
}

static void emergencyStop(Robot& robot) {
    LOG_INFO("XBOX: EMERGENCY STOP button pressed");
    rumble_alert();
    robot.currentNavMode = MANUAL_CONTROL;
    robot.manualTargetVelocity = 0;
    robot.manualTargetTurn = 0;
    robot.currentPwmA = 0;
    robot.currentPwmB = 0;
    robot.turretStickX = 0;
    robot.turretStickY = 0;
    robot.turretManual = false;
    Servodirection.write(robot.servoNeutralDir);
    Arret();
    changeState(robot, IDLE);
}

static void startManual(Robot& robot) {
    robot.currentNavMode = MANUAL_CONTROL;
    if (robot.targetSpeed == 0) robot.targetSpeed = robot.speedAvg;   // VITESSE_MOYENNE du config.txt
    changeState(robot, MANUAL_COMMAND_MODE);
}

static void changeSpeed(Robot& robot, int delta) {
    rumble_soft();
    // Jamais sous le seuil ou les moteurs ne tournent plus
    robot.targetSpeed = constrain(robot.targetSpeed + delta, robot.minSpeedToMove, PWM_MAX);
    robot.speedGaugeUntil = millis() + 1500;
    LOG_DEBUG("targetSpeed changed to: %d", robot.targetSpeed);
}

static void centerTurret(Robot& robot) {
    robot.turretManual = false;
    robot.turretPanAngle = 90;
    robot.turretTiltAngle = robot.servoNeutralTurret;
    if (tourelle.isAttached()) tourelle.write(robot.turretPanAngle, robot.turretTiltAngle);
}

void XboxControllerBluepad::processControllers() {
    BP32.update();

    for (int i = 0; i < BP32_MAX_CONTROLLERS; i++) {
        ControllerPtr ctl = myControllers[i];
        if (!ctl || !ctl->isConnected() || !ctl->hasData()) continue;

        uint32_t currentButtons = ctl->buttons();
        uint8_t currentDpad = ctl->dpad();
        uint16_t currentMiscButtons = ctl->miscButtons();
        ControllerState& last = lastStates[i];

        auto pressed = [&](uint32_t b) { return (currentButtons & b) && !(last.buttons & b); };
        auto dpadPressed = [&](uint8_t b) { return (currentDpad & b) && !(last.dpad & b); };
        auto miscPressed = [&](uint16_t b) { return (currentMiscButtons & b) && !(last.miscButtons & b); };
        const bool viewHeld = currentMiscButtons & XBOX_BTN_MODIFIER;

        if (pressed(XBOX_BTN_EMERGENCY_STOP)) {
            // Prioritaire : les autres appuis du meme instant sont ignores
            emergencyStop(*robot_ptr);
        } else if (viewHeld) {
            if (dpadPressed(XBOX_VIEW_DPAD_LCD_MODE)) {
                rumble_soft();
                robot_ptr->lcdInfoMode = (robot_ptr->lcdInfoMode == LCD_INFO_SIMPLE)
                                             ? LCD_INFO_SENSORS : LCD_INFO_SIMPLE;
            }
            if (dpadPressed(XBOX_VIEW_DPAD_JOKE)) {
                // lecture SD lente : jamais en roulant
                if (robot_ptr->currentState == IDLE) displayRandomJoke(*robot_ptr);
            }
            if (pressed(XBOX_VIEW_BTN_CALIBRATE)) {
                LOG_INFO("XBOX: compass calibration");
                changeState(*robot_ptr, CALIBRATING_COMPASS);
            }
            if (pressed(XBOX_VIEW_BTN_ERASE_MAP)) {
                rumble_soft();
                nav_command(*robot_ptr, "reset");
            }
            if (pressed(XBOX_VIEW_BTN_PRINT_MAP)) {
                rumble_soft();
                robot_ptr->mapRequested = true;
            }
        } else {
            if (pressed(XBOX_BTN_TOGGLE_MANUAL)) {
                LOG_INFO("XBOX: TOGGLE_MANUAL button pressed");
                rumble_soft();
                if (robot_ptr->currentState == MANUAL_COMMAND_MODE) {
                    robot_ptr->currentNavMode = MANUAL_CONTROL;
                    changeState(*robot_ptr, IDLE);
                } else {
                    startManual(*robot_ptr);
                }
            }
            if (pressed(XBOX_BTN_TOGGLE_EXPLORE)) {
                LOG_INFO("XBOX: TOGGLE_EXPLORE button pressed");
                rumble_soft();
                toggleAutonomousMode(*robot_ptr);
            }
            if (pressed(XBOX_BTN_FOLLOW)) {
                rumble_soft();
                nav_command(*robot_ptr, "follow");
            }
            if (miscPressed(XBOX_BTN_TOGGLE_SENTRY)) {
                LOG_INFO("XBOX: TOGGLE_SENTRY button pressed");
                rumble_soft();
                robot_ptr->currentNavMode = MANUAL_CONTROL;
                changeState(*robot_ptr, robot_ptr->currentState == SENTRY_MODE ? IDLE : SENTRY_MODE);
            }
            if (pressed(XBOX_BTN_TOGGLE_HEADLIGHT)) {
                rumble_soft();
                robot_ptr->headlightOn = !robot_ptr->headlightOn;
                if (robot_ptr->headlightOn) headlightOn();
                else headlightOff();
                LOG_INFO("XBOX: headlight %s", robot_ptr->headlightOn ? "ON" : "OFF");
            }
            if (pressed(XBOX_BTN_CENTER_TURRET)) {
                centerTurret(*robot_ptr);
            }
            if (dpadPressed(XBOX_DPAD_SPEED_UP))   changeSpeed(*robot_ptr, XBOX_SPEED_INCREMENT);
            if (dpadPressed(XBOX_DPAD_SPEED_DOWN)) changeSpeed(*robot_ptr, -XBOX_SPEED_INCREMENT);
            if (dpadPressed(XBOX_DPAD_GO_HOME)) {
                rumble_soft();
                nav_command(*robot_ptr, "home");
            }
            if (dpadPressed(XBOX_DPAD_SET_HOME)) {
                rumble_soft();
                nav_command(*robot_ptr, "here");
            }
        }

        // --- Axes ---
        const int32_t steerX = ctl->axisX();
        const int32_t steerY = ctl->axisY();
        const int32_t reverse = ctl->brake();     // LT
        const int32_t forward = ctl->throttle();  // RT

        // Le stick droit est seulement memorise : updateTurret() l'applique a cadence fixe
        robot_ptr->turretStickX = ctl->axisRX();
        robot_ptr->turretStickY = ctl->axisRY();

        if (robot_ptr->currentState == SENTRY_MODE &&
            (forward > XBOX_TRIGGER_WAKE || reverse > XBOX_TRIGGER_WAKE ||
             abs(steerX) > XBOX_JOYSTICK_DEADZONE * 3 || abs(steerY) > XBOX_JOYSTICK_DEADZONE * 3)) {
            LOG_INFO("XBOX: driving input in SENTRY, switching to MANUAL");
            rumble_soft();
            startManual(*robot_ptr);
        }

        if (robot_ptr->currentState == MANUAL_COMMAND_MODE) {
            const bool pivotLeft = currentButtons & XBOX_BTN_PIVOT_LEFT;
            const bool pivotRight = currentButtons & XBOX_BTN_PIVOT_RIGHT;

            if (pivotLeft != pivotRight) {
                Servodirection.write(robot_ptr->servoNeutralDir);
                robot_ptr->manualTargetSteeringAngle = robot_ptr->servoNeutralDir;
                robot_ptr->manualTargetVelocity = 0;
                robot_ptr->manualTargetTurn = pivotLeft ? robot_ptr->targetSpeed : -robot_ptr->targetSpeed;
            } else {
                // Vitesse proportionnelle : RT avance, LT recule, les deux se compensent
                int32_t drive = forward - reverse;
                if (abs(drive) < XBOX_TRIGGER_DEADZONE) drive = 0;
                robot_ptr->manualTargetVelocity =
                    constrain(drive * robot_ptr->targetSpeed / XBOX_TRIGGER_MAX,
                              -robot_ptr->targetSpeed, robot_ptr->targetSpeed);
                robot_ptr->manualTargetTurn = 0;

                int angle = robot_ptr->servoNeutralDir;
                if (abs(steerX) >= XBOX_JOYSTICK_DEADZONE) {
                    angle = map(steerX, XBOX_JOYSTICK_MIN, XBOX_JOYSTICK_MAX,
                                robot_ptr->servoDirMax, robot_ptr->servoDirMin);
                    angle = constrain(angle, robot_ptr->servoDirMin, robot_ptr->servoDirMax);
                }
                Servodirection.write(angle);
                robot_ptr->manualTargetSteeringAngle = angle;
            }
        } else {
            robot_ptr->manualTargetVelocity = 0;
            robot_ptr->manualTargetTurn = 0;
        }

        last.buttons = currentButtons;
        last.dpad = currentDpad;
        last.miscButtons = currentMiscButtons;
    }
}
