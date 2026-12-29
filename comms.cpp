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
                    nav_reset();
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
    // Safety check: if LCD is not available, just log and return
    if (!lcdAvailable) {
        LOG_DEBUG("setLcdText called but LCD not available: %s", text);
        return;
    }

    char normalized[sizeof(robot.lcdText)];
    lcdNormalize(text, normalized, sizeof(normalized)); // 1 octet = 1 colonne, accents compris

    if (!isContinuation && strcmp(normalized, robot.lcdText) == 0) {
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
    if (getRandomJokeFromSD(robot, "/jokes.txt", jokeBuffer, sizeof(jokeBuffer), jokeFits)) {
        setLcdText(robot, jokeBuffer, false);
    } else {
        LOG_WARN("Aucune blague affichable, nouvel essai dans 60 s");
        retryAt = millis() + 60000;
    }
    robot.lastJokeDisplayTime = millis();
}

void displayJokesIfIdle(Robot& robot) {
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

void updateLcdDisplay(Robot& robot) {
    // This function provides a default information screen.
    // It should not run if another message or animation is active, or during calibration.
    if (!robot.lcdLogsEnabled || robot.currentState == CALIBRATING_COMPASS) return;
    if (robot.lcdAnimationState != ANIM_IDLE || 
        (millis() - robot.customMessageSetTime < CUSTOM_MESSAGE_DURATION_MS)) {
        return;
    }

    static unsigned long lastLcdInfoTime = 0;
    if (millis() - lastLcdInfoTime < 250) { // Update interval: 250ms
        return;
    }
    lastLcdInfoTime = millis();
    if (robot.currentState != IDLE) {
        robot.lastLcdUpdateTime = millis(); // Reset the idle joke timer only when active
    }

    char line1[17];
    char line2[17];
    
    snprintf(line1, sizeof(line1), "E:%-8.8s B:%3d", stateToString(robot.currentState), readBatteryPercentage());

    if (robot.lcdInfoMode == LCD_INFO_SIMPLE) {
        snprintf(line2, sizeof(line2), "V: %3d H: %3d", robot.targetSpeed, (int)robot.cap);
    } else { // LCD_INFO_SENSORS
        if (robot.currentState == MANUAL_COMMAND_MODE) {
            snprintf(line2, sizeof(line2), "V%3d U%3d L%3d", robot.targetSpeed, robot.dusm > 999 ? 999 : robot.dusm, robot.distanceLaser > 999 ? 999 : robot.distanceLaser);
        } else {
            snprintf(line2, sizeof(line2), "H%3d U%3d L%3d", (int)robot.cap, robot.dusm > 999 ? 999 : robot.dusm, robot.distanceLaser > 999 ? 999 : robot.distanceLaser);
        }
    }

    static char lastLine1[17] = "";
    static char lastLine2[17] = "";
    if (strcmp(line1, lastLine1) != 0 || strcmp(line2, lastLine2) != 0) {
        if (lcdAvailable && xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            lcd->clear(); // Clear only when content changes
            lcd->setCursor(0, 0);
            lcd->print(line1);
            strcpy(lastLine1, line1);
            
            lcd->setCursor(0, 1);
            lcd->print(line2);
            strcpy(lastLine2, line2);
            xSemaphoreGive(i2cMutex);
        }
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
            trigger_rumble(50, 0, 150);
            break;
        }
    }
}

void XboxControllerBluepad::onDisconnectedController(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_CONTROLLERS; i++) {
        if (myControllers[i] == ctl) {
            LOG_INFO("CALLBACK: Controller disconnected, index=%d", i);
            myControllers[i] = nullptr;
            if (robot_ptr->currentState == MANUAL_COMMAND_MODE) {
                changeState(*robot_ptr, IDLE);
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

void XboxControllerBluepad::processControllers() {
    BP32.update();
    

    
    for (int i = 0; i < BP32_MAX_CONTROLLERS; i++) {
        ControllerPtr ctl = myControllers[i];
        if (ctl && ctl->isConnected() && ctl->hasData()) {
            uint32_t currentButtons = ctl->buttons();
            uint8_t currentDpad = ctl->dpad();
            uint16_t currentMiscButtons = ctl->miscButtons();
            ControllerState& last = lastStates[i];

            #define WAS_MAIN_BUTTON_PRESSED(button) ((currentButtons & button) && !(last.buttons & button))
            #define WAS_DPAD_PRESSED(button) ((currentDpad & button) && !(last.dpad & button))
            #define WAS_MISC_BUTTON_PRESSED(button) ((currentMiscButtons & button) && !(last.miscButtons & button))

            if (WAS_MAIN_BUTTON_PRESSED(XBOX_BTN_TOGGLE_MANUAL)) {
                LOG_INFO("XBOX: TOGGLE_MANUAL button pressed");
                trigger_rumble(40, 120, 0);
                robot_ptr->currentNavMode = MANUAL_CONTROL;
                if (robot_ptr->currentState == MANUAL_COMMAND_MODE) {
                    changeState(*robot_ptr, IDLE);
                } else {
                    if (robot_ptr->targetSpeed == 0) robot_ptr->targetSpeed = VITESSE_MOYENNE;
                    changeState(*robot_ptr, MANUAL_COMMAND_MODE);
                }
            }
            if (WAS_MAIN_BUTTON_PRESSED(XBOX_BTN_TOGGLE_AVOIDANCE)) {
                LOG_INFO("XBOX: TOGGLE_AVOIDANCE button pressed");
                trigger_rumble(40, 120, 0);
                toggleAutonomousMode(*robot_ptr);
            }
            if (WAS_MAIN_BUTTON_PRESSED(XBOX_BTN_TOGGLE_SENTRY)) {
                LOG_INFO("XBOX: TOGGLE_SENTRY button pressed");
                trigger_rumble(40, 120, 0);
                if (robot_ptr->currentState == SENTRY_MODE) changeState(*robot_ptr, IDLE);
                else changeState(*robot_ptr, SENTRY_MODE);
            }
            if (WAS_MAIN_BUTTON_PRESSED(XBOX_BTN_TOGGLE_HEADLIGHT)) {
                LOG_INFO("XBOX: TOGGLE_HEADLIGHT (Button A) pressed - headlight was %s", robot_ptr->headlightOn ? "ON" : "OFF");
                trigger_rumble(40, 120, 0);
                robot_ptr->headlightOn = !robot_ptr->headlightOn;
                if (robot_ptr->headlightOn) {
                    LOG_INFO("Headlight ON via Xbox");
                    headlightOn();
                } else {
                    LOG_INFO("Headlight OFF via Xbox");
                    headlightOff();
                }
            }
            if (WAS_MAIN_BUTTON_PRESSED(XBOX_BTN_SPEED_UP)) {
                trigger_rumble(25, 80, 0);
                robot_ptr->targetSpeed = constrain(robot_ptr->targetSpeed + XBOX_SPEED_INCREMENT, 0, PWM_MAX);
                LOG_DEBUG("targetSpeed changed to: %d", robot_ptr->targetSpeed);
            }
            if (WAS_MAIN_BUTTON_PRESSED(XBOX_BTN_SPEED_DOWN)) {
                trigger_rumble(25, 80, 0);
                robot_ptr->targetSpeed = constrain(robot_ptr->targetSpeed - XBOX_SPEED_INCREMENT, 0, PWM_MAX);
                LOG_DEBUG("targetSpeed changed to: %d", robot_ptr->targetSpeed);
            }

            if (WAS_MISC_BUTTON_PRESSED(XBOX_BTN_TOGGLE_LCD_MODE)) {
                if (robot_ptr->lcdInfoMode == LCD_INFO_SIMPLE) {
                    robot_ptr->lcdInfoMode = LCD_INFO_SENSORS;
                } else {
                    robot_ptr->lcdInfoMode = LCD_INFO_SIMPLE;
                }
            }
            if (WAS_MISC_BUTTON_PRESSED(XBOX_BTN_EMERGENCY_STOP)) {
                LOG_INFO("XBOX: EMERGENCY STOP button pressed");
                trigger_rumble(100, 255, 255);
                robot_ptr->currentNavMode = MANUAL_CONTROL;
                robot_ptr->manualTargetVelocity = 0;
                robot_ptr->manualTargetTurn = 0;
                robot_ptr->currentPwmA = 0;
                robot_ptr->currentPwmB = 0;
                Servodirection.write(robot_ptr->servoNeutralDir);
                Arret();
                changeState(*robot_ptr, IDLE);
            }

            if (WAS_DPAD_PRESSED(DPAD_RIGHT)) {
                // lecture SD lente : jamais en roulant
                if (robot_ptr->currentState == IDLE) displayRandomJoke(*robot_ptr);
            }

            if (WAS_DPAD_PRESSED(DPAD_UP)) {
                if (XBOX_DPAD_UP_ACTION == XBOX_ACTION_CALIBRATE_COMPASS) {
                    LOG_INFO("D-Pad Up pressed: Initiating compass calibration.");
                    changeState(*robot_ptr, CALIBRATING_COMPASS);
                }
            }

            if (WAS_DPAD_PRESSED(DPAD_DOWN)) {
                if (XBOX_DPAD_DOWN_ACTION == XBOX_ACTION_TOGGLE_MSC) {
                    toggle_msc_mode();
                }
            }

            if (robot_ptr->currentState == MANUAL_COMMAND_MODE) {
                // Read all axes and triggers
                int32_t joyY_left = ctl->axisY();
                int32_t joyX_left = ctl->axisX();
                int32_t lt_val = ctl->brake();
                int32_t rt_val = ctl->throttle();

                // --- Movement Control (Left Stick + Triggers) ---
                if (lt_val > 150 || rt_val > 150) {
                    // Differential Pivot Turn Mode (Triggers)
                    Servodirection.write(robot_ptr->servoNeutralDir);
                    robot_ptr->manualTargetVelocity = 0;
                    robot_ptr->manualTargetTurn = map(rt_val - lt_val, -1023, 1023, robot_ptr->targetSpeed, -robot_ptr->targetSpeed);

                } else {
                    // Ackermann Steering Mode (Left Stick)
                    // Velocity from Left Stick Y
                    robot_ptr->manualTargetVelocity = map(joyY_left, XBOX_JOYSTICK_MIN, XBOX_JOYSTICK_MAX, robot_ptr->targetSpeed, -robot_ptr->targetSpeed);
                    if(abs(joyY_left) < XBOX_JOYSTICK_DEADZONE) robot_ptr->manualTargetVelocity = 0;

                    // Steering angle from Left Stick X
                    int targetSteeringAngle = map(joyX_left, XBOX_JOYSTICK_MIN, XBOX_JOYSTICK_MAX, robot_ptr->servoDirMax, robot_ptr->servoDirMin);
                    targetSteeringAngle = constrain(targetSteeringAngle, robot_ptr->servoDirMin, robot_ptr->servoDirMax);
                    if(abs(joyX_left) < XBOX_JOYSTICK_DEADZONE) {
                      Servodirection.write(robot_ptr->servoNeutralDir); // Center steering if joystick is near center
                      robot_ptr->manualTargetSteeringAngle = robot_ptr->servoNeutralDir;
                    } else {
                      Servodirection.write(targetSteeringAngle);
                      robot_ptr->manualTargetSteeringAngle = targetSteeringAngle;
                    }
                    
                    // In Ackermann mode, manualTargetTurn is not directly used for turning motors,
                    // but we might need to set it to 0 or use it for speed differential later.
                    robot_ptr->manualTargetTurn = 0; 
                }

            } else if (robot_ptr->currentState == SENTRY_MODE) {
                // Joystick activity in sentry mode returns to manual mode
                int32_t joyY_left = ctl->axisY();
                int32_t joyX_left = ctl->axisX();
                if (abs(joyY_left) > XBOX_JOYSTICK_DEADZONE * 3 || abs(joyX_left) > XBOX_JOYSTICK_DEADZONE * 3) {
                    LOG_INFO("XBOX: Joystick activity detected in SENTRY, switching to MANUAL");
                    trigger_rumble(50, 100, 0);
                    robot_ptr->currentNavMode = MANUAL_CONTROL;
                    if (robot_ptr->targetSpeed == 0) robot_ptr->targetSpeed = VITESSE_MOYENNE;
                    changeState(*robot_ptr, MANUAL_COMMAND_MODE);
                }
                robot_ptr->manualTargetVelocity = 0;
                robot_ptr->manualTargetTurn = 0;
            } else {
                // If not in manual mode, ensure targets are zero
                robot_ptr->manualTargetVelocity = 0;
                robot_ptr->manualTargetTurn = 0;
            }
            last.buttons = currentButtons;
            last.dpad = currentDpad;
            last.miscButtons = currentMiscButtons;
        }
    }
}

// --- New function for toggling MSC ---
void toggle_msc_mode() {
    LOG_INFO("Toggle MSC mode requested via controller.");
    robot.requestMscToggle = true;
}
