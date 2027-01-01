// Retours a l'utilisateur sur les changements d'etat : bips et messages.
#include "hardware.h"
#include "robot.h"
#include "comms.h"
#include "logger.h"

static void beep(const Robot& robot, uint32_t freq, uint32_t ms) {
    if (robot.soundsEnabled) buzzerBeep(freq, ms);
}

static void checkGamepadBattery(Robot& robot) {
    static uint32_t lastCheck = 0;
    static bool warned = false;
    if (millis() - lastCheck < 10000) return;
    lastCheck = millis();
    for (int i = 0; i < BP32_MAX_CONTROLLERS; i++) {
        ControllerPtr ctl = XboxControllerBluepad::getController(i);
        if (!ctl || !ctl->isConnected()) continue;
        uint8_t level = ctl->battery();   // 0 = inconnu, 1 = vide, 255 = pleine
        if (level > 90) warned = false;
        else if (level > 0 && level < 50 && !warned) {
            warned = true;
            LOG_WARN("Batterie de la manette faible (%d/255)", level);
            rumble_soft();
            setLcdText(robot, "Manette faible\nRecharge-la");
        }
    }
}

// Appele a 10 Hz par la tache d'affichage, avec robotMutex
void feedback_update(Robot& robot) {
    static bool pad = false, power = true, low = false;
    const bool autonomous = robot.currentNavMode == AUTONOMOUS_CONTROL;

    bool padNow = robot.activeCommMode == COMM_MODE_XBOX && xboxController.isConnected();
    if (padNow != pad) {
        pad = padNow;
        beep(robot, pad ? 1800 : 500, pad ? 80 : 300);
        // En autonome, la perte de la manette a deja son message
        if (!autonomous) setLcdText(robot, pad ? "Manette\nconnectée" : "Manette\nperdue");
    }
    if (robot.motorPowerOn != power) {
        power = robot.motorPowerOn;
        beep(robot, power ? 1500 : 400, power ? 80 : 300);
        if (power) setLcdText(robot, "Moteurs\nrétablis");
    }
    if (robot.batteryIsLow != low) {
        low = robot.batteryIsLow;
        if (low) {
            beep(robot, 700, 400);
            if (!autonomous) setLcdText(robot, "Batterie faible\nVitesse réduite");
        }
    }
    checkGamepadBattery(robot);
}
