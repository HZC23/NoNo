#include "auto_log.h"
#include "hardware.h"
#include "robot.h"
#include "logger.h"
#include "config_store.h"
#include "navigation.h"
#include <stdarg.h>
#include <esp_system.h>

namespace {
const size_t   BUF_SIZE   = 16384;
const uint32_t MAX_BYTES  = 1000000;   // taille maximale d'un fichier
const uint32_t TAIL_MS    = 3000;      // on continue apres la sortie du mode auto
const uint32_t STATE_MS   = 250;
const uint32_t NAV_MS     = 500;
const uint32_t MAP_MS     = 20000;

char ring[BUF_SIZE];
size_t head = 0, used = 0;
uint32_t dropped = 0;
SemaphoreHandle_t bufMutex = NULL, sdMutex = NULL;
volatile bool recording = false, closing = false;

void put(const char* text) {
    size_t len = strlen(text);
    if (!bufMutex || xSemaphoreTake(bufMutex, pdMS_TO_TICKS(2)) != pdTRUE) { dropped++; return; }
    if (used + len + 1 > BUF_SIZE) {
        dropped++;
    } else {
        for (size_t i = 0; i < len; i++) ring[(head + used + i) % BUF_SIZE] = text[i];
        ring[(head + used + len) % BUF_SIZE] = '\n';
        used += len + 1;
    }
    xSemaphoreGive(bufMutex);
}

void line(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void line(const char* fmt, ...) {
    char text[200];
    va_list args;
    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);
    put(text);
}

void writeParam(const char* key, float value) { line("C,%s=%g", key, value); }

void writeHeader(const Robot& robot) {
    line("# Nono : journal du mode automatique, compile le %s %s", __DATE__, __TIME__);
    line("# dernier redemarrage : code %d", (int)esp_reset_reason());
    line("# S,ms,etat,tete_H,tete_V,ultrason,laser,sol_cm,sol_age,surv(actif/pas/ouvert),cibleA,cibleB,pwmA,pwmB,cap,batterie,drapeaux");
    line("#   drapeaux : M=moteurs alimentes O=obstacle laser K=laser muet B=batterie faible");
    line("# N,ms,cerveau,mission,x,y,cap,devant,regard,chemin,angle_chemin,degagement,echappes,vit,rot,dissym");
    line("# E=evenement  L=message du programme  C=reglage  M=carte");
    line("C,calibration_boussole=%d", robot.compassCalibrated ? 1 : 0);
    configForEach(robot, writeParam);
}
}  // namespace

void autoLogInit() {
    bufMutex = xSemaphoreCreateMutex();
    sdMutex = xSemaphoreCreateMutex();
}

bool sdLock(int waitMs) { return !sdMutex || xSemaphoreTake(sdMutex, pdMS_TO_TICKS(waitMs)) == pdTRUE; }
void sdUnlock() { if (sdMutex) xSemaphoreGive(sdMutex); }

void autoLogMessage(const char* level, const char* fmt, ...) {
    if (!recording) return;
    char text[180];
    va_list args;
    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);
    line("L,%lu,%s,%s", (unsigned long)millis(), level, text);
}

void autoLogTick(Robot& robot) {
    static uint32_t lastAuto = 0, lastState = 0, lastNav = 0, lastMap = 0;
    static RobotState shownState = IDLE;
    uint32_t now = millis();
    bool autonomous = robot.currentNavMode == AUTONOMOUS_CONTROL;
    if (autonomous) lastAuto = now;

    if (!recording) {
        if (!autonomous || !robot.autoLog || !robot.sdCardReady || closing) return;
        recording = true;
        writeHeader(robot);
        line("E,%lu,DEBUT mode automatique", (unsigned long)now);
        shownState = robot.currentState;
        lastState = lastNav = 0;
        lastMap = now;
    }

    if (robot.currentState != shownState) {
        shownState = robot.currentState;
        line("E,%lu,etat %s", (unsigned long)now, stateToString(shownState));
        lastState = 0;   // photo immediate
    }

    if (now - lastState >= STATE_MS) {
        lastState = now;
        long solAge = robot.settledSampleMs ? (long)(now - robot.settledSampleMs) : -1;
        line("S,%lu,%d,%d,%d,%d,%d,%d,%ld,%d/%d/%d,%d,%d,%d,%d,%d,%d,%s%s%s%s",
             (unsigned long)now, (int)robot.currentState,
             robot.turretPanAngle, robot.turretTiltAngle, robot.dusm, robot.distanceLaser,
             robot.settledCm, solAge,
             gwActive(robot.ground, now) ? 1 : 0, robot.ground.step, robot.ground.open ? 1 : 0,
             robot.dbgTargetA, robot.dbgTargetB, (int)robot.currentPwmA, (int)robot.currentPwmB,
             (int)robot.cap, robot.batteryPercent,
             robot.motorPowerOn ? "M" : "", robot.obstacleDetectedByLaser ? "O" : "",
             robot.laserStale ? "K" : "", robot.batteryIsLow ? "B" : "");
    }
    if (now - lastNav >= NAV_MS) {
        lastNav = now;
        char nav[160];
        nav_debug(nav, sizeof(nav));
        line("N,%lu,%s", (unsigned long)now, nav);
    }

    bool finished = now - lastAuto > TAIL_MS;
    if (finished || now - lastMap >= MAP_MS) {
        lastMap = now;
        line("E,%lu,carte", (unsigned long)now);
        nav_map_lines(put);
    }
    if (finished) {
        line("E,%lu,FIN (lignes perdues : %lu)", (unsigned long)now, (unsigned long)dropped);
        dropped = 0;
        recording = false;
        closing = true;
    }
}

const char* autoLogFlush() {
    static decltype(sd.open("/")) file;
    static char name[20] = "";
    static bool opened = false, failed = false;
    static uint32_t written = 0, lastSync = 0;

    if (!recording && !closing) { failed = false; return nullptr; }

    if (!opened && !failed && used > 0 && sdLock(50)) {
        static int number = 1;
        while (number < 1000) {
            snprintf(name, sizeof(name), "/debug_%03d.txt", number);
            if (!sd.exists(name)) break;
            number++;
        }
        opened = file.open(name, O_WRONLY | O_CREAT | O_APPEND);
        sdUnlock();
        written = 0;
        if (opened) {
            LOG_INFO("Journal : %s", name);
        } else {
            failed = true;
            LOG_ERROR("Impossible de creer %s", name);
        }
    }

    if (!opened && !failed) return nullptr;   // carte occupee : on garde le tampon, on reessaiera

    // Vide le tampon par petits morceaux (au plus un tampon entier par appel)
    char chunk[512];
    for (int i = 0; i < (int)(BUF_SIZE / sizeof(chunk)); i++) {
        if (!sdLock(100)) break;              // carte d'abord : rien n'est retire du tampon sinon
        if (xSemaphoreTake(bufMutex, pdMS_TO_TICKS(5)) != pdTRUE) { sdUnlock(); break; }
        size_t n = used < sizeof(chunk) ? used : sizeof(chunk);
        for (size_t k = 0; k < n; k++) chunk[k] = ring[(head + k) % BUF_SIZE];
        head = (head + n) % BUF_SIZE;
        used -= n;
        xSemaphoreGive(bufMutex);
        if (n > 0 && opened && written < MAX_BYTES) written += file.write((const uint8_t*)chunk, n);
        sdUnlock();
        if (n == 0) break;
    }

    // Enregistre chaque seconde : un plantage ne fait perdre que la fin
    if (opened && (millis() - lastSync > 1000 || (closing && used == 0)) && sdLock(100)) {
        lastSync = millis();
        file.sync();
        sdUnlock();
    }

    if (closing && used == 0) {
        closing = false;
        if (opened && sdLock(200)) {
            file.close();
            sdUnlock();
            opened = false;
            return name + 1;
        }
    }
    return nullptr;
}
