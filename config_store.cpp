// Parametres de /config.txt : lecture, modification par port serie, ecriture sur SD.
#include "config_store.h"
#include "hardware.h"
#include "robot.h"
#include "logger.h"
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <strings.h>

namespace {

const char* const CONFIG_PATH = "/config.txt";
const char* const TMP_PATH    = "/config.tmp";
const char* const BACKUP_PATH = "/config.bak";
const uint32_t BLOCK_TIMEOUT_MS = 60000;
const size_t LINE_SIZE = 192;

enum : uint8_t { NOTE_NONE, NOTE_REBOOT, NOTE_UNUSED };

// Un seul des trois pointeurs (i, f, u) est renseigne selon le type
struct Param {
    const char* key;
    int Robot::* i;
    float Robot::* f;
    unsigned long Robot::* u;
    float lo, hi;
    uint8_t note;
};

Param pInt(const char* k, int Robot::* m, float lo, float hi, uint8_t note = NOTE_NONE) {
    return {k, m, nullptr, nullptr, lo, hi, note};
}
Param pFloat(const char* k, float Robot::* m, float lo, float hi, uint8_t note = NOTE_NONE) {
    return {k, nullptr, m, nullptr, lo, hi, note};
}
Param pULong(const char* k, unsigned long Robot::* m, float lo, float hi, uint8_t note = NOTE_NONE) {
    return {k, nullptr, nullptr, m, lo, hi, note};
}

// Pour ajouter un parametre : une ligne ici suffit.
const Param PARAMS[] = {
    pInt("CERVEAU",               &Robot::brainEnabled,       0, 1),
    pInt("CERVEAU_DEMI_LARGEUR",  &Robot::brainHalfWidth,     6, 30),
    pInt("CERVEAU_VOIE",          &Robot::brainTrack,         8, 40),
    pInt("CERVEAU_BRAQUAGE",      &Robot::brainSteerMax,    -45, 45),
    pInt("CERVEAU_BOUSSOLE",      &Robot::brainUseCompass,    0, 1),
    pInt("TOURELLE_INVERSEE",     &Robot::turretInverted,     0, 1),
    pInt("LUMINOSITE_LED",        &Robot::ledBrightness,      5, 255),
    pInt("SOL_EN_ROULANT",        &Robot::groundAuto,         0, 1),
    pInt("SOL_EN_MANUEL",         &Robot::groundManual,       0, 1),
    pInt("VITESSE_SOL",           &Robot::groundSpeed,        60, 255),
    pInt("LOG_AUTO",              &Robot::autoLog,            0, 1),
    pInt("MOTEURS_PERMUTES",      &Robot::swapMotors,         0, 1, NOTE_REBOOT),
    pInt("BOUSSOLE_MIROIR",       &Robot::compassMirrored,    0, 1),
    pInt("SONS",                  &Robot::soundsEnabled,      0, 1),
    pULong("SERIE_ARRET_MS",      &Robot::serialFailsafeMs, 500, 60000),
    pInt("VITESSE_MOYENNE",      &Robot::speedAvg,           0, 255),
    pInt("VITESSE_LENTE",        &Robot::speedSlow,          0, 255),
    pInt("VITESSE_ROTATION",     &Robot::speedRotation,      0, 255),
    pInt("MIN_SPEED_TO_MOVE",    &Robot::minSpeedToMove,     0, 255),
    pInt("NEUTRE_DIRECTION",     &Robot::servoNeutralDir,    0, 180),
    pInt("NEUTRE_TOURELLE",      &Robot::servoNeutralTurret, 0, 180),
    pInt("SERVO_DIR_MIN",        &Robot::servoDirMin,        0, 180),
    pInt("SERVO_DIR_MAX",        &Robot::servoDirMax,        0, 180),
    pInt("ANGLE_SOL",            &Robot::servoAngleGround,  90, 170),
    pULong("AVOID_BACKUP_DURATION_MS", &Robot::avoidBackupDuration, 0, 10000),
    pInt("MIN_DIST_FOR_VALID_PATH",    &Robot::minDistForValidPath, 0, 400),
    pInt("SEUIL_VIDE",                 &Robot::seuilVide,           0, 400),
    pULong("VL53L1X_TIMING_BUDGET_US", &Robot::laserTimingBudget,   33000, 1000000, NOTE_REBOOT),
    pULong("VL53L1X_INTER_MEASUREMENT_PERIOD_MS", &Robot::laserInterMeasurementPeriod, 33, 5000, NOTE_REBOOT),
    pULong("INITIAL_AUTONOMOUS_DELAY_MS", &Robot::initialAutonomousDelay, 0, 60000),
    pFloat("TOLERANCE_VIRAGE",        &Robot::turnTolerance,       0, 45),
    pFloat("CALIBRATION_MOTEUR_B",    &Robot::motorBCalibration,   0, 2),
    pFloat("ACCEL_RATE",              &Robot::accelRate,           0.01f, 1),
};
const int PARAM_COUNT = sizeof(PARAMS) / sizeof(PARAMS[0]);

struct Pending {
    int index;
    float value;
    char text[16];
    bool written;
};
Pending pending[PARAM_COUNT];   // une entree max par parametre
int pendingCount = 0;
bool blockOpen = false;
bool blockError = false;
uint32_t blockLastMs = 0;

char* trim(char* s) {
    while (isspace((unsigned char)*s)) s++;
    char* end = s + strlen(s);
    while (end > s && isspace((unsigned char)end[-1])) end--;
    *end = '\0';
    return s;
}

int findParam(const char* key) {
    for (int k = 0; k < PARAM_COUNT; k++) {
        if (strcasecmp(key, PARAMS[k].key) == 0) return k;
    }
    return -1;
}

int findPending(int index) {
    for (int k = 0; k < pendingCount; k++) {
        if (pending[k].index == index) return k;
    }
    return -1;
}

float currentValue(const Robot& r, const Param& p) {
    if (p.i) return (float)(r.*(p.i));
    if (p.f) return r.*(p.f);
    return (float)(r.*(p.u));
}

void applyValue(Robot& r, const Param& p, float v) {
    if (p.i == &Robot::speedAvg) {          // ne pas annuler le bridage batterie faible
        r.initialSpeedAvg = lroundf(v);
        if (!r.batteryIsLow) r.speedAvg = r.initialSpeedAvg;
    } else if (p.i == &Robot::speedSlow) {
        r.initialSpeedSlow = lroundf(v);
        if (!r.batteryIsLow) r.speedSlow = r.initialSpeedSlow;
    } else if (p.i) {
        r.*(p.i) = lroundf(v);
    } else if (p.f) {
        r.*(p.f) = v;
    } else {
        r.*(p.u) = (unsigned long)lroundf(v);
    }
}

// Analyse "CLE=VALEUR  # commentaire" (modifie text).
// Retourne nullptr si tout va bien ; index vaut -1 pour une ligne vide.
const char* parseAssignment(char* text, int& index, float& value, const char*& valueText) {
    index = -1;
    char* hash = strchr(text, '#');
    if (hash) *hash = '\0';
    char* line = trim(text);
    if (*line == '\0') return nullptr;

    char* eq = strchr(line, '=');
    if (!eq) return "'=' manquant";
    *eq = '\0';
    int found = findParam(trim(line));
    if (found < 0) return "cle inconnue";
    char* val = trim(eq + 1);
    if (*val == '\0') return "valeur vide";
    if (strlen(val) >= sizeof(pending[0].text)) return "valeur trop longue";

    char* end;
    float v = strtof(val, &end);
    if (end == val || *end != '\0' || !std::isfinite(v)) return "valeur non numerique";
    const Param& p = PARAMS[found];
    if (!p.f && v != floorf(v)) return "nombre entier attendu";
    if (v < p.lo || v > p.hi) return "valeur hors limites (voir cfg:list)";

    index = found;
    value = v;
    valueText = val;
    return nullptr;
}

// Lit une ligne ('\n' compris) ou un morceau si elle depasse le tampon
template <typename F>
int readChunk(F& file, char* buf, size_t size) {
    int n = 0;
    while (n < (int)size - 1) {
        int c = file.read();
        if (c < 0) break;
        buf[n++] = (char)c;
        if (c == '\n') break;
    }
    buf[n] = '\0';
    return n;
}

// ---------------- Ecriture de /config.txt ----------------

int matchPending(const char* line) {
    char tmp[LINE_SIZE];
    strncpy(tmp, line, sizeof(tmp) - 1);
    tmp[sizeof(tmp) - 1] = '\0';
    char* hash = strchr(tmp, '#');
    if (hash) *hash = '\0';
    char* eq = strchr(tmp, '=');
    if (!eq) return -1;
    *eq = '\0';
    int index = findParam(trim(tmp));
    return index < 0 ? -1 : findPending(index);
}

// Ecrit une copie modifiee dans /config.tmp puis remplace l'original.
// L'ancienne version reste dans /config.bak.
bool rewriteConfigFile() {
    auto out = sd.open(TMP_PATH, O_WRONLY | O_CREAT | O_TRUNC);
    if (!out) return false;

    bool ok = true;
    char lastChar = '\n';
    auto put = [&](const char* s) {
        size_t len = strlen(s);
        if (len == 0) return;
        if (out.write((const uint8_t*)s, len) != len) ok = false;
        lastChar = s[len - 1];
    };

    const char* eol = "\r\n";
    for (int k = 0; k < pendingCount; k++) pending[k].written = false;

    bool hadFile = sd.exists(CONFIG_PATH);
    if (hadFile) {
        auto in = sd.open(CONFIG_PATH, O_RDONLY);
        if (!in) {
            out.close();
            return false;
        }
        char line[LINE_SIZE];
        bool continuation = false, dropRest = false, firstLine = true;
        int n;
        while (ok && (n = readChunk(in, line, sizeof(line))) > 0) {
            bool startOfLine = !continuation;
            continuation = line[n - 1] != '\n';
            if (startOfLine) dropRest = false;
            else if (dropRest) continue;

            if (firstLine && !continuation) {
                eol = (n >= 2 && line[n - 2] == '\r') ? "\r\n" : "\n";
                firstLine = false;
            }

            int k = startOfLine ? matchPending(line) : -1;
            if (k < 0) {
                put(line);
                continue;
            }

            // Remplace la valeur en conservant le commentaire et la fin de ligne
            put(PARAMS[pending[k].index].key);
            put("=");
            put(pending[k].text);
            char* hash = strchr(line, '#');
            if (hash) {
                while (hash > line && (hash[-1] == ' ' || hash[-1] == '\t')) hash--;
                put(hash);
            } else if (continuation) {
                put(eol);
                dropRest = true;
            } else {
                put((n >= 2 && line[n - 2] == '\r') ? "\r\n" : "\n");
            }
            pending[k].written = true;
        }
        in.close();
    }

    for (int k = 0; k < pendingCount && ok; k++) {
        if (pending[k].written) continue;
        if (lastChar != '\n') put(eol);
        put(PARAMS[pending[k].index].key);
        put("=");
        put(pending[k].text);
        put(eol);
    }

    if (!out.sync()) ok = false;
    if (!out.close()) ok = false;
    if (!ok) return false;

    if (hadFile) {
        sd.remove(BACKUP_PATH);
        if (!sd.rename(CONFIG_PATH, BACKUP_PATH)) return false;
    }
    if (!sd.rename(TMP_PATH, CONFIG_PATH)) {
        if (hadFile) sd.rename(BACKUP_PATH, CONFIG_PATH);
        return false;
    }
    return true;
}

// ---------------- Commandes serie ----------------

void resetPending() {
    pendingCount = 0;
    blockError = false;
}

// Valide une ligne et la met en attente
void stageLine(const char* line, bool truncated) {
    char buf[CMD_BUFFER_SIZE];
    strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    int index;
    float value = 0;
    const char* text = "";
    const char* error = (truncated && !strchr(buf, '#'))
                        ? "ligne trop longue"
                        : parseAssignment(buf, index, value, text);
    if (error) {
        Serial.printf("[CFG] ERREUR \"%s\" : %s\n", line, error);
        blockError = true;
        return;
    }
    if (index < 0) return;

    int k = findPending(index);
    if (k < 0) k = pendingCount++;
    pending[k].index = index;
    pending[k].value = value;
    strcpy(pending[k].text, text);
}

float effectiveValue(const char* key) {
    int index = findParam(key);
    int k = findPending(index);
    return k >= 0 ? pending[k].value : currentValue(robot, PARAMS[index]);
}

// Tout ou rien : une seule erreur annule l'ensemble
void commitPending() {
    if (blockError) {
        Serial.println("[CFG] Aucune modification (corrigez les erreurs ci-dessus).");
        return;
    }
    if (pendingCount == 0) {
        Serial.println("[CFG] Rien a modifier.");
        return;
    }
    if (effectiveValue("SERVO_DIR_MIN") >= effectiveValue("SERVO_DIR_MAX")) {
        Serial.println("[CFG] ERREUR : SERVO_DIR_MIN doit etre inferieur a SERVO_DIR_MAX.");
        return;
    }
    if (!robot.sdCardReady || !rewriteConfigFile()) {
        Serial.println("[CFG] ERREUR : ecriture SD impossible, rien n'a ete applique.");
        return;
    }
    if (xSemaphoreTake(robotMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        Serial.println("[CFG] Fichier enregistre mais non applique : envoyez cfg:reload.");
        return;
    }
    for (int k = 0; k < pendingCount; k++) {
        applyValue(robot, PARAMS[pending[k].index], pending[k].value);
    }
    // Retour visuel immediat pour regler le point milieu de la direction
    if (robot.currentState == IDLE && findPending(findParam("NEUTRE_DIRECTION")) >= 0) {
        Servodirection.write(robot.servoNeutralDir);
    }
    xSemaphoreGive(robotMutex);

    for (int k = 0; k < pendingCount; k++) {
        const Param& p = PARAMS[pending[k].index];
        const char* note = p.note == NOTE_REBOOT ? " (redemarrage requis)"
                         : p.note == NOTE_UNUSED ? " (attention : non utilise par le code actuel)"
                         : "";
        Serial.printf("[CFG] OK %s=%s%s\n", p.key, pending[k].text, note);
    }
}

void printParam(const Param& p) {
    const char* note = p.note == NOTE_REBOOT ? "  [redemarrage]"
                     : p.note == NOTE_UNUSED ? "  [non utilise]"
                     : "";
    Serial.printf("  %s=%g  (%g a %g)%s\n", p.key, currentValue(robot, p), p.lo, p.hi, note);
}

void printHelp() {
    Serial.println("[CFG] Commandes :");
    Serial.println("  cfg:list                  toutes les valeurs");
    Serial.println("  cfg:CLE                   une valeur");
    Serial.println("  cfg:CLE=VAL;CLE2=VAL2     modifier et enregistrer");
    Serial.println("  cfg:begin / lignes CLE=VAL / cfg:end   envoyer un bloc");
    Serial.println("  cfg:abort                 annuler le bloc");
    Serial.println("  cfg:reload                relire la carte SD");
}

} // namespace

bool configBlockOpen() { return blockOpen; }

void configSerialTick() {
    if (blockOpen && millis() - blockLastMs > BLOCK_TIMEOUT_MS) {
        blockOpen = false;
        resetPending();
        Serial.println("[CFG] Bloc annule (pas de cfg:end depuis 60 s).");
    }
}

bool configHandleSerialLine(const char* line, bool truncated) {
    while (isspace((unsigned char)*line)) line++;

    if (strncasecmp(line, "cfg:", 4) != 0) {
        if (!blockOpen) return false;
        // Les commandes habituelles (M:, E:...) restent actives pendant un bloc
        const char* colon = strchr(line, ':');
        const char* eq = strchr(line, '=');
        if (line[0] != '#' && colon && (!eq || colon < eq)) return false;
        blockLastMs = millis();
        stageLine(line, truncated);
        return true;
    }

    char buf[CMD_BUFFER_SIZE];
    strncpy(buf, line + 4, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    char* arg = trim(buf);

    if (*arg == '\0' || strcasecmp(arg, "help") == 0) {
        printHelp();
    } else if (strcasecmp(arg, "list") == 0) {
        for (int k = 0; k < PARAM_COUNT; k++) printParam(PARAMS[k]);
    } else if (strcasecmp(arg, "begin") == 0) {
        resetPending();
        blockOpen = true;
        blockLastMs = millis();
        Serial.println("[CFG] Bloc ouvert : envoyez CLE=VALEUR puis cfg:end");
    } else if (strcasecmp(arg, "end") == 0) {
        if (!blockOpen) {
            Serial.println("[CFG] Aucun bloc ouvert.");
        } else {
            commitPending();
            blockOpen = false;
            resetPending();
        }
    } else if (strcasecmp(arg, "abort") == 0) {
        blockOpen = false;
        resetPending();
        Serial.println("[CFG] Bloc annule.");
    } else if (strcasecmp(arg, "reload") == 0) {
        if (xSemaphoreTake(robotMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
            bool ok = loadConfig(robot);
            xSemaphoreGive(robotMutex);
            Serial.println(ok ? "[CFG] Carte SD relue." : "[CFG] ERREUR : relecture impossible.");
        }
    } else if (!strchr(arg, '=')) {
        int index = findParam(arg);
        if (index >= 0) printParam(PARAMS[index]);
        else Serial.println("[CFG] Cle inconnue (voir cfg:list).");
    } else if (blockOpen) {
        blockLastMs = millis();
        stageLine(arg, truncated);
    } else {
        resetPending();
        char* hash = strchr(arg, '#');
        if (hash) *hash = '\0';
        if (truncated && !hash) {
            Serial.println("[CFG] ERREUR : ligne trop longue, utilisez cfg:begin / cfg:end.");
        } else {
            char* state;
            for (char* part = strtok_r(arg, ";", &state); part; part = strtok_r(nullptr, ";", &state)) {
                stageLine(part, false);
            }
            commitPending();
        }
        resetPending();
    }
    return true;
}

// ---------------- Chargement ----------------

void configForEach(const Robot& robot, void (*fn)(const char* key, float value)) {
    for (int k = 0; k < PARAM_COUNT; k++) fn(PARAMS[k].key, currentValue(robot, PARAMS[k]));
}

bool loadConfig(Robot& robot) {
    if (!robot.sdCardReady) {
        LOG_WARN("SD Card not ready for loadConfig.");
        return false;
    }

    // Coupure de courant pendant une ecriture : on reprend la sauvegarde
    if (!sd.exists(CONFIG_PATH) && sd.exists(BACKUP_PATH)) {
        sd.rename(BACKUP_PATH, CONFIG_PATH);
    }

    auto file = sd.open(CONFIG_PATH, O_RDONLY);
    if (!file) {
        LOG_INFO("Config file '/config.txt' not found! Using defaults.");
        return false;
    }

    LOG_INFO("Loading config from /config.txt...");
    char line[LINE_SIZE];
    bool continuation = false;
    int n;
    while ((n = readChunk(file, line, sizeof(line))) > 0) {
        bool startOfLine = !continuation;
        continuation = line[n - 1] != '\n';
        if (!startOfLine) continue;   // suite d'un long commentaire

        int index;
        float value = 0;
        const char* text = "";
        const char* error = parseAssignment(line, index, value, text);
        if (error) LOG_WARN("Config : ligne ignoree (%s) : %s", error, line);
        else if (index >= 0) applyValue(robot, PARAMS[index], value);
    }
    file.close();
    LOG_INFO("Config loaded.");
    return true;
}
