#include "hardware.h"
#include "robot.h"
#include "logger.h"
#include <cstring>

// Define the global SdFat object
SdFat sd;

bool setupSDCard() {
    LOG_DEBUG("Initializing SD card...");
    SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS_PIN);
    if (!sd.begin(SD_CS_PIN)) {
        LOG_ERROR("SD Card initialization failed!");
        return false;
    }
    LOG_INFO("SD Card initialized.");
    return true;
}

// Une seule passe sur le fichier (tirage "reservoir") : relire le fichier jusqu'a
// 25 fois par blague bloquait le coeur 0 et declenchait le watchdog.
bool getRandomJokeFromSD(Robot& robot, const char* filename, char* buffer, size_t bufferSize,
                         bool (*fits)(const char*)) {
    if (!robot.sdCardReady || bufferSize == 0) return false;

    auto jokesFile = sd.open(filename, O_RDONLY);
    if (!jokesFile) {
        LOG_ERROR("Error opening %s", filename);
        return false;
    }

    char line[128];
    size_t len = 0;
    bool overflow = false;
    long eligible = 0;

    auto finishLine = [&]() {
        line[len] = '\0';
        if (!overflow && len > 0 && fits(line)) {
            eligible++;
            if (random(eligible) == 0) {
                strncpy(buffer, line, bufferSize - 1);
                buffer[bufferSize - 1] = '\0';
            }
        }
        len = 0;
        overflow = false;
    };

    uint8_t chunk[64];
    int n;
    while ((n = jokesFile.read(chunk, sizeof(chunk))) > 0) {
        for (int i = 0; i < n; i++) {
            char c = (char)chunk[i];
            if (c == '\n') finishLine();
            else if (c == '\r') continue;
            else if (len < sizeof(line) - 1) line[len++] = c;
            else overflow = true;
        }
    }
    finishLine();   // derniere ligne sans retour a la ligne

    jokesFile.close();
    return eligible > 0;
}

SdFat* get_sd_card() {
    return &sd;
}
