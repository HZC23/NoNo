// Surveillance du sol en roulant. Logique pure, testable sur PC.
#ifndef GROUND_WATCH_H
#define GROUND_WATCH_H
#include <stdint.h>

enum GwStatus {
    GW_WAIT,     // sol pas encore vu : ne pas avancer
    GW_OK,       // sol vu recemment
    GW_DANGER    // vide, ou plus aucune mesure du sol : arreter
};

struct GroundWatch {
    int      step = 0;          // position dans le balayage
    uint32_t stepMs = 0;        // debut de la position en cours
    uint32_t floorMs = 0;       // derniere bonne mesure du sol (ou depart)
    uint32_t callMs = 0;        // dernier appel : sert a savoir si elle est active
    uint8_t  seen = 0;          // points vus depuis le depart : centre 1, angle bas 2, angle haut 4
    bool     open = false;      // autorisation d'avancer
    bool     strict = false;    // apres un danger : revoir les trois points
    bool     latched = false;   // manuel : attendre que le pilote lache l'avance
};

// Angle horizontal et inclinaison (baissee ou non) voulus pour la position en cours
int  gwPan(const GroundWatch& g);
bool gwDown(const GroundWatch& g);
bool gwActive(const GroundWatch& g, uint32_t now);

// A appeler a chaque tour tant que le robot veut avancer.
// sampleMs / cm : derniere mesure laser prise tourelle immobile.
GwStatus gwUpdate(GroundWatch& g, uint32_t now, uint32_t sampleMs, int cm, int voidCm);

#endif
