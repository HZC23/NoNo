#include "ground_watch.h"

namespace {
// Le centre revient une fois sur deux ; la derniere position regarde au loin
const int PAN[]  = {90, 60, 90, 120, 90, 60, 90, 120, 90};
const bool DOWN[] = {true, true, true, true, true, true, true, true, false};
const int STEPS = 9;

const uint32_t SETTLE_MS  = 100;   // mesures trop tot apres un mouvement : ignorees
const uint32_t STEP_MAX   = 500;   // position abandonnee sans mesure
const uint32_t BLIND_MAX  = 900;   // sans vue du sol : danger
const uint32_t PAUSE_MAX  = 100;   // au-dela, on repart de zero

void restart(GroundWatch& g, uint32_t now) {
    g.step = 0;
    g.stepMs = g.floorMs = now;
    g.seen = 0;
    g.open = false;
}
}

int  gwPan(const GroundWatch& g)  { return PAN[g.step]; }
bool gwDown(const GroundWatch& g) { return DOWN[g.step]; }
bool gwActive(const GroundWatch& g, uint32_t now) { return g.callMs != 0 && now - g.callMs <= PAUSE_MAX; }

GwStatus gwUpdate(GroundWatch& g, uint32_t now, uint32_t sampleMs, int cm, int voidCm) {
    if (!gwActive(g, now)) restart(g, now);
    g.callMs = now ? now : 1;

    bool fresh = (int32_t)(sampleMs - (g.stepMs + SETTLE_MS)) > 0;
    if (fresh && DOWN[g.step]) {
        if (cm > voidCm) {
            g.strict = true;
            restart(g, now);
            return GW_DANGER;
        }
        g.floorMs = now;
        g.seen |= PAN[g.step] == 90 ? 1 : (PAN[g.step] < 90 ? 2 : 4);
        if ((g.seen & (g.strict ? 7 : 1)) == (g.strict ? 7 : 1)) {
            g.open = true;
            g.strict = false;
        }
    }
    if (fresh || now - g.stepMs > STEP_MAX) {
        g.step = (g.step + 1) % STEPS;
        g.stepMs = now;
    }

    // Avant l'autorisation de depart, il faut plus de temps pour les trois points
    if (now - g.floorMs > (g.open ? BLIND_MAX : 2 * BLIND_MAX)) {
        g.strict = true;
        restart(g, now);
        return GW_DANGER;
    }
    return g.open ? GW_OK : GW_WAIT;
}
