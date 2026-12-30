// Perception : fusion laser (tourelle) + ultrason. Logique pure, testable sur PC.
#ifndef PERCEPTION_H
#define PERCEPTION_H
#include <stdint.h>

// Convention tourelle : vrai si un angle servo < 90 regarde à GAUCHE (cfg:TOURELLE_INVERSEE)
extern bool turretLowIsLeft;
#define TURRET_LOW_ANGLE_IS_LEFT turretLowIsLeft

#define PERC_BINS          19     // 0..180 deg, pas de 10
#define PERC_FAR_CM        200    // "rien vu à portée"
#define PERC_UNKNOWN       (-1)
#define PERC_LASER_TTL_MS  1500   // au-delà, la mesure est oubliée
#define PERC_US_TTL_MS     300
#define PERC_STOP_CM       18     // arrêt et recherche d'un passage
#define PERC_SIDE_STOP_CM  14
#define PERC_SLOW_CM       80
#define PERC_MIN_GAP_CM    40

struct Perception {
  int      cm[PERC_BINS];
  uint32_t at[PERC_BINS];
  int      us[3];
  uint32_t usAt[3];
  int      usIdx;
};

void percReset(Perception& p);
void percAddLaser(Perception& p, int panDeg, int cm, uint32_t now);
void percAddUltrasonic(Perception& p, int cm, uint32_t now);    // cm <= 0 : ignoré
int  percUltrasonic(const Perception& p, uint32_t now);         // médiane, ou PERC_UNKNOWN
int  percSector(const Perception& p, int fromDeg, int toDeg, uint32_t now); // minimum, ou PERC_UNKNOWN
int  percFront(const Perception& p, uint32_t now);              // min(laser 80..100, ultrason)
int  percLeft(const Perception& p, uint32_t now);
int  percRight(const Perception& p, uint32_t now);
// Meilleur cap libre : écart en degrés (+ = à droite). false si aucun passage.
bool percBestGap(const Perception& p, int minCm, uint32_t now, int& outOffsetDeg);

#endif
