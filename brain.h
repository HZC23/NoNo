// Cerveau de navigation : carte locale, estimation de position, choix de cap,
// mémoire des lieux visités, détection de blocage, apprentissage de la vitesse.
// C++ pur (aucune dépendance Arduino) : testable sur PC.
#ifndef BRAIN_H
#define BRAIN_H
#include <stdint.h>

#define GRID_N        96      // 96 x 5 cm = 4,8 m de côté, centrée sur le robot
#define CELL_CM       5
#define VIS_N         48      // lieux visités, cases de 10 cm

// --- À AJUSTER SUR LE ROBOT ---
#define ROBOT_HALF_WIDTH_CM  12      // demi-largeur + marge
#define ROBOT_TRACK_CM       15.0f   // voie (entre roues gauche et droite)
#define SPEED_AT_200_CM_S    35.0f   // valeur de départ, corrigée par apprentissage
#define YAW_SLIP             0.6f    // glissement en rotation

#define BRAIN_STOP_CM        18

enum BrainMode { BR_SCAN, BR_DRIVE, BR_PIVOT, BR_REVERSE };

struct BrainCmd {
  float left, right;   // -1..1 (fraction de la vitesse demandée)
  float steer;         // -1..1 (+ = droite) pour le servo de direction
  int   gazeDeg;       // où regarder (+ = droite)
};

struct Brain {
  int8_t  grid[GRID_N][GRID_N];   // >0 occupé, <0 libre, 0 inconnu
  uint8_t vis[VIS_N][VIS_N];
  float x, y, heading;            // cm, cm, degrés horaires
  float speedScale;               // appris
  BrainMode mode;
  uint32_t modeAt, planAt, decayAt, gazeAt, loopAt, stallAt, learnAt, commitUntil;
  float targetHeading, planOffset, planClear;
  float loopX, loopY, stallRef, learnRef, learnDist;
  int gazeStep, gaze, commitSide, escapes;
  bool headingInit, started;
};

void     brainReset(Brain& b);                        // efface la carte, garde l'appris
void     brainOdometry(Brain& b, int pwmLeft, int pwmRight, float dt, float compassDeg); // NAN = sans boussole
void     brainSenseLaser(Brain& b, int offsetDeg, int cm);
void     brainSenseSonar(Brain& b, int cm);
void     brainObstacleAt(Brain& b, int offsetDeg, int cm); // pare-chocs, vide, blocage
BrainCmd brainThink(Brain& b, uint32_t now, int frontCm);  // frontCm < 0 : inconnu
float    brainClearance(const Brain& b, float headingDeg, float* unknownRatio = nullptr);
char     brainMapChar(const Brain& b, int col, int row);
#endif
