// Cerveau de navigation : carte locale, estimation de position, planification de
// trajet, missions (explorer, rentrer, suivre), apprentissage des défauts du robot.
// C++ pur (aucune dépendance Arduino) : testable sur PC.
#ifndef BRAIN_H
#define BRAIN_H
#include <stdint.h>

#define GRID_N        96      // 96 x 5 cm = 4,8 m de côté, centrée sur le robot
#define CELL_CM       5
#define VIS_N         48      // cases de 10 cm pour la planification
#define VISW_N        100     // mémoire des lieux visités : 10 x 10 m (torique)

#define SPEED_AT_200_CM_S    35.0f   // valeur de départ, corrigée par apprentissage
#define YAW_SLIP             0.6f    // glissement en rotation, idem
#define BRAIN_STOP_CM        18

enum BrainMode  { BR_SCAN, BR_DRIVE, BR_PIVOT, BR_REVERSE, BR_IDLE, BR_FOLLOW };
enum Mission    { MIS_EXPLORE, MIS_HOME, MIS_FOLLOW };
enum BrainEvent { EV_NONE, EV_ARRIVED, EV_DEADEND, EV_FOUND, EV_LOST, EV_PIVOT_REVERSED };

struct BrainParams {
  float halfWidth = 12;   // demi-largeur du robot + marge (cm)
  float track     = 15;   // voie entre roues gauche et droite (cm)
  float wNovel    = 240;  // attrait du jamais vu
  float wTurn     = 0.9f; // coût de tourner
  float wKeep     = 0.7f; // constance (évite les hésitations)
  float wPath     = 0.6f; // obéissance au trajet planifié
};

struct BrainCmd {
  float left, right;   // -1..1 (fraction de la vitesse demandée)
  float steer;         // -1..1 (+ = droite) pour le servo de direction
  int   gazeDeg;       // où regarder (+ = droite)
};

struct Brain {
  int8_t  grid[GRID_N][GRID_N];   // >0 occupé, <0 libre, 0 inconnu
  uint8_t vis[VISW_N][VISW_N];
  uint8_t danger[GRID_N][GRID_N];  // vide, choc, blocage : le laser ne l'efface pas
  float odo;                       // distance roulee (cm), sans signe
  float offX, offY;               // position de la fenêtre dans la mémoire des lieux
  BrainParams par;
  float x, y, heading;            // cm, cm, degrés horaires
  float homeX, homeY;
  float speedScale, yawScale, trim;     // appris (trim > 0 : moteur droit à renforcer)
  BrainMode mode;
  Mission mission;
  BrainEvent event;               // à consommer par l'appelant
  uint32_t clock;                 // ms, avancé par l'odométrie
  uint32_t modeAt, planAt, pathAt, decayAt, gazeAt, loopAt, stallAt, learnAt, commitUntil, goalAt;
  float targetHeading, planOffset, planClear, wayBearing;
  float loopX, loopY, stallRef, learnRef, learnDist;
  int gazeStep, gaze, commitSide, escapes, goalI, goalJ;
  bool headingInit, started, hasWay, hasGoal;
  // apprentissage de rotation / dérive
  uint32_t winAt; float winModel, winCompass; int winKind, reversed;
  // suivi
  float tgtBearing, tgtDist; uint32_t tgtAt; bool tgtOk;
};

void     brainReset(Brain& b);                        // efface la carte, garde l'appris
void     brainSetMission(Brain& b, Mission m, uint32_t now);
void     brainSetHome(Brain& b);                      // « ici, c'est la maison »
void     brainOdometry(Brain& b, int pwmLeft, int pwmRight, float dt, float compassDeg); // NAN = sans boussole
void     brainSenseLaser(Brain& b, int offsetDeg, int cm);
void     brainSenseSonar(Brain& b, int cm);
void     brainObstacleAt(Brain& b, int offsetDeg, int cm); // pare-chocs, vide, blocage
BrainCmd brainThink(Brain& b, uint32_t now, int frontCm);  // frontCm < 0 : inconnu
float    brainClearance(const Brain& b, float headingDeg, float* unknownRatio = nullptr);
char     brainMapChar(const Brain& b, int col, int row);
#endif
