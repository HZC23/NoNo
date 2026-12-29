#ifndef FONCTIONS_MOTRICES_H
#define FONCTIONS_MOTRICES_H

#include "hardware.h"
#include "config.h"

// Forward declaration
struct Robot;

// --- Public Function Prototypes ---
const char* stateToString(RobotState state);
void changeState(Robot& robot, RobotState newState, ObstacleAvoidanceState avoidState = AVOID_IDLE);
void updateMotorControl(Robot& robot);

// --- Orchestrator: called once per ControlTask tick (10ms / 100Hz) ---
// Routes execution to the correct macro-mode handler based on currentNavMode
// and currentState.  Safety intercepts happen BEFORE this is called.
void dispatchMode(Robot& robot);

// --- Mode Transition Helper ---
// Cleanly toggles between MANUAL_CONTROL and AUTONOMOUS_CONTROL:
// zeroes all speed consigns, re-centres the turret, resets avoidance state.
void toggleAutonomousMode(Robot& robot);

#endif // FONCTIONS_MOTRICES_H

