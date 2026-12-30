// Distance par accelerometre, sur un trajet qui part de l'arret et y revient.
// C++ pur : testable sur PC.
#ifndef ACCEL_ODO_H
#define ACCEL_ODO_H

struct AccelOdo {
  float rx = 0, ry = 0, rz = 0;   // moyenne des mesures brutes a l'arret
  int   restCount = 0;
  float restFor = 0;              // s
  bool  moving = false;
  float v = 0, d = 0, t = 0, stillFor = 0;
};

// A appeler a cadence reguliere. ay = axe avant (brut). motorsOn = les moteurs tirent.
// Retourne la distance du trajet (cm) quand il vient de se terminer, sinon -1.
float accelOdoStep(AccelOdo& s, float ax, float ay, float az, bool motorsOn, float dt);
#endif
