#include "accel_odo.h"
#include <math.h>

static const float SETTLE_S = 0.15f;   // vibrations de l'arret
static const int   REST_MIN = 15;      // mesures au repos avant de pouvoir partir
static const float MAX_S    = 4.0f;    // au-dela la derive domine

float accelOdoStep(AccelOdo& s, float ax, float ay, float az, bool motorsOn, float dt) {
  if (!s.moving) {
    if (!motorsOn) {
      s.restFor += dt;
      if (s.restFor < SETTLE_S) return -1;
      if (s.restCount < 50) s.restCount++;          // moyenne glissante
      s.rx += (ax - s.rx) / s.restCount;
      s.ry += (ay - s.ry) / s.restCount;
      s.rz += (az - s.rz) / s.restCount;
      return -1;
    }
    bool ready = s.restCount >= REST_MIN;
    s.restFor = 0;
    if (!ready) { s.restCount = 0; return -1; }
    s.moving = true;
    s.v = s.d = s.t = s.stillFor = 0;
  }

  // La gravite mesuree au repos donne l'echelle : aucune unite a regler
  float g = sqrtf(s.rx * s.rx + s.ry * s.ry + s.rz * s.rz);
  if (g <= 0) { s = AccelOdo(); return -1; }
  float a = (ay - s.ry) * 981.0f / g;               // cm/s2
  s.d += (s.v + 0.5f * a * dt) * dt;
  s.v += a * dt;
  s.t += dt;
  s.stillFor = motorsOn ? 0 : s.stillFor + dt;

  if (s.t > MAX_S) { s = AccelOdo(); return -1; }
  if (s.stillFor < 0.2f) return -1;

  // Le robot est arrete : toute vitesse restante est une erreur, repartie sur le trajet
  float cm = fabsf(s.d - 0.5f * s.v * s.t);
  s = AccelOdo();
  return cm;
}
