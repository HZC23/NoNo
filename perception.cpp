#include "perception.h"

bool turretLowIsLeft = true;

void percReset(Perception& p) {
  for (int i = 0; i < PERC_BINS; i++) { p.cm[i] = PERC_UNKNOWN; p.at[i] = 0; }
  for (int i = 0; i < 3; i++) { p.us[i] = PERC_UNKNOWN; p.usAt[i] = 0; }
  p.usIdx = 0;
}

static int binOf(int deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  return (deg + 5) / 10;
}

void percAddLaser(Perception& p, int panDeg, int cm, uint32_t now) {
  if (cm < 0) return;
  int b = binOf(panDeg);
  p.cm[b] = cm > PERC_FAR_CM ? PERC_FAR_CM : cm;
  p.at[b] = now;
}

void percAddUltrasonic(Perception& p, int cm, uint32_t now) {
  if (cm <= 0) return;
  p.us[p.usIdx] = cm;
  p.usAt[p.usIdx] = now;
  p.usIdx = (p.usIdx + 1) % 3;
}

int percUltrasonic(const Perception& p, uint32_t now) {
  int v[3], n = 0;
  for (int i = 0; i < 3; i++)
    if (p.us[i] > 0 && now - p.usAt[i] <= PERC_US_TTL_MS) v[n++] = p.us[i];
  if (n == 0) return PERC_UNKNOWN;
  for (int i = 1; i < n; i++)
    for (int j = i; j > 0 && v[j] < v[j - 1]; j--) { int t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
  return v[(n - 1) / 2];   // à 2 valeurs : la plus proche (prudence)
}

static int minKnown(int a, int b) {
  if (a == PERC_UNKNOWN) return b;
  if (b == PERC_UNKNOWN) return a;
  return a < b ? a : b;
}

int percSector(const Perception& p, int fromDeg, int toDeg, uint32_t now) {
  int best = PERC_UNKNOWN;
  for (int b = binOf(fromDeg); b <= binOf(toDeg); b++)
    if (p.cm[b] != PERC_UNKNOWN && now - p.at[b] <= PERC_LASER_TTL_MS) best = minKnown(best, p.cm[b]);
  return best;
}

int percFront(const Perception& p, uint32_t now) {
  return minKnown(percSector(p, 80, 100, now), percUltrasonic(p, now));
}

int percLeft(const Perception& p, uint32_t now) {
  return TURRET_LOW_ANGLE_IS_LEFT ? percSector(p, 50, 70, now) : percSector(p, 110, 130, now);
}

int percRight(const Perception& p, uint32_t now) {
  return TURRET_LOW_ANGLE_IS_LEFT ? percSector(p, 110, 130, now) : percSector(p, 50, 70, now);
}

bool percBestGap(const Perception& p, int minCm, uint32_t now, int& outOffsetDeg) {
  int bestScore = -100000;
  bool found = false;
  // Un cap n'est retenu que si lui ET ses deux voisins sont connus et libres (largeur du robot).
  for (int b = 1; b < PERC_BINS - 1; b++) {
    int worst = PERC_FAR_CM, sum = 0;
    bool ok = true;
    for (int k = b - 1; k <= b + 1; k++) {
      if (p.cm[k] == PERC_UNKNOWN || now - p.at[k] > 4000 || p.cm[k] <= minCm) { ok = false; break; }
      if (p.cm[k] < worst) worst = p.cm[k];
      sum += p.cm[k];
    }
    if (!ok) continue;
    int off = b * 10 - 90;
    int score = 2 * worst + sum / 3 - (off < 0 ? -off : off);
    if (score > bestScore) {
      bestScore = score;
      outOffsetDeg = TURRET_LOW_ANGLE_IS_LEFT ? off : -off;
      found = true;
    }
  }
  return found;
}
