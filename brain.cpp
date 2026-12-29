#include "brain.h"
#include <math.h>
#include <string.h>

static const float D2R = 0.01745329f;
static const float LOOK_CM = 150.0f;

static float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static int cellOf(float cm) { return (int)floorf(cm / CELL_CM) + GRID_N / 2; }
static bool inGrid(int i, int j) { return i >= 0 && j >= 0 && i < GRID_N && j < GRID_N; }

static void bump(Brain& b, float wx, float wy, int delta) {
  int i = cellOf(wx), j = cellOf(wy);
  if (!inGrid(i, j)) return;
  int v = b.grid[j][i] + delta;
  b.grid[j][i] = (int8_t)(v > 60 ? 60 : (v < -40 ? -40 : v));
}

void brainReset(Brain& b) {
  float scale = (b.speedScale > 0.3f && b.speedScale < 3.0f) ? b.speedScale : 1.0f;
  memset(&b, 0, sizeof(b));
  b.speedScale = scale;
  b.mode = BR_SCAN;
  b.commitSide = 1;
}

// Décale la carte pour garder le robot au centre
static void scrollMap(Brain& b) {
  const int STEP = 16;
  int di = cellOf(b.x) - GRID_N / 2, dj = cellOf(b.y) - GRID_N / 2;
  int sx = di > STEP ? STEP : (di < -STEP ? -STEP : 0);
  int sy = dj > STEP ? STEP : (dj < -STEP ? -STEP : 0);
  if (!sx && !sy) return;
  auto shift = [](uint8_t* m, int n, int sx, int sy) {
    for (int k = 0; k < n; k++) {
      int j = sy >= 0 ? k : n - 1 - k;
      for (int l = 0; l < n; l++) {
        int i = sx >= 0 ? l : n - 1 - l;
        int a = i + sx, c = j + sy;
        m[j * n + i] = (a >= 0 && c >= 0 && a < n && c < n) ? m[c * n + a] : 0;
      }
    }
  };
  shift((uint8_t*)b.grid, GRID_N, sx, sy);
  shift(&b.vis[0][0], VIS_N, sx / 2, sy / 2);
  float ox = sx * CELL_CM, oy = sy * CELL_CM;
  b.x -= ox; b.y -= oy; b.loopX -= ox; b.loopY -= oy;
}

static float wheelSpeed(const Brain& b, int pwm) {
  int a = pwm < 0 ? -pwm : pwm;
  if (a < 60) return 0;
  float v = SPEED_AT_200_CM_S * (a - 40) / 160.0f * b.speedScale;
  return pwm < 0 ? -v : v;
}

void brainOdometry(Brain& b, int pl, int pr, float dt, float compassDeg) {
  float vl = wheelSpeed(b, pl), vr = wheelSpeed(b, pr);
  float v = 0.5f * (vl + vr);
  b.heading += (vl - vr) / ROBOT_TRACK_CM / D2R * YAW_SLIP * dt;
  if (!isnan(compassDeg)) {
    if (!b.headingInit) { b.heading = compassDeg; b.headingInit = true; }
    else b.heading += 0.03f * wrap180(compassDeg - b.heading);
  }
  b.heading = wrap180(b.heading);
  b.x += v * dt * sinf(b.heading * D2R);
  b.y += v * dt * cosf(b.heading * D2R);
  b.learnDist += v * dt;
  scrollMap(b);
  int i = (cellOf(b.x)) / 2, j = (cellOf(b.y)) / 2;
  if (v != 0 && i >= 0 && j >= 0 && i < VIS_N && j < VIS_N && b.vis[j][i] < 250) b.vis[j][i]++;
}

void brainSenseLaser(Brain& b, int offsetDeg, int cm) {
  if (cm <= 0) return;
  bool hit = cm < 160;
  float range = hit ? cm : 150;
  for (int s = -8; s <= 8; s += 4) {              // cône du capteur
    float h = (b.heading + offsetDeg + s) * D2R, sh = sinf(h), ch = cosf(h);
    for (float d = 8; d < range - CELL_CM; d += CELL_CM) bump(b, b.x + d * sh, b.y + d * ch, s ? -1 : -5);
    if (hit) bump(b, b.x + cm * sh, b.y + cm * ch, s ? 5 : 16);
  }
}

// Le sonar ajoute des obstacles mais n'efface jamais (surfaces obliques invisibles)
void brainSenseSonar(Brain& b, int cm) {
  if (cm <= 0 || cm > 80) return;
  float h = b.heading * D2R;
  bump(b, b.x + cm * sinf(h), b.y + cm * cosf(h), 6);
}

void brainObstacleAt(Brain& b, int offsetDeg, int cm) {
  float h = (b.heading + offsetDeg) * D2R, sh = sinf(h), ch = cosf(h);
  for (int w = -10; w <= 10; w += 5) bump(b, b.x + cm * sh + w * ch, b.y + cm * ch - w * sh, 60);
}

// Distance libre dans un couloir de la largeur du robot
float brainClearance(const Brain& b, float headingDeg, float* unknownRatio) {
  float h = headingDeg * D2R, sh = sinf(h), ch = cosf(h);
  int unknown = 0, total = 0;
  float d;
  for (d = CELL_CM; d <= LOOK_CM; d += CELL_CM) {
    bool blocked = false;
    for (int w = -ROBOT_HALF_WIDTH_CM; w <= ROBOT_HALF_WIDTH_CM; w += 6) {
      int i = cellOf(b.x + d * sh + w * ch), j = cellOf(b.y + d * ch - w * sh);
      if (!inGrid(i, j)) continue;
      if (b.grid[j][i] >= 10) { blocked = true; break; }
      total++;
      if (b.grid[j][i] == 0) unknown++;
    }
    if (blocked) break;
  }
  if (unknownRatio) *unknownRatio = total ? (float)unknown / total : 1.0f;
  return d - CELL_CM;
}

static float novelty(const Brain& b, float headingDeg, float clear) {
  float h = headingDeg * D2R;
  int fresh = 0, n = 0;
  for (float d = 25; d <= clear && d <= 120; d += 10) {
    int i = cellOf(b.x + d * sinf(h)) / 2, j = cellOf(b.y + d * cosf(h)) / 2;
    if (i < 0 || j < 0 || i >= VIS_N || j >= VIS_N) continue;
    n++;
    if (b.vis[j][i] == 0) fresh++;
  }
  return n ? (float)fresh / n : 0;
}

// Note chaque direction : place libre, nouveauté, effort de rotation, constance
static void plan(Brain& b, uint32_t now) {
  float best = -1e9f, bestOff = 180, bestClear = 0;
  bool committed = (int32_t)(b.commitUntil - now) > 0;
  for (int off = -180; off < 180; off += 10) {
    float unk;
    float clear = brainClearance(b, b.heading + off, &unk);
    if (clear < 30) continue;
    float score = 0.5f * clear * (1.0f + 0.3f * unk)
                + 150.0f * novelty(b, b.heading + off, clear)
                - 0.4f * fabsf((float)off)
                - 0.5f * fabsf(wrap180(b.heading + off - b.targetHeading));
    if (committed && off * b.commitSide > 0) score += 40;
    if (score > best) { best = score; bestOff = off; bestClear = clear; }
  }
  b.planOffset = bestOff;
  b.planClear = bestClear;
  b.targetHeading = wrap180(b.heading + bestOff);
}

static void setMode(Brain& b, BrainMode m, uint32_t now) {
  b.mode = m; b.modeAt = now; b.stallAt = now; b.learnAt = 0; b.gazeStep = 0; b.gazeAt = now;
}

static void updateGaze(Brain& b, uint32_t now) {
  static const int SCAN[] = {-70, -35, 0, 35, 70};
  uint32_t dwell = b.mode == BR_SCAN ? 320 : 270;
  if (now - b.gazeAt >= dwell) { b.gazeAt = now; b.gazeStep++; }
  if (b.mode == BR_SCAN) { b.gaze = SCAN[b.gazeStep % 5]; return; }
  int k = b.gazeStep % 6;                        // devant une fois sur deux
  int want = (int)clampf(b.planOffset, -60, 60);
  b.gaze = (k == 1) ? want : (k == 3) ? -40 : (k == 5) ? 40 : 0;
}

BrainCmd brainThink(Brain& b, uint32_t now, int front) {
  BrainCmd c = {0, 0, 0, 0};
  if (!b.started) {
    b.started = true; b.targetHeading = b.heading; b.loopX = b.x; b.loopY = b.y;
    b.loopAt = b.decayAt = now; setMode(b, BR_SCAN, now);
  }
  if (now - b.decayAt > 2000) {                  // oubli progressif (l'odométrie dérive)
    b.decayAt = now;
    int8_t* g = &b.grid[0][0];
    for (int i = 0; i < GRID_N * GRID_N; i++) g[i] += (g[i] > 0) ? -1 : (g[i] < 0 ? 1 : 0);
  }
  // Tourne-t-on en rond ? On s'impose alors un côté et on change franchement de cap
  if (now - b.loopAt > 20000) {
    if (hypotf(b.x - b.loopX, b.y - b.loopY) < 40) {
      b.commitSide = -b.commitSide;
      b.commitUntil = now + 8000;
      b.targetHeading = wrap180(b.heading + 120 * b.commitSide);
      setMode(b, BR_PIVOT, now);
    }
    b.loopAt = now; b.loopX = b.x; b.loopY = b.y;
  }

  updateGaze(b, now);
  c.gazeDeg = b.gaze;
  uint32_t t = now - b.modeAt;

  switch (b.mode) {
    case BR_SCAN:
      if (t >= 1600) {
        plan(b, now);
        if (b.planClear < 30) { b.escapes++; setMode(b, BR_REVERSE, now); }
        else if (fabsf(b.planOffset) > 20 || (front >= 0 && front <= BRAIN_STOP_CM)) {
          if (fabsf(b.planOffset) < 30) b.targetHeading = wrap180(b.heading + 45 * b.commitSide);
          setMode(b, BR_PIVOT, now);
        } else setMode(b, BR_DRIVE, now);
      }
      break;

    case BR_PIVOT: {
      float err = wrap180(b.targetHeading - b.heading);
      if (fabsf(err) < 12 || t > 2500) { setMode(b, BR_DRIVE, now); b.planAt = now; break; }
      float s = err > 0 ? 1.0f : -1.0f;
      c.left = s; c.right = -s; c.steer = s;
      c.gazeDeg = (int)clampf(err, -60, 60);
      break;
    }

    case BR_REVERSE:
      if (t < 600 && brainClearance(b, b.heading + 180) >= 15) { c.left = c.right = -0.7f; break; }
      // demi-tour, en alternant le côté ; plus franc si l'on insiste
      b.commitSide = -b.commitSide;
      b.targetHeading = wrap180(b.heading + (b.escapes > 2 ? 170 : 110) * b.commitSide);
      if (b.escapes > 2) b.escapes = 0;
      setMode(b, BR_PIVOT, now);
      break;

    case BR_DRIVE: {
      if (front >= 0 && front <= BRAIN_STOP_CM) { setMode(b, BR_SCAN, now); break; }
      if (now - b.planAt >= 400) { b.planAt = now; plan(b, now); }
      if (b.planClear < 30) { setMode(b, BR_SCAN, now); break; }
      float err = wrap180(b.targetHeading - b.heading);
      if (fabsf(err) > 70) { setMode(b, BR_PIVOT, now); break; }

      float ahead = brainClearance(b, b.heading);
      if (front >= 0 && front < ahead) ahead = front;
      float speed = clampf(0.5f + 0.5f * (ahead - BRAIN_STOP_CM) / 45.0f, 0.5f, 1.0f);
      if (front < 0 && speed > 0.5f) speed = 0.5f;
      float turn = clampf(err / 45.0f, -0.7f, 0.7f);
      c.left  = clampf(speed * (1.0f + turn), -1, 1);
      c.right = clampf(speed * (1.0f - turn), -1, 1);
      c.steer = clampf(err / 45.0f, -1, 1);

      // Blocage invisible (pied de chaise, fil...) : la distance devant ne bouge plus
      if (front < 0 || front > 100 || fabsf(front - b.stallRef) > 4) { b.stallRef = front; b.stallAt = now; }
      else if (now - b.stallAt > 3000) {
        brainObstacleAt(b, 0, 16); b.escapes++; setMode(b, BR_REVERSE, now); break;
      }
      // Apprentissage : compare la distance parcourue estimée à celle mesurée
      if (fabsf(err) < 8 && front > 40 && front < 150) {
        if (!b.learnAt) { b.learnAt = now; b.learnRef = front; b.learnDist = 0; }
        else if (now - b.learnAt > 1000) {
          float measured = b.learnRef - front;
          if (b.learnDist > 10) {
            float ratio = measured / b.learnDist;
            if (ratio > 0.5f && ratio < 2.0f)
              b.speedScale = clampf(b.speedScale * (1.0f + 0.1f * (ratio - 1.0f)), 0.4f, 2.5f);
          }
          b.learnAt = 0;
        }
      } else b.learnAt = 0;
      break;
    }
  }
  return c;
}

char brainMapChar(const Brain& b, int col, int row) {   // ligne 0 = nord
  int j = GRID_N - 1 - row;
  if (col == cellOf(b.x) && j == cellOf(b.y)) return 'R';
  int v = b.grid[j][col];
  if (v >= 10) return '#';
  if (b.vis[j / 2][col / 2]) return 'o';
  return v < 0 ? '.' : ' ';
}
