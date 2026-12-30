#include "brain.h"
#include <math.h>
#include <string.h>

static const float D2R = 0.01745329f;
static const float LOOK_CM = 150.0f;

static float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
static int cellOf(float cm) { return (int)floorf(cm / CELL_CM) + GRID_N / 2; }
static int coarseOf(float cm) { return (int)floorf(cm / (2 * CELL_CM)) + VIS_N / 2; }
static float coarseCm(int i) { return (i - VIS_N / 2) * 2 * CELL_CM + CELL_CM; }
static bool inGrid(int i, int j) { return i >= 0 && j >= 0 && i < GRID_N && j < GRID_N; }

// Case « déjà visité » correspondant à un point de la fenêtre
static int wrapIdx(float cm) { int i = (int)floorf(cm / 10.0f) % VISW_N; return i < 0 ? i + VISW_N : i; }
static uint8_t& visAt(Brain& b, float x, float y) { return b.vis[wrapIdx(y + b.offY)][wrapIdx(x + b.offX)]; }
static uint8_t visAt(const Brain& b, float x, float y) { return b.vis[wrapIdx(y + b.offY)][wrapIdx(x + b.offX)]; }

static void bump(Brain& b, float wx, float wy, int delta) {
  int i = cellOf(wx), j = cellOf(wy);
  if (!inGrid(i, j)) return;
  int v = b.grid[j][i] + delta;
  b.grid[j][i] = (int8_t)clampi(v, -40, 60);
}

void brainReset(Brain& b) {
  float spd  = (b.speedScale > 0.3f && b.speedScale < 3.0f) ? b.speedScale : 1.0f;
  float yaw  = (b.yawScale > 0.3f && b.yawScale < 3.0f) ? b.yawScale : 1.0f;
  float trim = (b.trim > -0.2f && b.trim < 0.2f) ? b.trim : 0.0f;
  BrainParams par = b.par;
  memset(static_cast<void*>(&b), 0, sizeof(b));
  b.par = par;
  if (b.par.track < 5) b.par = BrainParams();
  b.speedScale = spd; b.yawScale = yaw; b.trim = trim;
  b.mode = BR_SCAN;
  b.commitSide = 1;
}

static void setMode(Brain& b, BrainMode m, uint32_t now) {
  b.mode = m; b.modeAt = now; b.stallAt = now; b.learnAt = 0; b.gazeStep = 0; b.gazeAt = now;
}

void brainSetMission(Brain& b, Mission m, uint32_t now) {
  b.mission = m;
  b.hasGoal = false; b.hasWay = false; b.tgtOk = false;
  b.pathAt = 0;
  b.started = false;
  setMode(b, m == MIS_FOLLOW ? BR_FOLLOW : BR_SCAN, now);
}

void brainSetHome(Brain& b) { b.homeX = b.x; b.homeY = b.y; }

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
  shift((uint8_t*)b.danger, GRID_N, sx, sy);
  float ox = sx * CELL_CM, oy = sy * CELL_CM;
  b.x -= ox; b.y -= oy; b.loopX -= ox; b.loopY -= oy; b.homeX -= ox; b.homeY -= oy;
  b.goalI -= sx / 2; b.goalJ -= sy / 2;
  b.offX += ox; b.offY += oy;
}

static float wheelSpeed(const Brain& b, int pwm) {
  int a = pwm < 0 ? -pwm : pwm;
  if (a < 60) return 0;
  float v = SPEED_AT_200_CM_S * (a - 40) / 160.0f * b.speedScale;
  return pwm < 0 ? -v : v;
}

// Compare la rotation prévue à celle de la boussole pour se corriger
static void learnMotion(Brain& b, float vl, float vr, float modelStep, float compass) {
  int kind = 0;
  if (vl * vr < 0) kind = vl > 0 ? 1 : -1;                                   // pivot
  else if (vl > 8 && vr > 8 && fabsf(vl - vr) < 0.15f * (vl + vr)) kind = 2; // ligne droite
  if (kind != b.winKind || isnan(compass)) {
    b.winKind = isnan(compass) ? 0 : kind;
    b.winAt = b.clock; b.winModel = 0; b.winCompass = compass;
    return;
  }
  if (!kind) return;
  b.winModel += modelStep;
  uint32_t age = b.clock - b.winAt;
  float measured = wrap180(compass - b.winCompass);
  if (kind == 2) {
    if (age < 1500) return;
    float drift = measured - b.winModel;           // + : part à droite
    if (fabsf(drift) < 25) b.trim = clampf(b.trim + 0.0015f * drift, -0.15f, 0.15f);
  } else {
    if (fabsf(b.winModel) < 50) return;
    float ratio = measured / b.winModel;
    if (ratio > 0.4f && ratio < 2.5f) {
      b.yawScale = clampf(b.yawScale * (1.0f + 0.15f * (ratio - 1.0f)), 0.4f, 2.5f);
      b.reversed = 0;
    } else if (ratio < -0.4f && ++b.reversed == 4) {
      b.event = EV_PIVOT_REVERSED;                 // sens moteur ou boussole faux
    }
  }
  b.winAt = b.clock; b.winModel = 0; b.winCompass = compass;
}

void brainOdometry(Brain& b, int pl, int pr, float dt, float compassDeg) {
  b.clock += (uint32_t)(dt * 1000.0f + 0.5f);
  if (b.clock - b.decayAt > 2000) {              // oubli progressif (la position dérive)
    b.decayAt = b.clock;
    int8_t* g = &b.grid[0][0];
    for (int i = 0; i < GRID_N * GRID_N; i++) g[i] += (g[i] > 0) ? -1 : (g[i] < 0 ? 1 : 0);
    uint8_t* d = &b.danger[0][0];                // environ 8 minutes : la position derive
    for (int i = 0; i < GRID_N * GRID_N; i++) if (d[i]) d[i]--;
  }
  float vl = wheelSpeed(b, pl), vr = wheelSpeed(b, pr);
  float v = 0.5f * (vl + vr);
  float yawStep = (vl - vr) / b.par.track / D2R * YAW_SLIP * b.yawScale * dt;
  learnMotion(b, vl, vr, yawStep, compassDeg);
  b.heading += yawStep;
  if (!isnan(compassDeg)) {
    if (!b.headingInit) { b.heading = compassDeg; b.headingInit = true; }
    else b.heading += 0.03f * wrap180(compassDeg - b.heading);
  }
  b.heading = wrap180(b.heading);
  b.x += v * dt * sinf(b.heading * D2R);
  b.y += v * dt * cosf(b.heading * D2R);
  b.learnDist += v * dt;
  b.odo += fabsf(v) * dt;
  scrollMap(b);
  if (v != 0) { uint8_t& seen = visAt(b, b.x, b.y); if (seen < 250) seen++; }
}

// Suivi : accroche l'objet proche, puis ne lâche que ce qui reste cohérent
static void track(Brain& b, float bearing, int cm) {
  if (cm < 12 || cm > 130) return;
  bool fresh = b.tgtOk && b.clock - b.tgtAt < 1200;
  if (fresh) {
    if (fabsf(wrap180(bearing - b.tgtBearing)) > 40 || fabsf(cm - b.tgtDist) > 35) return;
    b.tgtBearing = wrap180(b.tgtBearing + 0.6f * wrap180(bearing - b.tgtBearing));
  } else {
    if (cm > 90) return;
    b.tgtBearing = wrap180(bearing);
    b.event = EV_FOUND;
  }
  b.tgtDist = cm; b.tgtAt = b.clock; b.tgtOk = true;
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
  if (b.mission == MIS_FOLLOW) track(b, b.heading + offsetDeg, cm);
}

// Le sonar ajoute des obstacles mais n'efface jamais (surfaces obliques invisibles)
void brainSenseSonar(Brain& b, int cm) {
  if (cm <= 0 || cm > 80) return;
  float h = b.heading * D2R;
  bump(b, b.x + cm * sinf(h), b.y + cm * cosf(h), 6);
}

void brainObstacleAt(Brain& b, int offsetDeg, int cm) {
  float h = (b.heading + offsetDeg) * D2R, sh = sinf(h), ch = cosf(h);
  for (int w = -10; w <= 10; w += 5) {
    int i = cellOf(b.x + cm * sh + w * ch), j = cellOf(b.y + cm * ch - w * sh);
    if (inGrid(i, j)) b.danger[j][i] = 255;
  }
}

// Distance libre dans un couloir de la largeur du robot
float brainClearance(const Brain& b, float headingDeg, float* unknownRatio) {
  float h = headingDeg * D2R, sh = sinf(h), ch = cosf(h);
  int unknown = 0, total = 0, hw = (int)b.par.halfWidth;
  float d;
  for (d = CELL_CM; d <= LOOK_CM; d += CELL_CM) {
    bool blocked = false;
    for (int w = -hw; w <= hw; w += 6) {
      int i = cellOf(b.x + d * sh + w * ch), j = cellOf(b.y + d * ch - w * sh);
      if (!inGrid(i, j)) continue;
      if (b.grid[j][i] >= 10 || b.danger[j][i]) { blocked = true; break; }
      total++;
      if (b.grid[j][i] == 0) unknown++;
    }
    if (blocked) break;
  }
  if (unknownRatio) *unknownRatio = total ? (float)unknown / total : 1.0f;
  return d - CELL_CM;
}

// ---------------- Planification : plus court chemin sur cases de 10 cm ----------------
namespace {
const int PN = VIS_N, CELLS = PN * PN, HEAP_MAX = 6000;
uint16_t gDist[CELLS];
int16_t  gPrev[CELLS];
uint8_t  gCost[CELLS];     // 0 libre, 1 près d'un obstacle, 2 interdit ; +4 occupé
uint32_t gHeap[HEAP_MAX];
int      gHeapN;

void heapPush(uint32_t v) {
  if (gHeapN >= HEAP_MAX) return;
  int i = gHeapN++;
  while (i > 0 && gHeap[(i - 1) / 2] > v) { gHeap[i] = gHeap[(i - 1) / 2]; i = (i - 1) / 2; }
  gHeap[i] = v;
}
uint32_t heapPop() {
  uint32_t top = gHeap[0], v = gHeap[--gHeapN];
  int i = 0;
  for (;;) {
    int c = 2 * i + 1;
    if (c >= gHeapN) break;
    if (c + 1 < gHeapN && gHeap[c + 1] < gHeap[c]) c++;
    if (gHeap[c] >= v) break;
    gHeap[i] = gHeap[c]; i = c;
  }
  if (gHeapN) gHeap[i] = v;
  return top;
}

void buildCosts(const Brain& b, int si, int sj) {
  memset(gCost, 0, sizeof(gCost));
  for (int j = 0; j < PN; j++)
    for (int i = 0; i < PN; i++) {
      if (b.grid[2*j][2*i] < 10 && b.grid[2*j][2*i+1] < 10 &&
          b.grid[2*j+1][2*i] < 10 && b.grid[2*j+1][2*i+1] < 10 &&
          !b.danger[2*j][2*i] && !b.danger[2*j][2*i+1] &&
          !b.danger[2*j+1][2*i] && !b.danger[2*j+1][2*i+1]) continue;
      for (int dj = -2; dj <= 2; dj++)
        for (int di = -2; di <= 2; di++) {
          int u = i + di, v = j + dj;
          if (u < 0 || v < 0 || u >= PN || v >= PN) continue;
          int near = (di < -1 || di > 1 || dj < -1 || dj > 1) ? 1 : 2;
          uint8_t& c = gCost[v * PN + u];
          if ((c & 3) < near) c = (c & 4) | near;
          if (!di && !dj) c |= 4;
        }
    }
  // collé à un mur : on doit pouvoir s'en éloigner
  for (int v = sj - 2; v <= sj + 2; v++)
    for (int u = si - 2; u <= si + 2; u++)
      if (u >= 0 && v >= 0 && u < PN && v < PN && !(gCost[v * PN + u] & 4)) gCost[v * PN + u] = 1;
}

void dijkstra(const Brain& b, int start) {
  memset(gDist, 0xFF, sizeof(gDist));
  gHeapN = 0;
  gDist[start] = 0; gPrev[start] = -1;
  heapPush((uint32_t)start);
  while (gHeapN) {
    uint32_t top = heapPop();
    int k = top & 0xFFF;
    uint32_t d = top >> 12;
    if (d > gDist[k]) continue;
    int i = k % PN, j = k / PN;
    for (int dj = -1; dj <= 1; dj++)
      for (int di = -1; di <= 1; di++) {
        int u = i + di, v = j + dj;
        if ((!di && !dj) || u < 0 || v < 0 || u >= PN || v >= PN) continue;
        int n = v * PN + u;
        if ((gCost[n] & 3) == 2 || (gCost[n] & 4)) continue;
        int step = (di && dj) ? 14 : 10;
        if ((gCost[n] & 3) == 1) step *= 2;
        if (b.grid[2*v][2*u] == 0) step += 3;      // l'inconnu coûte un peu plus
        uint32_t nd = d + step;
        if (nd < gDist[n]) { gDist[n] = nd; gPrev[n] = k; heapPush((nd << 12) | n); }
      }
  }
}

int unvisitedAround(const Brain& b, int i, int j) {
  int n = 0;
  for (int v = j - 1; v <= j + 1; v++)
    for (int u = i - 1; u <= i + 1; u++)
      if (!visAt(b, coarseCm(u), coarseCm(v))) n++;
  return n;
}
}  // namespace

// Choisit une destination et le premier point de passage pour l'atteindre
static void planPath(Brain& b, uint32_t now) {
  b.pathAt = now;
  b.hasWay = false;
  int si = clampi(coarseOf(b.x), 1, PN - 2), sj = clampi(coarseOf(b.y), 1, PN - 2);
  buildCosts(b, si, sj);
  dijkstra(b, sj * PN + si);

  int goal = -1;
  if (b.mission == MIS_HOME) {
    int hi = clampi(coarseOf(b.homeX), 2, PN - 3), hj = clampi(coarseOf(b.homeY), 2, PN - 3);
    float best = 1e9f;
    for (int k = 0; k < CELLS; k++) {            // la case atteignable la plus proche du but
      if (gDist[k] == 0xFFFF) continue;
      float d = hypotf((float)(k % PN - hi), (float)(k / PN - hj)) + 0.001f * gDist[k];
      if (d < best) { best = d; goal = k; }
    }
  } else {
    // on garde la destination tant qu'elle reste valable (évite les hésitations)
    if (b.hasGoal && b.goalI > 1 && b.goalJ > 1 && b.goalI < PN - 2 && b.goalJ < PN - 2 &&
        now - b.goalAt < 12000 && !visAt(b, coarseCm(b.goalI), coarseCm(b.goalJ)) && gDist[b.goalJ * PN + b.goalI] != 0xFFFF)
      goal = b.goalJ * PN + b.goalI;
    for (int pass = 0; pass < 2 && goal < 0; pass++) {
      float best = 1e9f;
      for (int j = 2; j < PN - 2; j++)
        for (int i = 2; i < PN - 2; i++) {
          int k = j * PN + i;
          if (gDist[k] == 0xFFFF || gDist[k] < 60 || unvisitedAround(b, i, j) < 7) continue;
          float bearing = atan2f((float)(i - si), (float)(j - sj)) / D2R;
          float cost = gDist[k] + 0.8f * fabsf(wrap180(bearing - b.heading));
          if (cost < best) { best = cost; goal = k; }
        }
      if (goal >= 0) { b.goalI = goal % PN; b.goalJ = goal / PN; b.goalAt = now; b.hasGoal = true; }
      else if (pass == 0) memset(b.vis, 0, sizeof(b.vis));  // tout vu : nouveau tour
    }
  }
  if (goal < 0 || gPrev[goal] < 0) return;

  int len = 0;
  for (int k = goal; gPrev[k] >= 0; k = gPrev[k]) len++;
  int k = goal;
  for (int skip = len - 4; skip > 0; skip--) k = gPrev[k];   // ~40 cm devant
  b.wayBearing = atan2f(coarseCm(k % PN) - b.x, coarseCm(k / PN) - b.y) / D2R;
  b.hasWay = true;
}

// ---------------- Choix local du cap ----------------
static float novelty(const Brain& b, float headingDeg, float clear) {
  float h = headingDeg * D2R;
  int fresh = 0, n = 0;
  for (float d = 25; d <= clear && d <= 120; d += 10) {
    n++;
    if (visAt(b, b.x + d * sinf(h), b.y + d * cosf(h)) == 0) fresh++;
  }
  return n ? (float)fresh / n : 0;
}

// Note chaque direction : place libre, nouveauté, trajet, effort de rotation, constance
static void plan(Brain& b, uint32_t now) {
  if (!b.pathAt || now - b.pathAt >= 600) planPath(b, now);
  float best = -1e9f, bestOff = 180, bestClear = 0;
  bool committed = (int32_t)(b.commitUntil - now) > 0;
  float homeDist = hypotf(b.homeX - b.x, b.homeY - b.y);
  float needed = (b.mission == MIS_HOME && homeDist < 40) ? 20.0f : 30.0f;
  for (int off = -180; off < 180; off += 10) {
    float unk;
    float clear = brainClearance(b, b.heading + off, &unk);
    if (clear < needed) continue;
    bool home = b.mission == MIS_HOME;           // au retour : moins d'hésitation à tourner
    float score = 0.5f * clear * (1.0f + 0.3f * unk)
                - (home ? 0.4f : b.par.wTurn) * fabsf((float)off)
                - (home ? 0.5f : b.par.wKeep) * fabsf(wrap180(b.heading + off - b.targetHeading));
    if (b.mission == MIS_EXPLORE) score += b.par.wNovel * novelty(b, b.heading + off, clear);
    if (b.hasWay) {
      float weight = b.mission == MIS_HOME ? 1.6f : b.par.wPath;  // au retour, on suit le trajet
      score -= weight * fabsf(wrap180(b.heading + off - b.wayBearing));
    }
    if (committed && off * b.commitSide > 0) score += 40;
    if (score > best) { best = score; bestOff = off; bestClear = clear; }
  }
  b.planOffset = bestOff;
  b.planClear = bestClear;
  b.targetHeading = wrap180(b.heading + bestOff);
}

static void updateGaze(Brain& b, uint32_t now) {
  static const int SCAN[] = {-70, -35, 0, 35, 70};
  bool wide = b.mode == BR_SCAN || (b.mode == BR_FOLLOW && !b.tgtOk);
  uint32_t dwell = wide ? 320 : 270;
  if (now - b.gazeAt >= dwell) { b.gazeAt = now; b.gazeStep++; }
  if (wide) { b.gaze = SCAN[b.gazeStep % 5]; return; }
  if (b.mode == BR_FOLLOW) {                     // balaie autour de la cible
    static const int AROUND[] = {0, -25, 0, 25};
    int at = (int)clampf(wrap180(b.tgtBearing - b.heading), -60, 60);
    b.gaze = clampi(at + AROUND[b.gazeStep % 4], -80, 80);
    return;
  }
  int k = b.gazeStep % 6;                        // devant une fois sur deux
  int want = (int)clampf(b.planOffset, -60, 60);
  b.gaze = (k == 1) ? want : (k == 3) ? -40 : (k == 5) ? 40 : 0;
}

static void followStep(Brain& b, int front, BrainCmd& c) {
  if (b.tgtOk && b.clock - b.tgtAt > 2000) { b.tgtOk = false; b.event = EV_LOST; }
  if (!b.tgtOk) {
    // introuvable devant : se tourner par quarts, du côté où on l'a vue en dernier
    uint32_t lost = b.clock - b.tgtAt;
    if (lost > 2500 && lost % 2300 < 500) {
      float s = wrap180(b.tgtBearing - b.heading) >= 0 ? 1.0f : -1.0f;
      c.left = s; c.right = -s; c.steer = s;
    }
    return;
  }
  if (b.clock - b.tgtAt > 900) return;                      // on regarde, sans bouger
  float err = wrap180(b.tgtBearing - b.heading);
  if (fabsf(err) > 30) {
    float s = err > 0 ? 1.0f : -1.0f;
    c.left = s; c.right = -s; c.steer = s;
    return;
  }
  float speed = clampf((b.tgtDist - 40.0f) / 40.0f, -0.6f, 1.0f);
  if (fabsf(speed) < 0.2f) speed = 0;
  if (speed > 0 && front >= 0 && front <= BRAIN_STOP_CM) speed = 0;
  float turn = clampf(err / 60.0f, -0.4f, 0.4f);
  c.left  = clampf(speed * (1.0f + turn), -1, 1);
  c.right = clampf(speed * (1.0f - turn), -1, 1);
  c.steer = clampf(err / 45.0f, -1, 1);
}

BrainCmd brainThink(Brain& b, uint32_t now, int front) {
  BrainCmd c = {0, 0, 0, 0};
  if (!b.started) {
    b.started = true; b.targetHeading = b.heading; b.loopX = b.x; b.loopY = b.y;
    b.loopAt = now; setMode(b, b.mission == MIS_FOLLOW ? BR_FOLLOW : BR_SCAN, now);
  }
  if (b.mission == MIS_HOME && b.mode != BR_IDLE && hypotf(b.homeX - b.x, b.homeY - b.y) < 25) {
    setMode(b, BR_IDLE, now);
    b.event = EV_ARRIVED;
  }
  // Tourne-t-on en rond ? On s'impose alors un côté et on change franchement de cap
  if (now - b.loopAt > 20000) {
    if (b.mission != MIS_FOLLOW && b.mode != BR_IDLE && hypotf(b.x - b.loopX, b.y - b.loopY) < 40) {
      b.commitSide = -b.commitSide;
      b.commitUntil = now + 8000;
      b.targetHeading = wrap180(b.heading + 120 * b.commitSide);
      b.hasGoal = false;
      setMode(b, BR_PIVOT, now);
    }
    b.loopAt = now; b.loopX = b.x; b.loopY = b.y;
  }

  updateGaze(b, now);
  c.gazeDeg = b.gaze;
  uint32_t t = now - b.modeAt;

  switch (b.mode) {
    case BR_IDLE:
      break;

    case BR_FOLLOW:
      followStep(b, front, c);
      break;

    case BR_SCAN:
      if (t >= 1600) {
        b.pathAt = 0;
        plan(b, now);
        if (b.planClear < 20) {
          b.escapes++; b.event = EV_DEADEND; setMode(b, BR_REVERSE, now);
        } else if (fabsf(b.planOffset) > 20 || (front >= 0 && front <= BRAIN_STOP_CM)) {
          if (fabsf(b.planOffset) < 30) b.targetHeading = wrap180(b.heading + 45 * b.commitSide);
          setMode(b, BR_PIVOT, now);
        } else setMode(b, BR_DRIVE, now);
      }
      break;

    case BR_PIVOT: {
      float err = wrap180(b.targetHeading - b.heading);
      if (fabsf(err) < 12 || t > 2500) {
        setMode(b, b.mission == MIS_FOLLOW ? BR_FOLLOW : BR_DRIVE, now); b.planAt = now; break;
      }
      float s = err > 0 ? 1.0f : -1.0f;
      c.left = s; c.right = -s; c.steer = s;
      c.gazeDeg = (int)clampf(err, -60, 60);
      break;
    }

    case BR_REVERSE:
      if (t < 600 && brainClearance(b, b.heading + 180) >= 15) { c.left = c.right = -0.7f; break; }
      if (b.mission == MIS_FOLLOW) { setMode(b, BR_FOLLOW, now); break; }
      // demi-tour, en alternant le côté ; plus franc si l'on insiste
      b.commitSide = -b.commitSide;
      b.targetHeading = wrap180(b.heading + (b.escapes > 2 ? 170 : 110) * b.commitSide);
      if (b.escapes > 2) b.escapes = 0;
      b.hasGoal = false;
      setMode(b, BR_PIVOT, now);
      break;

    case BR_DRIVE: {
      if (front >= 0 && front <= BRAIN_STOP_CM) { setMode(b, BR_SCAN, now); break; }
      if (now - b.planAt >= 400) { b.planAt = now; plan(b, now); }
      if (b.planClear < 20) { setMode(b, BR_SCAN, now); break; }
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
      if (front < 0 || front >= 190 || fabsf(front - b.stallRef) > 4) { b.stallRef = front; b.stallAt = now; }
      else if (now - b.stallAt > 3000) {
        brainObstacleAt(b, 0, 16); b.escapes++; setMode(b, BR_REVERSE, now); break;
      }
      // Apprentissage de la vitesse : distance estimée contre distance mesurée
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
  if (col == cellOf(b.homeX) && j == cellOf(b.homeY)) return 'M';
  int v = b.grid[j][col];
  if (b.danger[j][col]) return '!';
  if (v >= 10) return '#';
  if (visAt(b, (col - GRID_N / 2) * CELL_CM + 2.0f, (j - GRID_N / 2) * CELL_CM + 2.0f)) return 'o';
  return v < 0 ? '.' : ' ';
}
