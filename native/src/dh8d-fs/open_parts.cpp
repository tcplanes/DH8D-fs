#include "dh8d.h"
#include "keep.h"
#include "sys.h"
#include "sound_mech.gen.h"
#include <cmath>
#include <cstdio>

namespace dh8d {
namespace mech { void click_at(int zone, int kind); }
namespace openparts {

enum { HDL, HATCH, ROPE_LID, ROPE, VEST_L, VEST_R, VEST_O, MASK1, MASK2, MASK3, GOG_O, PBE, HOOD, TORCH1, TORCH2, AXE, EXT, VIEWER, DSLIDE, DBOLT, DVENT, SEAT, ARM_LI, ARM_LO, ARM_RI, ARM_RO,
  GOGC_L, GOGC_R, GOG_L, GOG_R, WB, FLOOR, TRAY, HARN1, HARN2, HARN3, N };
struct Def { const char *name, *cmd; double sec, latch; int zone, open_snd, shut_snd; };       // latch: share of the way of the latch alone, heard when it lets go and catches
static const int H = mech::K_HATCH, PU = mech::K_PUSH, NO = mech::K_NONE;
static const Def D[N] = {
  {"HATCH_HDL", nullptr, 0.5, 0, mech::Z_O, H, H}, {"HATCH", nullptr, 1.4, 0, mech::Z_O, PU, PU}, {"ROPE_LID", nullptr, 0.8, 0, mech::Z_O, NO, H}, {"ROPE", nullptr, 0.9, 0, mech::Z_O, PU, PU},
  {"VEST_L", nullptr, 1.2, 0.14, mech::Z_LC, NO, NO}, {"VEST_R", nullptr, 1.2, 0.14, mech::Z_RC, NO, NO}, {"VEST_O", nullptr, 1.2, 0.14, mech::Z_O, NO, NO},
  {"MASK1", "DH8D_OXY_MASK1", 1.0, 0, mech::Z_LC, NO, PU}, {"MASK2", "DH8D_OXY_MASK2", 1.0, 0, mech::Z_RC, NO, PU}, {"MASK3", "DH8D_OXY_MASK3", 1.0, 0, mech::Z_RC, NO, PU},
  {"GOG_O", nullptr, 0.9, 0, mech::Z_RC, NO, PU}, {"PBE", nullptr, 1.2, 0.18, mech::Z_RC, NO, NO}, {"HOOD", nullptr, 1.0, 0, mech::Z_RC, NO, PU},
  {"TORCH1", nullptr, 0.8, 0, mech::Z_LC, NO, H}, {"TORCH2", nullptr, 0.8, 0, mech::Z_LC, NO, H}, {"AXE", nullptr, 1.3, 0.26, mech::Z_LC, NO, NO}, {"EXT", nullptr, 1.5, 0.30, mech::Z_LC, NO, NO},
  {"VIEWER", nullptr, 0.5, 0, mech::Z_P, NO, PU}, {"DSLIDE", nullptr, 0.3, 0, mech::Z_P, H, H}, {"DBOLT", nullptr, 0.35, 0, mech::Z_P, H, H}, {"DVENT", "", 0.35, 0, mech::Z_P, PU, H},
  {"SEAT", nullptr, 2.2, 0.20, mech::Z_P, PU, H}, {"ARM_LI", nullptr, 0.9, 0, mech::Z_LC, PU, PU}, {"ARM_LO", nullptr, 0.9, 0, mech::Z_LC, PU, PU}, {"ARM_RI", nullptr, 0.9, 0, mech::Z_RC, PU, PU}, {"ARM_RO", nullptr, 0.9, 0, mech::Z_RC, PU, PU},
  {"GOGC_L", nullptr, 0.8, 0, mech::Z_LC, NO, H}, {"GOGC_R", nullptr, 0.8, 0, mech::Z_RC, NO, H},
  {"GOG_L", nullptr, 0.9, 0, mech::Z_LC, NO, PU}, {"GOG_R", nullptr, 0.9, 0, mech::Z_RC, NO, PU}, {"WB", nullptr, 0.8, 0, mech::Z_P, NO, H},
  {"FLOOR", nullptr, 1.2, 0.12, mech::Z_P, PU, PU}, {"TRAY", nullptr, 1.2, 0, mech::Z_P, NO, PU},
  {"HARN1", "", 0.6, 0, mech::Z_LC, NO, NO}, {"HARN2", "", 0.6, 0, mech::Z_RC, NO, NO}, {"HARN3", "", 0.6, 0, mech::Z_RC, NO, NO}};
static const double kDrop = 0.035, kClear = 48;          // hatch at VENT; visor position that leaves the lid of the vest stowage free
static int cmd[N], pos[N] = {-1}, id_door = -1, id_door_pos = -1, id_depress = -1, id_line[3], id_btn[3], id_vis[2][2];
static double P[N], t_run = 0, vis_t[2] = {0, 0};
static bool vent = false;

static void init() {
  char b[48];
  for (int i = 0; i < N; i++) {
    std::snprintf(b, sizeof b, "DH8D_OPN_%s", D[i].name); cmd[i] = !D[i].cmd ? lv(b) : *D[i].cmd ? lv(D[i].cmd) : -1;
    std::snprintf(b, sizeof b, "DH8D_OPN_%s_P", D[i].name); pos[i] = lv(b); P[i] = 0;
  }
  for (int k = 0; k < 3; k++) { std::snprintf(b, sizeof b, "DH8D_OXY_LINE%d", k + 1); id_line[k] = lv(b); std::snprintf(b, sizeof b, "DH8D_OXY_BTN%d", k + 1); id_btn[k] = lv(b); }
  for (int s = 0; s < 2; s++) { std::snprintf(b, sizeof b, "DH8D_VISOR_%c_POS", s ? 'R' : 'L'); id_vis[s][0] = lv(b); std::snprintf(b, sizeof b, "DH8D_VISOR_%c_DN", s ? 'R' : 'L'); id_vis[s][1] = lv(b); vis_t[s] = 0; }
  id_door = lv("DH8D_FD_DOOR"); id_door_pos = lv("DH8D_FD_DOOR_POS"); id_depress = lv("DH8D_FAIL_DEPRESS"); t_run = 0; vent = false;
}

static bool want(int i) { return lvg(cmd[i]) > 0.5; }
static void keep(int i, bool v) { if (want(i) != v) lvs(cmd[i], v ? 1 : 0); }

// before the door moves: what a locked, blocked or pressed part does not do
static void rules() {
  const bool gnd = S.on_ground, press = std::fabs(S.ai.diff) > 0.1;
  if (P[HDL] < 0.5 && want(HDL) && (!gnd || press)) { keep(HDL, false); if (t_run >= 2) mech::click_at(mech::Z_O, mech::K_PUSH); }      // held by the pressure: gives a little, no more
  if (P[HATCH] < 0.5 && want(HATCH) && (P[HDL] < 0.95 || !want(HDL))) keep(HATCH, false);
  if (P[HATCH] > kDrop + 0.005 || want(HATCH)) keep(HDL, true);
  if (want(ROPE) && (P[ROPE_LID] < 0.9 || P[HATCH] < 0.95 || !want(HATCH))) keep(ROPE, false);
  if (P[ROPE] > 0.02) keep(ROPE_LID, true);
  static const int kIn[4][2] = {{HOOD, PBE}, {GOG_L, GOGC_L}, {GOG_R, GOGC_R}, {TRAY, FLOOR}};      // what lies behind a lid comes out only when it is open
  for (const auto& q : kIn) if (P[q[0]] < 0.02 && want(q[0]) && P[q[1]] < 0.9) keep(q[0], false);
  const bool open = lvg(id_door_pos) > 0.001;
  if (open) for (int i = DSLIDE; i <= DBOLT; i++) if (P[i] < 0.5) keep(i, false);
  if (!open && lvg(id_door) > 0.5 && (P[DSLIDE] > 0.02 || P[DBOLT] > 0.02 || want(DSLIDE) || want(DBOLT))) { lvs(id_door, 0); if (t_run >= 2) mech::click_at(mech::Z_P, mech::K_PUSH); }
  const bool fail = lvg(id_depress) > 0.5; vent = fail && (vent || S.ai.diff > 0.5);
  for (int s = 0; s < 2; s++) {                           // visor under the ceiling and the lid of the vest stowage
    const int v = VEST_L + s; const bool up = lvg(id_vis[s][1]) < 0.5, need = want(v) || P[v] > D[v].latch;
    if (need && up && lvg(id_vis[s][0]) < kClear - 0.5) { lvs(id_vis[s][0], kClear); vis_t[s] = 0; }
    vis_t[s] = need ? vis_t[s] + dt() : 0;
  }
}

static void update() {
  const bool settle = t_run < 2.0; if (settle) t_run += dt();                                   // the panel state is being loaded: no movement, no sound
  for (int i = 0; i < N; i++) {
    double to = i >= HARN1 ? (lvg(id_btn[i - HARN1]) > 0.5 && lvg(id_line[i - HARN1]) > 0.5 ? 1 : 0) : i == DVENT ? vent : want(i);
    if (i == HATCH && to < 0.5) to = P[ROPE] > 0.02 ? 1 : P[HDL] > 0.95 ? kDrop : 0;                  // the rope comes in first
    if (i == HDL && to < 0.5 && P[HATCH] > kDrop + 0.005) to = 1;
    if ((i == VEST_L || i == VEST_R) && to > 0.5 && vis_t[i - VEST_L] < 0.6 && !settle) to = std::fmax(P[i], D[i].latch);      // the visor goes out of the way
    const double was = P[i], r = dt() / D[i].sec * (i >= HARN1 && to < 0.5 ? 0.25 : 1), L = D[i].latch;
    if (settle) P[i] = to; else P[i] = to > was ? std::fmin(to, was + r) : std::fmax(to, was - r);
    if (P[i] == was && !settle) continue;
    lvs(pos[i], P[i]);
    if (settle) continue;
    if (L > 0 && ((was < L && P[i] >= L) || (was >= L && P[i] < L))) mech::click_at(D[i].zone, H);
    if (was == 0 && L <= 0 && D[i].open_snd == NO && i < HARN1) mech::click_at(D[i].zone, H);          // leaves its catch, clip or cup
    if (was < 1 && P[i] >= 1 && (D[i].open_snd != NO || (L > 0 && i <= PBE))) mech::click_at(D[i].zone, D[i].open_snd != NO ? D[i].open_snd : PU);     // against its stop
    if (was > 0 && P[i] <= 0 && D[i].shut_snd != NO) mech::click_at(D[i].zone, D[i].shut_snd);
  }
  if (!S.on_ground) SX.cab_leak_ext += P[HATCH] > kDrop + 0.005 ? 0.9 : P[HDL] > 0.5 ? 0.3 : 0;               // taken off with the hatch not locked
}

// ---- state slots (keep.h)
DH8D_KEEP(open_parts) {
  KEEP(P);
  if (!k.save && pos[0] >= 0) for (int i = 0; i < N; i++) lvs(pos[i], P[i]);              // written otherwise only while something moves
}
// ---- end of state slots

}  // namespace openparts
}  // namespace dh8d

DH8D_SYSTEM(open_rules, ::dh8d::O_GEAR + 1, ::dh8d::openparts::init, ::dh8d::openparts::rules)
DH8D_SYSTEM(open_parts, ::dh8d::O_GEAR + 3, nullptr, ::dh8d::openparts::update)
