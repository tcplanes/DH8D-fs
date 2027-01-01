#include "sys.h"
#include "keep.h"
#include "cabin.h"
#include "cb.h"
#include "rec.h"
#include "dh8d.h"
#include "sound_mech.gen.h"
#include <cmath>
#include <cstdio>

namespace dh8d {
namespace mech { void click_at(int zone, int kind); }
namespace cabin {
enum Grp { LAV, LDR, GAL, ENT, WDR, AT1, AT2, GRP_N };
static const char *const kGrp[GRP_N] = {"LAV", "LDR", "GAL", "ENT", "WDR", "AT1", "AT2"};
enum How { LID, CATCH, HELD };                    // HELD = open while the hand is on it
constexpr Ctl NO = CTL_COUNT;
struct Part { Ctl c; int grp; float sec; How how; Ctl need[2] = {NO, NO}, clear[2] = {NO, NO}; };
#define G(x) (1 << x)
static const Part kP[] = {
  {CAB_LAV_WASTE, G(LAV), 0.6f, LID}, {CAB_LAV_CAB, G(LAV), 1.4f, LID}, {CAB_LAV_LID, G(LAV), 1.2f, LID}, {CAB_LAV_SEAT, G(LAV), 1.1f, LID, {CAB_LAV_LID, NO}},
  {CAB_LAV_FLUSH, G(LAV), 0.5f, HELD}, {CAB_LAV_TAP, G(LAV), 0.15f, HELD}, {CAB_LAV_SOAP, G(LAV), 0.15f, HELD}, {CAB_LAV_TOWEL, G(LAV), 0.9f, LID, {NO, NO}, {CAB_LAV_BABY, NO}}, {CAB_LAV_TISSUE, G(LAV), 0.5f, LID}, {CAB_LAV_BABY, G(LAV), 1.8f, LID, {NO, NO}, {CAB_LAV_TOWEL, NO}},
  {CAB_LAV_ASHO, G(LDR), 0.4f, LID}, {CAB_LAV_ASHI, G(LDR), 0.4f, LID}, {CAB_LAV_FLIP, G(LDR), 1.3f, LID},
  {CAB_GLAT_1, G(GAL), 0.35f, CATCH}, {CAB_GLAT_2, G(GAL), 0.35f, CATCH}, {CAB_GLAT_3, G(GAL), 0.35f, CATCH}, {CAB_GLAT_4, G(GAL), 0.35f, CATCH}, {CAB_TBRK_1, G(GAL), 0.35f, CATCH}, {CAB_TBRK_2, G(GAL), 0.35f, CATCH},
  {CAB_TROL_1, G(GAL), 2.4f, LID, {CAB_GLAT_1, CAB_GLAT_2}, {CAB_TDOOR_1, NO}}, {CAB_TROL_2, G(GAL), 2.4f, LID, {CAB_GLAT_3, CAB_GLAT_4}, {CAB_TDOOR_2, NO}},
  {CAB_TDOOR_1, G(GAL), 1.4f, LID}, {CAB_TDOOR_2, G(GAL), 1.4f, LID}, {CAB_GBOX_1, G(GAL), 1.8f, LID}, {CAB_GBOX_2, G(GAL), 1.8f, LID}, {CAB_GMISC, G(GAL), 1.3f, LID},
  {CAB_JUG_1, G(GAL), 1.2f, LID}, {CAB_JUG_2, G(GAL), 1.2f, LID}, {CAB_JTAP_1, G(GAL), 0.15f, HELD, {NO, NO}, {CAB_JUG_1, NO}}, {CAB_JTAP_2, G(GAL), 0.15f, HELD, {NO, NO}, {CAB_JUG_2, NO}},
  {CAB_GTABLE, G(GAL), 0.9f, LID}, {CAB_GWASTE, G(GAL), 1.0f, LID}, {CAB_GWFLAP, G(GAL), 0.3f, LID},
  {CAB_WARDDOOR, G(ENT) | G(WDR), 2.0f, LID}, {CAB_WARDTOP, G(ENT), 1.6f, LID},
  {CAB_ATT1_PAN, G(AT1), 1.0f, LID}, {CAB_ATT1_BELT, G(AT1), 0.9f, LID}, {CAB_ATT1_STOW, G(ENT), 1.1f, LID}, {CAB_ATT2_PAN, G(AT2), 1.0f, LID}, {CAB_ATT2_BELT, G(AT2), 0.9f, LID}, {CAB_ATT2_STOW, G(ENT), 1.1f, LID},
  {CAB_STOW_FWD, G(ENT), 1.9f, LID}, {CAB_PBE_FWD, G(ENT), 0.7f, LID, {CAB_STOW_FWD, NO}},
  {CAB_DRAWER_L, G(ENT), 1.3f, LID, {NO, NO}, {CAB_DRAWER_R, NO}}, {CAB_DRAWER_R, G(ENT), 1.3f, LID, {NO, NO}, {CAB_DRAWER_L, NO}},
  {CAB_BAGNET, G(ENT), 1.4f, LID},
};
#undef G
constexpr int N = sizeof kP / sizeof kP[0], kDrawers = 14;
static int at_[CTL_COUNT + 1];                                      // control -> row + 1
static int l_req[N], l_pos[N], l_grp[GRP_N], l_drw, l_drwp, l_water, l_bags, l_en, l_latch, l_lavdoor;
static double way[N], shown[N], hold[GRP_N], drw = 0, drw_shown = -1, lavdoor = 0, t_up = 0; static int out = 0, g_is[GRP_N], water = -1, bags = -1; static bool rel[2];
static AV a_gnd{"SIM ON GROUND", "bool", 0}, a_gs{"GROUND VELOCITY", "knots", 0}, a_bag{"PAYLOAD STATION WEIGHT", "pounds", 6};
static const double kTaxi = 25;                                     // kt
static const double kLavDoor = 0.45;                                // ways per second of the lavatory door (45 frames per second)

bool opens(Ctl c) { return at_[c] && kP[at_[c] - 1].how != HELD; }  // the sound of these parts is made here

static void snd(int kind) { if (t_up > 2 && lvg(l_en) > 0.5) mech::click_at(mech::Z_P, kind); }
static int row(Ctl c) { return c == NO ? -1 : at_[c] - 1; }
static bool asked(int i) { return lvg(l_req[i]) > 0.5; }
static void ask(int i, int v) { lvs(l_req[i], v); }
static int bay(int d) { return d <= kDrawers / 2 ? 0 : 1; }         // trolley of a drawer
static const Ctl kDoor[2] = {CAB_TDOOR_1, CAB_TDOOR_2}, kTrol[2] = {CAB_TROL_1, CAB_TROL_2}, kBrk[2] = {CAB_TBRK_1, CAB_TBRK_2};

static void init() {
  for (int &a : at_) a = 0;
  for (int i = 0; i < N; i++) {
    at_[kP[i].c] = i + 1; way[i] = 0; shown[i] = -1; l_req[i] = lv(kCtl[kP[i].c].lvar);
    char n[40]; std::snprintf(n, sizeof n, "DH8D_CABP_%s", kCtl[kP[i].c].id + 4); l_pos[i] = lv(n);
  }
  for (int g = 0; g < GRP_N; g++) { char n[24]; std::snprintf(n, sizeof n, "DH8D_CABG_%s", kGrp[g]); l_grp[g] = lv(n); hold[g] = 0; g_is[g] = -1; }
  l_drw = lv("DH8D_CAB_TDRW"); l_drwp = lv("DH8D_CABP_TDRW"); l_water = lv("DH8D_CABP_LAV_WATER"); l_bags = lv("DH8D_CABP_BAGS"); l_en = lv("DH8D_CAB_ENABLE"); l_latch = lv("DH8D_CAB_LAV_LATCH");
  l_lavdoor = lv("DH8D_CAB_LAVDOOR"); drw = lavdoor = t_up = 0; out = 0; drw_shown = water = bags = -1; rel[0] = rel[1] = false;
}

static void update() {
  const double d = dt(); t_up += d;
  bool act[GRP_N] = {};
  lavdoor = approach(lavdoor, lvg(l_lavdoor) > 0.5 ? 1 : 0, kLavDoor, d);
  const bool fast = a_gnd.get() > 0.5 && a_gs.get() > kTaxi;
  for (int k = 0; k < 2; k++) if (fast) { const int t = row(kTrol[k]); if (asked(t)) ask(t, 0); }
  // drawers of the trolleys: the one that is out goes back before the next one comes
  int want = (int)std::lround(lvg(l_drw)); if (want < 0 || want > kDrawers) want = 0;
  if (want) { const int dr = row(kDoor[bay(want)]); if (!asked(dr)) { lvs(l_drw, want = 0); snd(mech::K_HATCH); } else if (way[dr] < 1 && !out) want = 0; }
  if (out == 0 && want) { out = want; snd(mech::K_HATCH); }
  if (out) {
    const double was = drw; drw = approach(drw, want == out ? 1 : 0, 1 / 0.8, d); act[GAL] = true;
    if (drw != was && (drw == 1 || drw == 0)) snd(drw == 1 ? mech::K_PULL : mech::K_PUSH);
    if (drw == 0) out = 0;
  }
  { const double v = out ? out - 1 + drw * 0.9375 : 0; if (v != drw_shown) lvs(l_drwp, drw_shown = v); }
  for (int i = 0; i < N; i++) {
    const Part &p = kP[i]; const double was = way[i]; const bool home = was == 0; bool q = asked(i), go = true;
    if (p.how == HELD) {                                           // press: at once, as far as nothing is in the way
      const int c = row(p.clear[0]); way[i] = approach(was, q && (c < 0 || way[c] == 0) ? 1 : 0, 1 / p.sec, d);
    } else {
      if (q) for (const Ctl n : p.need) { const int r = row(n); if (r < 0) continue; if (!asked(r)) { if (home) { ask(i, 0); snd(mech::K_HATCH); } q = false; } else if (way[r] < 1) go = false; }
      if (q && home && (p.c == CAB_WARDDOOR || p.c == CAB_WARDTOP) && lavdoor > 0) go = false;      // both leaves need the same floor
      const bool moves = q ? was < 1 : was > 0;
      if (moves) {
        for (const Ctl n : p.clear) { const int r = row(n); if (r < 0) continue; if (way[r] > 0) { if (asked(r)) ask(r, 0); go = false; } }
        if (!q) {                                                  // whatever hangs on this part goes home first
          for (int j = 0; j < N; j++) for (const Ctl n : kP[j].need) if (n == p.c && way[j] > 0) { if (asked(j)) ask(j, 0); go = false; }
          for (int k = 0; k < 2; k++) if (p.c == kDoor[k] && out && bay(out) == k) { if (want == out) lvs(l_drw, 0); go = false; }
        }
        for (int k = 0; k < 2; k++) if (p.c == kTrol[k]) { const int b = row(kBrk[k]); if (way[b] < 1) { if (q && home && !asked(b)) { ask(i, 0); snd(mech::K_HATCH); } else if (!q && !asked(b)) { ask(b, 1); rel[k] = true; } go = false; } }
        if (go) {
          way[i] = approach(was, q ? 1 : 0, 1 / p.sec, d);
          for (int k = 0; k < 2; k++) if (p.c == kTrol[k] && way[i] == 0 && rel[k]) { ask(row(kBrk[k]), 0); rel[k] = false; }      // released on the way home only
          if (was == 0 || was == 1) snd(mech::K_HATCH); else if (p.how == LID && (way[i] == 0 || way[i] == 1)) snd(way[i] == 1 ? mech::K_PULL : mech::K_PUSH);
        }
      }
      if (p.c == CAB_LAV_FLIP && was < 1 && way[i] == 1 && lvg(l_latch) > 0.5) lvs(l_latch, 0);     // the slide under the plate opens the latch from outside
    }
    if (way[i] != shown[i]) lvs(l_pos[i], shown[i] = way[i]);
    if (way[i] > 0) for (int g = 0; g < GRP_N; g++) if (p.grp >> g & 1) act[g] = true;
  }
  { const int w = way[row(CAB_LAV_TAP)] > 0.5 && cbp(CB_LAVATORY); if (w != water) lvs(l_water, water = w); }
  { const int b = (DOORS.pos[DR_INT_BAGG] > 0 || DOORS.pos[DR_FWD_BAGG] > 0) && a_bag.get() > 50; if (b != bags) lvs(l_bags, bags = b); if (b) act[ENT] = true; }
  for (int g = 0; g < GRP_N; g++) {
    if (act[g]) hold[g] = 1; else if (hold[g] > 0) hold[g] -= d;   // a second more: nothing flips to and fro
    const int v = hold[g] > 0; if (v != g_is[g]) lvs(l_grp[g], g_is[g] = v);
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(cabin_open) { KEEP(way, drw, lavdoor); }
// ---- end of state slots

}  // namespace cabin
}  // namespace dh8d

DH8D_SYSTEM(cabin_open, ::dh8d::O_GEAR + 3, ::dh8d::cabin::init, ::dh8d::cabin::update)
