// dh8d-fs passenger cabin: tray tables, life vests under the seats, arm rests and window blinds (cabin_banks.gen.h: which part belongs to which group).
//  Parts are grouped: one double seat (6 parts) or up to three windows. A group has one clip and one number, L:DH8D_CABQ_<n> = frame of the clip; every combination of open parts has a stretch of
//  its own in which one part travels. So a group costs one line per frame in the model and nothing here while it stands still.
//  L:DH8D_CAB_SEATEV  click: number of the click box + 1; + 1000 one step down (blind), + 2000 one step up. Goes back to 0 at once.
//  L:DH8D_CABG_S<z>   seat zone z: 0 everything shut, drawn as part of the seats; 1 seat parts drawn one by one, 2 blinds, 3 both.
//  L:DH8D_CAB_SEATS   0 = none of this: all home, no click boxes (1 after loading). The same without a cabin (L:DH8D_CAB_ENABLE 0).
#include "sys.h"
#include "keep.h"
#include "rec.h"
#include "dh8d.h"
#include "sound_mech.gen.h"
#include "cabin_banks.gen.h"
#include <cmath>
#include <cstdio>

namespace dh8d {
namespace mech { void click_at(int zone, int kind); }
namespace seats {
using namespace cabin_banks;
static const double kSec[SEAT_PARTS] = {1.4, 1.4, 1.5, 1.5, 0.8, 0.8}, kBlind = 1.2;      // s for the whole way
struct State {
  double at[SEAT_PARTS];                     // seat parts 0 .. 1, blinds 0 up .. BLIND_LEVELS - 1 down
  signed char want[SEAT_PARTS], dir[SEAT_PARTS];
  int mv, last; bool busy; double frame;     // part under way (-1 none), part whose stretch is shown
};
static State st[BANKS];
static int l_ev, l_on, l_en, l_frame[BANKS], l_zone[ZONES], z_is[ZONES]; static double hold[ZONES][2], t_up = 0; static bool off = false;

static bool blind(int b) { return b >= SEAT_BANKS; }
static int parts(int b) { return blind(b) ? BLIND_PARTS : SEAT_PARTS; }
static void snd(int kind) { if (t_up > 2) mech::click_at(mech::Z_P, kind); }
static int stretch(int b) {
  const State &s = st[b]; const int p = s.mv >= 0 ? s.mv : s.last; int o = 0;
  if (!blind(b)) {
    for (int i = 0, k = 0; i < SEAT_PARTS; i++) if (i != p) { if (s.at[i] > 0.5) o |= 1 << k; k++; }
    return (1 + p * (1 << (SEAT_PARTS - 1)) + o) * SEG;
  }
  int k = 1, l = (int)s.at[p]; if (l > BLIND_LEVELS - 2) l = BLIND_LEVELS - 2;
  for (int i = 0; i < BLIND_PARTS; i++) if (i != p) { o += (int)std::lround(s.at[i]) * k; k *= BLIND_LEVELS; }
  return (1 + (p * (BLIND_LEVELS - 1) + l) * k + o) * SEG;
}
static double shown(int b) {                 // frame of the clip
  const State &s = st[b]; const int p = s.mv >= 0 ? s.mv : s.last;
  if (!blind(b)) return stretch(b) + (s.at[p] > 0 || s.mv >= 0 ? 1 + s.at[p] * (RUN - 1) : 0);
  int l = (int)s.at[p]; if (l > BLIND_LEVELS - 2) l = BLIND_LEVELS - 2;
  return stretch(b) + 1 + (s.at[p] - l) * (RUN - 1);
}
static void home() {
  for (int b = 0; b < BANKS; b++) { State &s = st[b]; for (int i = 0; i < SEAT_PARTS; i++) s.at[i] = s.want[i] = 0, s.dir[i] = -1; s.mv = -1; s.last = 0; s.busy = false; }
  for (auto &h : hold) h[0] = h[1] = 0;
}
static void put(int b, double f) { if (st[b].frame != f) lvs(l_frame[b], st[b].frame = f); }

static void init() {
  char n[24]; l_ev = lv("DH8D_CAB_SEATEV"); l_on = lv("DH8D_CAB_SEATS"); l_en = lv("DH8D_CAB_ENABLE"); lvs(l_on, 1); lvs(l_ev, 0);
  for (int b = 0; b < BANKS; b++) { std::snprintf(n, sizeof n, "DH8D_CABQ_%d", b + 1); l_frame[b] = lv(n); st[b].frame = -1; }
  for (int z = 0; z < ZONES; z++) { std::snprintf(n, sizeof n, "DH8D_CABG_S%d", z + 1); l_zone[z] = lv(n); z_is[z] = -1; }
  home(); t_up = 0; off = false;
}

static void click(int ev) {
  const int step = ev / 1000, id = ev % 1000 - 1; if (id < 0 || id >= CLICKS) return;
  const int b = kClick[id].bank, p = kClick[id].part; State &s = st[b];
  if (!blind(b)) { if (!step) s.want[p] = !s.want[p]; }
  else if (step) { const int to = (int)std::lround(s.want[p]) + (step == 1 ? 1 : -1); if (to >= 0 && to < BLIND_LEVELS) { s.want[p] = (signed char)to; s.dir[p] = step == 1 ? 1 : -1; } }
  else if (s.at[p] != s.want[p]) s.want[p] = (signed char)(s.dir[p] > 0 ? std::ceil(s.at[p]) : std::floor(s.at[p]));      // a hand on a moving blind: it stops at the next catch
  else { s.dir[p] = s.at[p] <= 0 ? 1 : s.at[p] >= BLIND_LEVELS - 1 ? -1 : (signed char)-s.dir[p]; s.want[p] = (signed char)(s.dir[p] > 0 ? BLIND_LEVELS - 1 : 0); }
  s.busy = true;
}

static void update() {
  const double d = dt(); t_up += d;
  const int ev = (int)std::lround(lvg(l_ev)); if (ev) lvs(l_ev, 0);
  const bool now_off = lvg(l_on) < 0.5 || lvg(l_en) < 0.5;
  if (now_off != off) { off = now_off; home(); for (int b = 0; b < BANKS; b++) put(b, off ? (blind(b) ? BLIND_LEN : SEAT_LEN) - RUN : 0); }
  if (off) { for (int z = 0; z < ZONES; z++) if (z_is[z]) lvs(l_zone[z], z_is[z] = 0); return; }
  if (ev) click(ev);
  bool act[ZONES][2] = {};
  for (int b = 0; b < BANKS; b++) {
    State &s = st[b]; const bool bl = blind(b);
    if (s.busy) {
      if (s.mv < 0) for (int i = 0; i < parts(b); i++) if (s.at[i] != s.want[i]) { s.mv = s.last = i; if (!bl || s.at[i] == 0 || s.at[i] == BLIND_LEVELS - 1) snd(mech::K_HATCH); break; }
      if (s.mv < 0) s.busy = false;
      else {
        const int i = s.mv; s.at[i] = approach(s.at[i], s.want[i], bl ? (BLIND_LEVELS - 1) / kBlind : 1 / kSec[i], d);
        if (s.at[i] == s.want[i]) { s.mv = -1; snd(s.at[i] > 0 ? mech::K_PULL : mech::K_PUSH); }
      }
    }
    if (s.busy) act[kZone[b]][bl] = true; else for (int i = 0; i < parts(b); i++) if (s.at[i] > 0) act[kZone[b]][bl] = true;
  }
  for (int z = 0; z < ZONES; z++) {
    int v = 0; for (int k = 0; k < 2; k++) { if (act[z][k]) hold[z][k] = 1; else if (hold[z][k] > 0) hold[z][k] -= d; if (hold[z][k] > 0) v |= 1 << k; }      // a second more: nothing flips to and fro
    if (v != z_is[z]) lvs(l_zone[z], z_is[z] = v);
  }
  for (int b = 0; b < BANKS; b++) put(b, z_is[kZone[b]] >> (blind(b) ? 1 : 0) & 1 ? shown(b) : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(cabin_seats) {
  for (int b = 0; b < BANKS; b++) {
    State &s = st[b]; char n[12]; std::snprintf(n, sizeof n, "bank%d", b + 1);
    double v[3 * SEAT_PARTS + 3];
    for (int i = 0; i < SEAT_PARTS; i++) { v[i] = s.at[i]; v[SEAT_PARTS + i] = s.want[i]; v[2 * SEAT_PARTS + i] = s.dir[i]; }
    v[3 * SEAT_PARTS] = s.mv; v[3 * SEAT_PARTS + 1] = s.last; v[3 * SEAT_PARTS + 2] = s.busy ? 1 : 0;
    if (!k.num(n, v, 3 * SEAT_PARTS + 3) || k.save) continue;
    for (int i = 0; i < SEAT_PARTS; i++) { s.at[i] = v[i]; s.want[i] = (signed char)v[SEAT_PARTS + i]; s.dir[i] = (signed char)v[2 * SEAT_PARTS + i]; }
    s.mv = (int)v[3 * SEAT_PARTS]; s.last = (int)v[3 * SEAT_PARTS + 1]; s.busy = v[3 * SEAT_PARTS + 2] > 0.5; s.frame = -1;
  }
}
// ---- end of state slots

}  // namespace seats
}  // namespace dh8d

DH8D_SYSTEM(cabin_seats, ::dh8d::O_GEAR + 3, ::dh8d::seats::init, ::dh8d::seats::update)
