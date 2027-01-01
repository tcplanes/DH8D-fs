// Loudspeakers in the cabin ceiling: boarding music, chosen on the tablet. It starts by itself when the
// passengers board. Also the colour of the accent light, one for each livery.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include "dh8d.h"
#include "keep.h"
#include "sys.h"
#include "cb.h"
#include "cabin.h"
#include "covers.h"
#include "snddbg.h"
#include "sound_cab.gen.h"
#include "efb/efb.h"

namespace dh8d {
namespace cabaud {
using namespace sndgen;
static int l_mus[kCabMusN], l_pa = -1, l_cpa = -1, l_door = -1;
static int want = -1, order = 0;                              // piece that shall play, next one of "all in turn"
static bool held = false, board = false;                      // held: BOARDING MUSIC stands at ON; board: passengers are boarding
static double lev[kCabMusN], t_piece = 0, tail = -1, duck = 1, ear = 0;

int pieces() { return kCabMusN; }
const char *piece(int k) { return k >= 0 && k < kCabMusN ? kCabMus[k].name : ""; }
void play(int k) {
  if (k > 0 && k <= kCabMusN) want = k - 1; else { want = order % kCabMusN; order = want + 1; }
  t_piece = 0; tail = -1;
}
void stop() { want = -1; tail = -1; }
int playing() { return want; }
int mode() { return held ? MUS_ON : efb::SET.cab_mus_auto ? MUS_AUTO : MUS_OFF; }
void mode_set(int m) {                                        // ON is not kept for the next flight: then AUTO or OFF again, whichever was chosen last
  held = m == MUS_ON; if (!held) efb::SET.cab_mus_auto = m == MUS_AUTO;
  efb::save_settings();
}
// The battery bus keeps the amplifier alive with the emergency lights on: for announcements only, the player itself needs the normal supply
bool powered() { return cbp(CB_PA_AMP) && pa_amp(); }

// ---- accent light -----------------------------------------------------------------------------------------------------------------
// SET.cab_accent: "livery:colour," the newest first. Colour: 0 from the livery, 1 white, 2 warm white, 10..45 hue in steps of 10 degrees
static std::string key() { std::string k = covers::livery_key(); if (k.size() > 28) k.resize(28); return k; }
int accent_choice() {
  const std::string all = std::string(",") + efb::SET.cab_accent, k = "," + key() + ":"; const size_t i = all.find(k);
  return i == std::string::npos ? 0 : std::atoi(all.c_str() + i + k.size());
}
void accent_choose(int v) {
  std::string all = std::string(",") + efb::SET.cab_accent; const std::string k = "," + key() + ":"; const size_t i = all.find(k);
  if (i != std::string::npos) { const size_t e = all.find(',', i + 1); all.erase(i, (e == std::string::npos ? all.size() : e) - i); }
  std::string s = v ? key() + ":" + std::to_string(v) + all : all.empty() ? "" : all.substr(1);
  while (s.size() >= sizeof efb::SET.cab_accent) { const size_t e = s.rfind(',', s.size() - 2); s.resize(e == std::string::npos ? 0 : e); }
  std::snprintf(efb::SET.cab_accent, sizeof efb::SET.cab_accent, "%s", s.c_str());
}
static int of_livery() { const int b = covers::builtin(); return b == 7 ? 25 : b == 8 ? 30 : b == 9 ? 13 : 36; }   // green, sky blue, amber; other liveries violet blue
void accent_rgb(int v, double c[3]) {
  if (v <= 0) v = of_livery();
  if (v < 10) { c[0] = 1; c[1] = v == 2 ? 0.62 : 0.92; c[2] = v == 2 ? 0.30 : 0.88; return; }
  const double h = (v - 10) / 6.0;
  for (int i = 0; i < 3; i++) { const double x = std::fabs(std::fmod(h + (i == 0 ? 0 : i == 1 ? 4 : 2), 6.0) - 3) - 1; c[i] = std::pow(clamp(x, 0, 1), 1.8); }   // the diodes' own light: linear
}
void accent(double c[3]) { accent_rgb(accent_choice(), c); for (int i = 0; i < 3; i++) c[i] *= efb::SET.cab_acc_lvl; }

// ---- sound ------------------------------------------------------------------------------------------------------------------------
static void init() {
  for (int i = 0; i < kCabMusN; i++) { char n[32]; std::snprintf(n, sizeof n, "DH8DSND_CAB_MUS%d", i + 1); l_mus[i] = lv(n); lvs(l_mus[i], 0); lev[i] = 0; }
  l_pa = lv("DH8D_PA_ACTIVE"); l_cpa = lv("DH8D_CAB_PA"); l_door = lv("DH8D_FD_DOOR");
  stop(); held = board = false;
}
static void update() {
  const double d = dt(); if (d <= 0) return;
  auto go = [&](double &v, double to, double rate) { v = to > v ? std::fmin(to, v + rate * d) : std::fmax(to, v - rate * d); };
  // boarding: from the call of the ground services, or the tablet's own, until 20 s after the last passenger
  const int g = efb::gsx_state(0); const bool b = g == 4 || g == 5 || efb::lb_boarding() == 1;
  const int m = mode();
  if (m == MUS_OFF) { if (want >= 0) stop(); }
  else if (m == MUS_ON || b) { tail = -1; if (want < 0) { play(efb::SET.cab_mus); dh8::log("dh8d: boarding music"); } }
  else if (want >= 0) { if (board && tail < 0) tail = 20; if ((tail -= d) <= 0) stop(); }                    // back from ON without passengers: at once
  board = b;
  const bool amp = powered(), live = lvg(l_pa) > 0.5 || lvg(l_cpa) > 0.5;                                       // somebody speaks
  // where the ear is: under the loudspeakers, or on the flight deck behind the door
  go(ear, CA.view ? 1 : 0.06 + 0.22 * clamp(lvg(l_door), 0, 1), 3);
  go(duck, live ? 0.14 : 1, live ? 2.5 : 0.6);
  bool quiet = true; for (int i = 0; i < kCabMusN; i++) if (i != want && lev[i] > 0) quiet = false;            // one piece fades out before the next begins
  for (int i = 0; i < kCabMusN; i++) {
    go(lev[i], i == want && quiet && amp ? 1 : 0, i == want ? 0.5 : 0.35);
    lvs(l_mus[i], sdbg::loopv(l_mus[i], lev[i] * duck * ear * efb::SET.cab_mus_vol));
  }
  if (want >= 0 && quiet && amp) { t_piece += d; if (!efb::SET.cab_mus && t_piece > 2 * kCabMus[want].sec) { const double tl = tail; play(0); tail = tl; } }
}

// ---- state slots (keep.h)
DH8D_KEEP(cab_audio) { KEEP(want, order, held, board); }
// ---- end of state slots

}  // namespace cabaud
}  // namespace dh8d

DH8D_SYSTEM(cab_audio, ::dh8d::O_CWP + 4, ::dh8d::cabaud::init, ::dh8d::cabaud::update)
