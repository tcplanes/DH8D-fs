#include <cstdio>
#include "fx.h"
#include "sys.h"

namespace dh8d {
namespace firefx {

enum { O_FLAME, O_SMOKE, O_DARK, O_FLOW, O_RATE, O_GLOW, O_SOOT, O_PIC, O_PUF, N_OUT };
constexpr int POT_GLOW = 40;                              // light potentiometers 40 / 41 engines, 42 APU
constexpr int PICS = 48, PUFS = 24;
constexpr double PIC_S = 24, PUF_S = 12, AIR_ON = 13, AIR_OFF = 9;   
struct Src { double heat = 0, fuel = 1, smoke = 0, dark = 1, soot = 0, flow = 0, ph = 0, left = 1, die = 99, film = 0; bool out = false, air = false; };
static Src s_[3];
static int id_[N_OUT][3], lv_test = -1, seq = 0; static double out_[N_OUT][3], pot_[3], again_t = 0;

static void reset() { for (Src &s : s_) s = Src{}; }
static void init() {
  static const char *const N[N_OUT] = {"FLAME", "SMOKE", "DARK", "FLOW", "RATE", "GLOW", "SOOT", "PIC", "PUF"}; static const char *const E[3] = {"1", "2", "A"};
  for (int k = 0; k < N_OUT; k++) for (int i = 0; i < 3; i++) { char n[24]; std::snprintf(n, sizeof n, "DH8D_FFX_%s_%s", N[k], E[i]); id_[k][i] = lv(n); out_[k][i] = -9; }
  for (double &p : pot_) p = -1;
  lv_test = lv("DH8D_FFX_TEST"); reset(); seq = state_load_seq();
}

static void update() {
  static AV a_tas{"AIRSPEED TRUE", "knots", 0}, a_hw{"AIRCRAFT WIND Z", "knots", 0};
  const double t = std::fmin(dt(), 0.25), T = now();
  if (state_load_seq() != seq) { seq = state_load_seq(); reset(); }
  const int tst = (int)std::lround(lvg(lv_test));
  const bool used = SF.bottle_used[0] || SF.bottle_used[1] || SF.apu_bottle_used; static bool used0 = false; const bool service = used0 && !used; used0 = used;   // bottles filled again = the nacelle was cleaned too
  bool again = false; if ((again_t += t) > 5) { again_t = 0; again = true; }
  for (int i = 0; i < 3; i++) {
    Src &s = s_[i]; const bool apu = i == 2;
    const bool burn = (apu ? FXI.apu_burn : FXI.burn[i]) || tst == i + 1 || (tst == 4 && !apu), agent = apu ? FXI.apu_agent : FXI.agent[i];
    const bool cut = apu ? !S.en.apu_run && S.en.apu_rpm < 40 : SF.fuel_cut[i];
    if (service) s.soot = 0;
    if (!burn && s.heat < 0.001) s.fuel = s.left = 1;
    if (burn) s.left = apu ? 1 : std::fmax(0.35, std::pow(0.65, FXI.shots[i]));         // every bottle leaves it weaker
    s.fuel = burn && cut ? std::fmax(apu ? 0.4 : 0.12, s.fuel - s.fuel * t / 30) : std::fmin(1, s.fuel + t / 20);     // what still reaches the fire
    const double tgt = !burn ? 0 : (apu ? 0.6 : 1.0) * (agent ? 0.05 : s.fuel * s.left);
    s.heat = burn && tgt > s.heat ? std::fmin(tgt, s.heat + t * (0.02 + 0.16 * s.heat)) : lag(s.heat, tgt, agent ? 0.6 : burn ? 8 : 0.7, t);
    if (s.heat < 0.002 && !burn) s.heat = 0;
    const bool out = agent || !burn;                                               // the flames die: what is still hot only smokes, thickest after 1.5 s
    if (out && !s.out && s.heat > 0.05) s.die = 0;
    s.out = out; s.die = std::fmin(99, s.die + t);
    const double puff = s.die < 9 ? s.die / 1.5 * std::exp(1 - s.die / 1.5) : 0;
    // flames come out of the pipe once the fire has taken hold
    const double fl = clamp((s.heat - 0.05) / 0.75, 0, 1), sm = burn || agent ? clamp(0.25 + 0.9 * s.heat, 0, 1) : 0;
    s.smoke = std::fmax(lag(s.smoke, sm, sm > s.smoke ? 1.5 : 12, t), 0.9 * puff); if (s.smoke < 0.01 && sm == 0) s.smoke = 0;
    s.dark = lag(s.dark, burn && !agent ? 0.55 + 0.45 * s.fuel : 0.15, burn ? 3 : 1.5, t);
    if (s.smoke == 0) s.dark = 1;
    s.soot = std::fmin(1, s.soot + s.heat * t / 60);
    // air along the nacelle: airspeed (on the ground the wind on the nose) and the wash of the turning propeller
    const double tas = S.on_ground ? S.gs + std::fmax(0, -a_hw.get()) : a_tas.get();
    const double wash = apu ? 0 : clamp(S.en.np[i] / 1020, 0, 1.1) * (7 + 25 * clamp(S.en.trq[i] / 100, 0, 1));
    s.flow = lag(s.flow, std::fmax(0, tas) * 0.514444 + wash, 0.8, t);
    s.ph += t * (7 + 5 * std::sin(1.7 * T + i));
    const double flick = 0.78 + 0.13 * std::sin(s.ph) + 0.09 * std::sin(2.63 * s.ph + 1.1) + 0.06 * std::sin(6.1 * s.ph);
    const double glow = fl * clamp(flick, 0.4, 1.06);
    // the right engine burns half a loop behind the left one, so that the two never show the same flames; more air = quicker
    s.air = s.flow > (s.air ? AIR_OFF : AIR_ON);
    s.film = std::fmod(s.film + t * (s.air ? 1.15 : 1.0) * (1 + 0.12 * std::sin(0.83 * T + 2 * i)), 1e4 * PICS / PIC_S);
    const int off = i * PICS / 2, base = s.air ? 100 : 0;
    const double pic = fl > 0.02 ? base + ((int)(s.film * PIC_S) + off) % PICS : -1, puf = s.smoke > 0.12 ? base + ((int)(s.film * PUF_S) + off / 2) % PUFS : -1;
    const double v[N_OUT] = {fl, s.smoke, s.dark, s.flow, s.smoke > 0 ? s.smoke * std::fmin(120, 14 + 1.2 * s.flow + 26 * puff) : 0, glow, s.soot, pic, puf};
    const double st[N_OUT] = {0.01, 0.01, 0.02, 0.5, 0.5, 0.03, 0.01, 0.5, 0.5};
    const bool idle = s.smoke == 0 && s.heat == 0;                              // nothing burns: the air alone is not worth a write
    for (int k = 0; k < N_OUT; k++) if ((!idle || k != O_FLOW) && (std::fabs(v[k] - out_[k][i]) >= st[k] || (v[k] != out_[k][i] && (v[k] == 0 || v[k] == 1)))) lvs(id_[k][i], out_[k][i] = v[k]);
    const double pot = std::floor(clamp(glow, 0, 1) * 20 + 0.5) * 5;
    if (pot != pot_[i] || (again && pot > 0)) { kev2("LIGHT_POTENTIOMETER_SET", pot, POT_GLOW + i); pot_[i] = pot; }
  }
}
}  // namespace firefx
}  // namespace dh8d

DH8D_SYSTEM(firefx, ::dh8d::O_LIGHTS + 5, ::dh8d::firefx::init, ::dh8d::firefx::update)
