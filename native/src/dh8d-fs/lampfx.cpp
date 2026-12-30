// dh8d-fs landing and taxi lamps: LED or halogen bulb (tablet > Customisation: L:DH8D_OPT_LDG_HAL / L:DH8D_OPT_TAXI_HAL).
//  LED: light potentiometers 53..57, written by lights.cpp, on and off at once.
//  Halogen: potentiometers 45..49 (approach L / R, flare L / R, taxi), lamps of their own in systems.cfg with a warm white light. The bulb is a
//  tungsten wire: it is heated by the bus voltage against its own radiation, so it comes up in some tenths of a second, fades out orange when
//  switched off, and is dimmer on a low bus. The light falls much faster than the temperature.
//  Outputs per lamp (n = APPR_L, APPR_R, FLARE_L, FLARE_R, TAXI): L:DH8D_HAL_<n> = light 0..1 (lens of the model), L:DH8D_HAL_T_<n> = wire
//  temperature / temperature at full voltage.
#include <cstdio>
#include "fx.h"
#include "sys.h"

namespace dh8d {

constexpr int N_HAL = 5, HAL_POT = 45;
constexpr double HAL_T0 = 3050, HAL_TAU = 0.42;          // wire temperature (K) at 28 V; heat content / radiation at that temperature (s)
static bool h_cmd[N_HAL], h_opt[2];
static double h_th[N_HAL], h_pot[N_HAL], h_lv[2][N_HAL], h_again = 0;
static int lv_opt[2] = {-1, -1}, lv_l[N_HAL], lv_t[N_HAL], h_seq = 0;

static double hal_light(double th) { return th < 0.35 ? 0 : std::exp(14388 / (0.56 * HAL_T0) * (1 - 1 / th)); }   // light seen by the eye, 1 at full temperature

bool hal_lamp(int k, bool on) {
  if (k < 0 || k >= N_HAL) return false;
  const bool h = h_opt[k == 4];
  h_cmd[k] = on && h;
  return h;
}

bool hal_hot(int taxi) {
  if (taxi) return h_lv[0][4] > 0.004;
  for (int i = 0; i < 4; i++) if (h_lv[0][i] > 0.004) return true;
  return false;
}

namespace lampfx {
static void init() {
  static const char *const N[N_HAL] = {"APPR_L", "APPR_R", "FLARE_L", "FLARE_R", "TAXI"};
  lv_opt[0] = lv("DH8D_OPT_LDG_HAL"); lv_opt[1] = lv("DH8D_OPT_TAXI_HAL");
  for (int i = 0; i < N_HAL; i++) {
    char n[24]; std::snprintf(n, sizeof n, "DH8D_HAL_%s", N[i]); lv_l[i] = lv(n);
    std::snprintf(n, sizeof n, "DH8D_HAL_T_%s", N[i]); lv_t[i] = lv(n);
    h_cmd[i] = false; h_th[i] = 0; h_pot[i] = h_lv[0][i] = h_lv[1][i] = -1;
  }
}
static void update() {
  const double t = std::fmin(dt(), 0.5);
  for (int i = 0; i < 2; i++) h_opt[i] = lvg(lv_opt[i]) > 0.5;
  bool again = false;                                    // sent again now and then: a state load of the simulator puts its own values back
  if ((h_again += t) > 5 || state_load_seq() != h_seq) { h_again = 0; h_seq = state_load_seq(); again = true; }
  const double bus[N_HAL] = {S.el.v_l_sec, S.el.v_r_main, S.el.v_l_main, S.el.v_r_sec, S.el.v_l_main};
  for (int i = 0; i < N_HAL; i++) {
    const double u = h_cmd[i] ? clamp((bus[i] > 18 ? bus[i] : 28) / 28, 0.6, 1.05) : 0;
    double &th = h_th[i];
    for (int s = 0, n = 1 + (int)(t / 0.02); s < n; s++) {      // tungsten: resistance ~ T^1.2, radiation ~ T^4
      const double r = std::pow(std::fmax(th, 0.1), 1.2);
      th = clamp(th + (u * u / r - th * th * th * th) / HAL_TAU * t / n, 0, 1.1);
    }
    if (u == 0 && th < 0.36) th = 0;
    const double l = std::fmin(1.0, hal_light(th)), pot = std::floor(l * 100 + 0.5);
    if (pot != h_pot[i] || again) { kev2("LIGHT_POTENTIOMETER_SET", pot, HAL_POT + i); h_pot[i] = pot; }
    const double v[2] = {l < 0.002 ? 0 : l, th}; const int id[2] = {lv_l[i], lv_t[i]};
    for (int k = 0; k < 2; k++) if (std::fabs(v[k] - h_lv[k][i]) > 0.004 || (v[k] != h_lv[k][i] && v[k] == 0)) lvs(id[k], h_lv[k][i] = v[k]);
  }
}
}  // namespace lampfx
}  // namespace dh8d

DH8D_SYSTEM(lampfx, ::dh8d::O_LIGHTS + 4, ::dh8d::lampfx::init, ::dh8d::lampfx::update)
