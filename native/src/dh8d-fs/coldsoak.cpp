// Cold soak. An aircraft that stood dark for more than 3 h below -15 C: PFD, MFD, ED, both radio units, the standby VHF panel and the FMS need a
// warm-up with power on before they work (the standby instrument does not). An APU that was off for more than 1 h below -35 C has to be preheated.
// A flight that begins cold and dark counts as a night outside. The ground heater of the tablet (Ground Services) warms all of it.
// Our own values: length of the warm-up (60 s at -15 C, 7 s more for each degree below, 300 s at most), twice as fast with a warm flight deck,
// share of each unit, 180 s of ground heater, the APU then hangs at 30 % and gives up.
// L:DH8D_DU_WARM = s left of the unit that needs longest, L:DH8D_APU_COLD 0 / 1, L:DH8D_PREHEAT = s of heater left.
#include "coldsoak.h"
#include "keep.h"
#include "cb.h"
#include "sys.h"
#include "../core/core_int.h"
#include <cmath>

namespace dh8d {

ColdSoak CSK;
static const double K_U[CU_N] = {1, 1, 1, 1, 1, 0.8, 0.8, 0.6, 1.2, 1.2}, HEAT_T = 180;

static double abs_time() {                   // simulator clock, s: a changed time of day is time on the stand
  static int id = -2, us = 0; if (id == -2) { id = dh8::plat::evar_id("ABSOLUTE TIME"); us = dh8::plat::unit_id("seconds"); }
  return id >= 0 ? dh8::plat::evar_get(id, us) : 0;
}
void cold_clear() { const double h = CSK.heat; CSK = ColdSoak{}; CSK.heat = h; }
void cold_heat(bool on) { CSK.heat = on ? HEAT_T : 0; }

static bool pend = false;                    // the kind of start is not known yet
void cold_update() {
  static int l_w = -2, l_a = -2, l_h = -2, l_sp = -2, seq = -1; static double t0 = -100, clk = 0;
  if (l_w == -2) { l_w = lv("DH8D_DU_WARM"); l_a = lv("DH8D_APU_COLD"); l_h = lv("DH8D_PREHEAT"); l_sp = lv("DH8D_SPAWN"); }
  const double t = dt(), c = abs_time(); double skip = c - clk; clk = c;
  if (seq != state_load_seq()) { seq = state_load_seq(); CSK = ColdSoak{}; t0 = now(); pend = true; skip = 0; }
  if (skip < 60 || skip > 7 * 86400.0) skip = 0;
  const bool dark = !S.el.dc_any();
  if (pend && now() - t0 > 4) {              // the simulator gives the weather and the kind of start some seconds after loading
    const int sp = (int)std::lround(lvg(l_sp));
    if (sp || now() - t0 > 20) pend = false;
    if (sp == 1 && S.on_ground && dark) { if (S.oat < -15) CSK.h_du = 12; if (S.oat < -35) CSK.h_apu = 12; }
  }
  const double h = (t + skip) / 3600;
  if (!S.on_ground) CSK.heat = 0;
  if (dark && S.on_ground && S.oat < -15 && CSK.heat <= 0) CSK.h_du += h; else CSK.h_du = 0;
  if (dark && CSK.h_du > 3) { const double need = clamp(60 + 7 * (-15 - S.oat), 60, 300); for (int u = 0; u < CU_N; u++) CSK.left[u] = std::fmax(CSK.left[u], need * K_U[u]); }
  if (SA.state >= 3 && SA.state != 6) { if (SA.state == 4) { CSK.h_apu = 0; CSK.apu = false; } }
  else CSK.h_apu = S.oat < -35 ? CSK.h_apu + h : std::fmax(0, CSK.h_apu - h);
  if (CSK.h_apu > 1) CSK.apu = true; else if (CSK.h_apu <= 0) CSK.apu = false;
  if (CSK.heat > 0 && (CSK.heat -= t + skip) <= 0) { cold_clear(); CSK.heat = 0; }
  // a unit warms up while it has power
  const Disp &d = S.di; const bool pw[CU_N] = {d.pfd_pwr[0], d.pfd_pwr[1], d.mfd_pwr[0], d.mfd_pwr[1], d.ed_pwr, d.arcdu_pwr[0], d.arcdu_pwr[1], cbp(CB_VHF_STBY), d.cdu_pwr[0], d.cdu_pwr[1]};
  const double r = S.ai.fd_t > 5 ? 2 : 1;
  for (int u = 0; u < CU_N; u++) if (pw[u] && CSK.left[u] > 0) CSK.left[u] = std::fmax(0, CSK.left[u] - t * r);
  lvs(l_w, cold_left()); lvs(l_a, CSK.apu ? 1 : 0); lvs(l_h, CSK.heat);
}
double cold_left() { double m = 0; for (int u = 0; u < CU_N; u++) m = std::fmax(m, CSK.left[u]); return m; }

// ---- state slots (keep.h)
DH8D_KEEP(coldsoak) { KEEP(CSK.h_du, CSK.h_apu, CSK.left, CSK.heat, CSK.apu); if (!k.save) pend = false; }
// ---- end of state slots

}  // namespace dh8d
