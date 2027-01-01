// dh8d-fs side boxes and side walls of the flight deck: annunciator GRD CREW beside the steering tiller, map tables beside the seats.
//  GRD CREW FWD (amber)  a ground crew member is on the interphone at the external DC connection: DC ground power unit connected, or tug with its driver at the nose
//  GRD CREW AFT (amber)  on the interphone at the refuel / defuel panel.  Lamps with power, dimming and lights test: cwp.cpp
//  L:DH8D_MAPHOLD_L / _R          0 closed, 1 open (click on the table, saved with the panel)
//  L:DH8D_MAPHOLD_L_POS / _R_POS  0 .. 100, in step with the model: 80 frames per second, the first 14 = the turn latch, then the table
//  sounds                       latch when it lets go or catches, stop when the table is level: existing panel sounds of the side concerned
#include "dh8d.h"
#include "keep.h"
#include "refuel.h"
#include "sound_mech.gen.h"
#include <cmath>

namespace dh8d {
namespace mech { void click_at(int zone, int kind); }
namespace sidebox {

static const double kRate = 80.0, kLatch = 14.0;         // frames per second; frames of the latch alone
static int id_cmd[2] = {-1, -1}, id_pos[2] = {-1, -1}, id_gpu = -1, id_tug = -1, id_fuel = -1;
static double pos[2] = {0, 0}, t_run = 0;

static void init() {
  id_cmd[0] = lv("DH8D_MAPHOLD_L"); id_cmd[1] = lv("DH8D_MAPHOLD_R"); id_pos[0] = lv("DH8D_MAPHOLD_L_POS"); id_pos[1] = lv("DH8D_MAPHOLD_R_POS");
  id_gpu = lv("DH8D_GPU_DC"); id_tug = lv("DH8D_TUG_STATE"); id_fuel = lv("DH8D_FUELING_PANEL");
  pos[0] = pos[1] = t_run = 0;
}

static void update() {
  const bool gnd = S.hy.wow;
  lamp(GRD_CREW_FWD, gnd && (lvg(id_gpu) > 0.5 || lvg(id_tug) > 0.5) ? 1 : 0);
  lamp(GRD_CREW_AFT, gnd && (lvg(id_fuel) > 0.5 || RFL.door) ? 1 : 0);
  const bool settle = t_run < 2.0;                       // the panel state is being loaded: no movement, no sound
  if (settle) t_run += dt();
  for (int i = 0; i < 2; i++) {
    const double want = lvg(id_cmd[i]) > 0.5 ? 100 : 0, was = pos[i];
    double &p = pos[i];
    if (settle) p = want;
    else {
      p = want > 50 ? std::fmin(100, p + kRate * dt()) : std::fmax(0, p - kRate * dt());
      const int z = i ? mech::Z_RC : mech::Z_LC;
      if ((was <= kLatch && p > kLatch) || (was >= kLatch && p < kLatch)) mech::click_at(z, mech::K_HATCH);
      if (was < 100 && p >= 100) mech::click_at(z, mech::K_HATCH);
    }
    if (p != was || settle) lvs(id_pos[i], p);
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(sidebox) { k.lvar("left", id_cmd[0]); k.lvar("right", id_cmd[1]); KEEP(pos); }
// ---- end of state slots

}  // namespace sidebox
}  // namespace dh8d

DH8D_SYSTEM(sidebox, ::dh8d::O_GEAR + 3, ::dh8d::sidebox::init, ::dh8d::sidebox::update)
