#include "dh8d.h"
#include "keep.h"
#include "efb/efb.h"
#include "sound_mech.gen.h"

namespace dh8d {
namespace mech { void click_at(int zone, int kind); }
namespace fddoor {

static const double kRate = 0.5375, kLatch = 0.14;       // per second; share of the way that is the knob alone
static int id_cmd = -1, id_pos = -1, id_pax = -1;
static double pos = 0, t_run = 0, t_pax = 9;

static void init() { id_cmd = lv("DH8D_FD_DOOR"); id_pos = lv("DH8D_FD_DOOR_POS"); id_pax = lv("DH8D_CAB_PAX"); pos = 0; t_run = 0; t_pax = 9; }

static void update() {
  const double want = lvg(id_cmd) > 0.5 ? 1 : 0, was = pos;
  if (t_run < 2.0) { t_run += dt(); pos = want; }        // the panel state is being loaded: no movement, no sound
  else {
    pos = want > 0.5 ? std::fmin(1, pos + kRate * dt()) : std::fmax(0, pos - kRate * dt());
    if ((was <= kLatch && pos > kLatch) || (was >= kLatch && pos < kLatch)) mech::click_at(mech::Z_P, mech::K_HATCH);
    if (was < 1 && pos >= 1) mech::click_at(mech::Z_P, mech::K_PUSH);
  }
  if (pos != was || t_run < 2.0) lvs(id_pos, pos);
  if ((t_pax += dt()) > 0.5) { t_pax = 0; efb::LbLive l; efb::lb_live(l); lvs(id_pax, l.pax); }
}

// ---- state slots (keep.h)
DH8D_KEEP(fd_door) { k.lvar("wanted", id_cmd); KEEP(pos); }
// ---- end of state slots

}  // namespace fddoor
}  // namespace dh8d

DH8D_SYSTEM(fd_door, ::dh8d::O_GEAR + 2, ::dh8d::fddoor::init, ::dh8d::fddoor::update)
