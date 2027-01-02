#include "avx.h"

namespace dh8 {
namespace avx {
namespace fms_logic {

static D d_fmsu_power_force;
static const SimRef s_avionics{"sim/cockpit2/switches/avionics_power_on", -1};
static const SimRef s_gps_power{"sim/cockpit2/radios/actuators/gps_power", -1};
static const SimRef s_gps2_power{"sim/cockpit2/radios/actuators/gps2_power", -1};
static const SimRef s_knob{"sim/cockpit2/switches/instrument_brightness_ratio", 16};
static const SimRef s_override{"sim/operation/override/override_gps", -1};

static void set_if_changed(D id, double v) { if (get(id) != v) set(id, v); }
static void sim_if_changed(const SimRef &r, double v) { if (r.get() != v) r.set(v); }

static void init() { d_fmsu_power_force = (D)dyn("custom/FMSPWR/fmsu_power", 'i'); }

static void update() {
  if (get(D_b2_wxrb_on) == 1) set_if_changed(D_lights_mid_left_panel_int_set, get(D_lights_ovhd_panel_int_set));
  bool avionics = s_avionics.get() == 1;
  bool fms_sw = get(D_switchers_ovhd_fmsu_on) == 1;
  bool fms1_power = fms_sw && get(D_elec_bus36_volt_pts250_2) > 30 && get(D_elec_bus115_1_volt) > 100;
  set_if_changed(D_fms1_on, fms1_power ? 1 : 0);
  set_if_changed(D_fms2_on, fms1_power ? 1 : 0);
  sim_if_changed(s_gps_power, (get(D_fms1_on) > 0 || get(D_fms2_on) > 0) ? 1 : 0);
  if (get(D_switchers_ovhd_fmsu_on) == 1 && avionics) {
    double knob = s_knob.get();
    if (knob < 0) knob = 0; else if (knob > 1) knob = 1;
    set_if_changed(D_lights_fms_lit, knob);
  } else set_if_changed(D_lights_fms_lit, 0);
  sim_if_changed(s_gps2_power, avionics ? 1 : 0);
  if (get(D_b2_wxrb_on) == 1) sim_if_changed(s_override, 0);
  if (get(D_b2_wxrb_on) == 0 && get(D_anim_show_fms) == 1) set_if_changed(D_anim_fmsu_hide_v2only, 1);
  else set_if_changed(D_anim_fmsu_hide_v2only, 0);
  if (get(D_anim_fmsu_hide_v2only) == 0) set_if_changed(d_fmsu_power_force, 1);
}

}  // namespace fms_logic
}  // namespace avx
}  // namespace dh8

DH8_SYSTEM(fms_logic, ::dh8::avx::ORD_FMS_LOGIC, ::dh8::avx::fms_logic::init, ::dh8::avx::fms_logic::update)
