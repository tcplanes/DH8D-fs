#include "rec.h"
#include "keep.h"
#include "cb.h"

namespace dh8d {

Wxr WXR;

static int lv_state = -1, lv_tilt = -1, lv_gain = -1, lv_var = -1, lv_rct = -1, lv_tgt = -1, lv_stab = -1, lv_sect = -1;
static bool was_on = false, warm = false, gnd_on = false, stab_l = false;
static double off_t = 100, stab_t[4] = {-9, -9, -9, -9}, tm = 0;
static int lv_gnd = -1;

static void init() {
  lv_state = lv("DH8D_WX_STATE"); lv_tilt = lv("DH8D_WX_TILT_DEG"); lv_gain = lv("DH8D_WX_GAIN_PCT"); lv_var = lv("DH8D_WX_VAR");
  lv_rct = lv("DH8D_WX_RCT_ON"); lv_tgt = lv("DH8D_WX_TGT_ON"); lv_stab = lv("DH8D_WX_STAB_OFF"); lv_sect = lv("DH8D_WX_SECT_ON");
  lv_gnd = lv("DH8D_WX_GND_ON");
  WXR.gain = 1; WXR.tilt = 0;
}

static void update() {
  const bool pwr = eqp(EQ_WXR);
  const int sel = (int)clamp(std::lround(ctl(WX_MODE)), 0, 4);
  const bool on_now = pwr && sel != 0;
  if (on_now && !was_on) WXR.warm_t = warm && off_t < 1 ? 6 : 90;
  was_on = on_now; tm += dt();
  if (on_now) { WXR.warm_t = std::fmax(0, WXR.warm_t - dt()); warm = warm || WXR.warm_t <= 0; if (WXR.warm_t <= 0) off_t = 0; }
  else { off_t += dt(); if (off_t >= 1) warm = false; }
  // four pushes of STAB within 3 s on the ground: the radar may transmit there, until the next take-off or OFF
  { const bool st = on(WX_STAB);
    if (st != stab_l) { stab_l = st; for (int i = 0; i < 3; i++) stab_t[i] = stab_t[i + 1]; stab_t[3] = tm; if (on_now && S.on_ground && tm - stab_t[0] <= 3 && stab_t[0] > 0) gnd_on = true; }
    if (!on_now || !S.on_ground) gnd_on = false; }
  // tablet > Realism: forced standby with the weight on the wheels as on the aircraft, or the radar works on the ground at once (as delivered)
  static int lv_rule = -2; if (lv_rule == -2) lv_rule = lv("DH8D_OPT_GND_STBY");
  const bool fsby = S.on_ground && !gnd_on && lvg(lv_rule) > 0.5;
  WXR.state = !on_now ? 0 : WXR.warm_t > 0 ? 1 : sel == 1 ? 2 : sel == 4 ? 5 : fsby ? 2 : sel == 2 ? 3 : 4;

  {
    static int lv_f = -2; if (lv_f == -2) lv_f = lv("DH8D_FAIL_WXR");
    static double f_off = 0; f_off = on_now ? 0 : f_off + dt();
    const int f = (int)std::lround(lvg(lv_f));
    if (f == 2 && pwr && f_off >= 9.5) lvs(lv_f, 0);
    else if (f > 0 && on_now) WXR.state = 6;
  }

  const int dt_tilt = enc(WX_TILT), dg = enc(WX_GAIN);
  const bool gpush = enc_push(WX_GAIN);
  // the knobs turn between their stops with the radar off as well; the gain counts only when the knob is pulled
  WXR.tilt = clamp(WXR.tilt + 0.25 * dt_tilt, -15, 15);
  WXR.gain = clamp(WXR.gain + 0.05 * dg, 0, 1);
  if (on_now && gpush) WXR.var_gain = !WXR.var_gain;
  // knob angles, clockwise from forward (0..1 = one turn). TILT: 0 deg points left, up over the top, down round the bottom, 15 deg at
  // the right; the range of 5 deg to each side is spread out (scale on the panel: pnl_layout.py art_wxr). GAIN: MIN -135, MAX +135 deg
  { static const double T[5] = {0, 5, 10, 12.5, 15}, A[5] = {0, 78, 120, 147, 180};
    const double t = std::fabs(WXR.tilt); int k = 1; while (k < 4 && t > T[k]) k++;
    const double a = A[k - 1] + (A[k] - A[k - 1]) * (t - T[k - 1]) / (T[k] - T[k - 1]);
    static int lr[2] = {-2, -2}; if (lr[0] == -2) { lr[0] = lv("DH8D_WX_TILT_ROT"); lr[1] = lv("DH8D_WX_GAIN_ROT"); }
    const double r[2] = {(-90 + (WXR.tilt < 0 ? -a : a)) / 360, (-135 + 270 * WXR.gain) / 360};
    for (int i = 0; i < 2; i++) lvs(lr[i], r[i] - std::floor(r[i])); }
  const bool wx = sel == 2, paint = wx || sel == 3;
  WXR.rct = on_now && wx && on(WX_RCT);
  WXR.tgt = on_now && wx && on(WX_TGT);
  WXR.stab_off = on_now && on(WX_STAB);
  WXR.sect = on_now && paint && on(WX_SECT);
  const bool var = on_now && WXR.var_gain && !WXR.rct && !WXR.tgt;
  const double gain = var ? WXR.gain : 1.0;
  { static int st = 0; static bool pw[2] = {true, true}; const bool act = WXR.state != st && (WXR.state == 3 || WXR.state == 4); st = WXR.state;
    for (int s = 0; s < 2; s++) { const bool p = cbp(s ? CB_EFCP2 : CB_EFCP1); if ((act || (pw[s] && !p)) && !S.di.terr[s]) S.di.wx[s] = true; pw[s] = p; } }
  lamp(WX_RCT, WXR.rct ? 1 : 0); lamp(WX_TGT, WXR.tgt ? 1 : 0); lamp(WX_STAB, WXR.stab_off ? 1 : 0); lamp(WX_SECT, WXR.sect ? 1 : 0);
  lvs(lv_state, WXR.state); lvs(lv_tilt, WXR.tilt); lvs(lv_gain, gain * 100); lvs(lv_var, var ? 1 : 0);
  lvs(lv_gnd, gnd_on ? 1 : 0); lvs(lv_rct, WXR.rct ? 1 : 0); lvs(lv_tgt, WXR.tgt ? 1 : 0); lvs(lv_stab, WXR.stab_off ? 1 : 0); lvs(lv_sect, WXR.sect ? 1 : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(wxr) { KEEP(WXR.state, WXR.warm_t, WXR.tilt, WXR.gain, WXR.var_gain, WXR.rct, WXR.tgt, WXR.stab_off, WXR.sect, was_on, warm, gnd_on, stab_l, off_t); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(wxr, ::dh8d::O_LIGHTS + 3, ::dh8d::init, ::dh8d::update)
