// Systems study app, page AUDIO: the third seat (audio panel, jack plate, oxygen mask) works from here because the cockpit has no part for it yet,
// and the audio of the pilots: transmitter, receivers, AUX jack, loudspeakers, masks. Logic: ../radios.cpp, ../air.cpp.
#include <cmath>
#include <cstdio>
#include "efb_study.h"
#include "../cb.h"
#include "../dh8d_radio.h"
#include "../sys.h"

namespace dh8d {
namespace efb {
namespace st {

static bool btn(float x, float y, float w, float h, const char *s, const char *tag, bool on, Col c, float size = 18) {
  ui::rrect(x, y, w, h, 7, on ? c : K.panel2); ui::rframe(x, y, w, h, 7, K.edge, 1.5f);
  T(x + w / 2, y + h / 2 + size * 0.36f, s, size, on ? K.black : K.txt, ui::C, true);
  return ui::hit(x, y, w, h, tag);
}
static void knob(float cx, float cy, const char *lab, const char *var, double v, bool live) {
  const float a = (float)((135 + 270 * v) * 3.14159265 / 180);
  arc(cx, cy, 33, 135, 270, K.edge, 5); if (v > 0.02) arc(cx, cy, 33, 135, (float)(270 * v), live ? K.lime : K.dim, 5);
  ui::circle(cx, cy, 25, K.black); ui::line(cx + 8 * std::cos(a), cy + 8 * std::sin(a), cx + 23 * std::cos(a), cy + 23 * std::sin(a), K.white, 4);
  T(cx, cy + 56, lab, 15, K.txt, ui::C, true);
  char n[40], t[40]; std::snprintf(n, sizeof n, "DH8D_OBS_VOL_%s", var); std::snprintf(t, sizeof t, "obs:vol:%s", var);
  const int w = ui::wheel(cx - 38, cy - 38, 76, 100);
  if (w) lset(n, clamp(std::round((v + 0.1 * w) * 10) / 10, 0, 1));
  else if (ui::hit(cx - 38, cy - 38, 76, 100, t)) lset(n, v > 0.99 ? 0 : v > 0.74 ? 1 : v > 0.49 ? 0.75 : v > 0.24 ? 0.5 : 0.25);   // a tap: a quarter up, after full = off
}

void page_audio() {
  const ObsPanel &o = RV.obs; char tag[40];
  // ---- observer
  box(X0, Y0, X1 - X0, 470, "OBSERVER'S AUDIO PANEL", o.pwr ? K.lime : K.off, o.pwr ? "powered" : "no power: breaker OBS AUDIO");
  static const char *const KN[6] = {"VHF 1", "VHF 2", "HF", "AUX 1", "AUX 2", "INT"};
  T(34, 200, "TRANSMITTER", 15, K.dim);
  for (int i = 0; i < 6; i++) {
    std::snprintf(tag, sizeof tag, "obs:key:%d", i);
    if (btn(34 + i * 122.f, 210, 112, 48, KN[i], tag, o.key == i, o.pwr ? K.lime : K.dim)) lset("DH8D_OBS_KEY", i);
  }
  // INT / RAD: spring loaded, works as long as it is held (tap: 2 s)
  static double tap_t = 0; static int tap_k = 0;
  const bool hi = ui::pressing(790, 210, 120, 48), hr = ui::pressing(920, 210, 120, 48);
  if (btn(790, 210, 120, 48, "INT", "obs:int", o.sw == -1, K.cyan)) { tap_k = -1; tap_t = t_now + 2; }
  if (btn(920, 210, 120, 48, "RAD", "obs:rad", o.sw == 1, K.cyan)) { tap_k = 1; tap_t = t_now + 2; }
  { static bool mine = false; const int k = hi ? -1 : hr ? 1 : t_now < tap_t ? tap_k : 0;   // only our own press is taken back: a hardware button may hold the switch
    if (k) { lset("DH8D_OBS_SW", k); mine = true; } else if (mine) { lset("DH8D_OBS_SW", 0); mine = false; } }
  T(34, 288, "RECEIVERS: tap a knob for a quarter more, or use the wheel", 15, K.dim);
  static const char *const VN[OV_N] = {"VHF 1", "VHF 2", "HF", "AUX 1", "AUX 2", "INT", "VOR 1", "VOR 2", "DME 1", "DME 2", "ADF 1", "ADF 2", "MKR"};
  for (int i = 0; i < 6; i++) knob(90 + i * 122.f, 336, VN[i], kObsVol[i], o.vol[i], o.pwr);
  for (int i = 6; i < OV_N; i++) knob(90 + (i - 6) * 122.f, 452, VN[i], kObsVol[i], o.vol[i], o.pwr);
  if (btn(790, 300, 250, 46, o.mask ? "BOOM / MASK: MASK" : "BOOM / MASK: BOOM", "obs:mask", o.mask, K.amber)) lset("DH8D_OBS_MASK", o.mask ? 0 : 1);
  lamp(790, 356, 120, 34, "RADIO TX", o.tx, K.green, 15); lamp(920, 356, 120, 34, "INTERPHONE", o.int_tx, K.cyan, 15);
  if (btn(34, 536, 200, 48, "All knobs down", "obs:off", false, K.lime)) for (int i = 0; i < OV_N; i++) { std::snprintf(tag, sizeof tag, "DH8D_OBS_VOL_%s", kObsVol[i]); lset(tag, 0); }
  T(254, 567, "AUX 1 is VHF 3 here. HF and AUX 2 have no radio behind them.", 16, K.dim);

  // ---- pilots
  static const char *const MN[] = {"VHF 1", "VHF 2", "VHF 3", "interphone", "PA", "AUX 1", "AUX 2"};
  static const char *const RN[VS_N] = {"VHF1", "VHF2", "VHF3", "VOR1", "VOR2", "ADF1", "ADF2", "MKR", "INT", "PA", "SPKR", "DME1", "DME2", "AUX2"};
  for (int u = 0; u < 2; u++) {
    const float x = X0 + u * 529.f, y = 618, w = 523; const RadioUnit &r = RV.u[u];
    const bool live = S.di.arcdu_pwr[u] && r.mode != 0;
    box(x, y, w, 204, u ? "COPILOT" : "PILOT", live ? K.lime : K.off, live ? r.emer ? "EMER" : "ARCDU on" : "ARCDU off");
    T(x + 18, y + 72, fm("Transmits on %s", !live ? "-" : r.emer ? (u ? "VHF 2" : "VHF 1") : r.mic >= 0 && r.mic < MIC_N ? MN[r.mic] : "-"), 19, live ? K.txt : K.dim);
    char l[120]; int n = 0; l[0] = 0;
    for (int i = 0; i < VS_N && n < 100; i++) if (i != VS_SPKR && RV.vol_on[u][i] && RV.vol[u][i] > 0.02) n += std::snprintf(l + n, sizeof l - n, "%s ", RN[i]);
    T(x + 18, y + 102, fm("Hears %s", !live || !n ? "nothing" : l), 17, K.dim);
    const bool spk = live && RV.vol_on[u][VS_SPKR] && RV.vol[u][VS_SPKR] > 0.02 && cbp(u ? CB_SPKR2 : CB_SPKR1);
    lamp(x + 18, y + 118, 150, 30, spk ? RV.spk_mute ? "SPEAKER -6 dB" : "SPEAKER ON" : "SPEAKER OFF", spk, RV.spk_mute ? K.amber : K.green, 14);
    std::snprintf(tag, sizeof tag, "aud:jack:%d", u + 1);
    if (btn(x + 180, y + 116, 325, 34, RV.aux_jack[u] ? "Headset in the AUX jack" : "Headset in the own jack", tag, RV.aux_jack[u], K.amber, 16)) lset(u ? "DH8D_AUX_JACK2" : "DH8D_AUX_JACK1", RV.aux_jack[u] ? 0 : 1);
    T(x + 18, y + 182, RV.aux_jack[u] ? "Hears the audio channel of the other pilot." : "AUX jack: takes the channel of the other pilot.", 15, K.dim);
  }

  // ---- oxygen masks
  box(X0, 830, X1 - X0, Y1 - 830, "CREW OXYGEN MASKS", lget("DH8D_OXY_PSI") > 1300 ? K.lime : K.amber, fm("cylinder %.0f psi", lget("DH8D_OXY_PSI")));
  static const char *const WN[3] = {"Pilot", "Copilot", "Observer"}, *const MD[3] = {"NORM", "100 %", "EMER"};
  static const char *const MV[3] = {"DH8D_OXY_MASK1", "DH8D_OXY_MASK2", "DH8D_OXY_MASK3"}, *const DV[3] = {"DH8D_OXY_MODE1", "DH8D_OXY_MODE2", "DH8D_OXY_MODE3"},
                    *const LV[3] = {"DH8D_OXY_LINE1", "DH8D_OXY_LINE2", "DH8D_OXY_LINE3"};
  bool any = false, em = false;
  for (int i = 0; i < 3; i++) {
    const float x = 34 + i * 344.f; const bool on = lget(MV[i]) > 0.5; const int md = (int)clamp(std::round(lget(DV[i])), 0, 2); any = any || on; em = em || (on && md == 2);
    ui::circle(x + 10, 896, 9, lget(LV[i]) > 0.5 ? K.green : K.red);
    std::snprintf(tag, sizeof tag, "oxy:mask:%d", i + 1);
    if (btn(x + 28, 878, 290, 36, fm("%s: %s", WN[i], on ? "mask on" : "stowed"), tag, on, K.amber, 17)) lset(MV[i], on ? 0 : 1);
    for (int k = 0; k < 3; k++) {
      std::snprintf(tag, sizeof tag, "oxy:mode:%d:%d", i + 1, k);
      if (btn(x + 28 + k * 98.f, 922, 94, 34, MD[k], tag, md == k, K.lime, 16)) lset(DV[i], k);
    }
  }
  T(34, 988, "Dispatch at 21 C: 1300 psi with two in the cockpit, 1800 psi with three.", 16, K.dim);

  key("Observer transmits", o.tx ? KN[o.key] : o.int_tx ? "interphone" : "no", o.tx ? K.green : K.txt);
  key("Speakers", RV.spk_mute ? "6 dB lower" : "normal", RV.spk_mute ? K.amber : K.txt);
  key("Hand microphone", RV.mic_t > 180 ? "cut off" : RV.mic_t > 0 ? fm("keyed %.0f s", RV.mic_t) : "free", RV.mic_t > 180 ? K.amber : K.txt);
  key("Oxygen", fm("%.0f psi", lget("DH8D_OXY_PSI")), lget("DH8D_OXY_LOW") > 0.5 ? K.amber : K.txt);
  if (!o.pwr) say(2, "The observer's audio panel has no power.");
  if (o.tx) say(1, "The observer talks on %s.", KN[o.key]);
  if (o.sw == 1 && !o.tx && !o.int_tx) say(2, "RAD held, but %s cannot transmit.", KN[o.key]);
  if (RV.mic_t > 180) say(2, "Hand microphone keyed for 3 minutes: its key line is cut until it is let go.");
  if (RV.spk_mute) say(0, "A microphone key is held: the loudspeakers are 6 dB lower.");
  for (int u = 0; u < 2; u++) if (RV.aux_jack[u]) say(0, "%s listens through the AUX jack.", u ? "Copilot" : "Pilot");
  if (em) say(2, "A mask at EMER empties the cylinder quickly.");
  if (any && lget("DH8D_OXY_LINE1") < 0.5) say(3, "Line indicator red: no oxygen pressure at the masks.");
}

}  // namespace st
}  // namespace efb
}  // namespace dh8d
