// dh8d-fs radios: MSFS radio I/O behind the ARCDUs (arcdu.cpp) and the standby COM panel.
//  - COM: VHF1 / VHF2 / VHF3 = MSFS COM1 / COM2 / COM3 in 8.33 spacing; the frequencies are 8.33 CHANNEL NAMES (what ATC
//    networks use) stepped with the shared core's radio_msfs::com_step (core radio_msfs.cpp switches MSFS to 8.33).
//  - NAV: VOR/ILS 1 / 2 = MSFS NAV1 / NAV2 (108.00 .. 117.95, 50 kHz). With DME HOLD the knobs tune the ACTIVE line directly
//    (arcdu.cpp); nav.cpp keeps the held DME station.
//  - ADF: MSFS ADF1 / ADF2 active, the standby line lives here (MSFS has no ADF standby). 190 .. 1799 kHz, 0.5 kHz option.
//  - Standby lines are owned here (no SimConnect lag while spinning); a change made outside (hardware, ATC tools) is adopted
//    when the MSFS value moves away from what was sent.
//  - Audio: receive = volume enabled (and not zero) on either ARCDU (VHF3 included, MSFS COM3); transmit = captain's MIC selector (EMER = onside VHF),
//    the first officer's when the captain is on INT / PA. Written to the audio datarefs the shared core maps to MSFS
//    COM RECEIVE / PILOT TRANSMITTER (radio_msfs at 990). Idents / marker audio follow the volume enables.
//  - Third station: the observer's audio panel (L:DH8D_OBS_VOL_<name> 0..1, _KEY, _SW, _MASK; breaker OBS AUDIO). All knobs are at OFF until somebody
//    turns them. RAD held = the radio of its key transmits, INT held = interphone. A headphone plug in the AUX jack (L:DH8D_AUX_JACK1 / 2) hears the
//    channel of the other side. While a transmit or interphone switch is held, a unit with its loudspeaker on is 6 dB lower. A hand microphone keyed for
//    more than 3 min is cut off until it is released (L:DH8D_FAIL_MIC_STUCK = its key sticks).
//  - Standby COM panel: mode OFF / ON / TEST (squelch open), own preset, transfer key: short = swap, held 2 s = no preset, the knobs
//    set the active frequency (again 2 s = preset back), held 7 s = 121.500; while ON it tunes VHF1 (the ARCDUs show SBY CTL).
#include "dh8d.h"
#include "keep.h"
#include "dh8d_radio.h"
#include "fms_radio.h"
#include "nav.h"
#include "rawin.h"
#include "cb.h"
#include "coldsoak.h"
#include "../core/dh8.h"
#include "../sys/misc/work_file.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace dh8 { namespace misc { namespace radio_msfs {
double com_step(double khz, int kind, int dir);
double com_name_unit(int unit, double real_khz);
} } }

namespace dh8d {

RadioView RV;
const char *const kObsVol[OV_N] = {"VHF1", "VHF2", "HF", "AUX1", "AUX2", "INT", "VOR1", "VOR2", "DME1", "DME2", "ADF1", "ADF2", "MKR"};
static int lo_vol[OV_N], lo_key = -1, lo_sw = -1, lo_mask = -1, lo_tx = -1, lo_int = -1, lo_jack[2], lo_mute = -1, lo_stuck = -1, lo_cut = -1, lo_nav = -1;
static void obs_init() {
  char b[40]; for (int i = 0; i < OV_N; i++) { std::snprintf(b, sizeof b, "DH8D_OBS_VOL_%s", kObsVol[i]); lo_vol[i] = lv(b); }
  lo_key = lv("DH8D_OBS_KEY"); lo_sw = lv("DH8D_OBS_SW"); lo_mask = lv("DH8D_OBS_MASK"); lo_nav = lv("DH8D_OBS_NAV"); lo_tx = lv("DH8D_OBS_TX"); lo_int = lv("DH8D_OBS_INT");
  lo_jack[0] = lv("DH8D_AUX_JACK1"); lo_jack[1] = lv("DH8D_AUX_JACK2"); lo_mute = lv("DH8D_SPKR_MUTE"); lo_stuck = lv("DH8D_FAIL_MIC_STUCK"); lo_cut = lv("DH8D_MIC_CUT");
}
// transmit / interphone switch of a pilot: 0 INPH, 1 centre, 2 transmit
static double pilot_ptt(int u) {
  double pt = ctl(u ? YOKE_PTT2 : YOKE_PTT1);
  if (u && std::fabs(pt - 1) < 0.5) { pt = ctl(MIC_SIDE2); if (lvg(lo_stuck) > 0.5) pt = 2; if (pt >= 1.5 && RV.mic_t > 180) pt = 1; }   // copilot's side panel: same lever for the hand microphone
  if (!u && ctl(TILLER_PTT) > 0.5) pt = 2;                             // transmit button in the end of the steering hand control
  return pt;
}
static void obs_update(double t) {
  ObsPanel &o = RV.obs;
  const bool mls = lvg(lo_nav) > 0.5;      // VOR / MLS switch beside the jacks: at MLS the two VOR knobs have no receiver behind them
  for (int i = 0; i < OV_N; i++) o.vol[i] = mls && (i == OV_VOR1 || i == OV_VOR2) ? 0 : clamp(lvg(lo_vol[i]), 0, 1);
  o.key = (int)clamp(std::round(lvg(lo_key)), OV_VHF1, OV_INT); o.sw = (int)clamp(std::round(lvg(lo_sw)), -1, 1); o.mask = lvg(lo_mask) > 0.5;
  o.pwr = cbp(CB_AUDIO_OBS);
  const int c = o.key == OV_VHF1 ? 0 : o.key == OV_VHF2 ? 1 : o.key == OV_AUX1 ? 2 : -1;
  o.tx = o.pwr && o.sw == 1 && c >= 0 && RV.rad_ok[c == 2 ? RS_VHF3 : c]; o.int_tx = o.pwr && (o.sw == -1 || (o.sw == 1 && o.key == OV_INT));
  for (int u = 0; u < 2; u++) RV.aux_jack[u] = lvg(lo_jack[u]) > 0.5;
  const bool key = ctl(MIC_SIDE2) >= 1.5 || lvg(lo_stuck) > 0.5;
  const double was = RV.mic_t; RV.mic_t = key ? RV.mic_t + t : 0;
  if (was <= 180 && RV.mic_t > 180) dh8::log("dh8d: copilot's hand microphone keyed for 3 min: key line cut until it is released");
  const double p0 = pilot_ptt(0), p1 = pilot_ptt(1);
  RV.spk_mute = S.el.dc_any() && (p0 >= 1.5 || p0 < 0.5 || p1 >= 1.5 || p1 < 0.5);
  lvs(lo_tx, o.tx ? 1 : 0); lvs(lo_int, o.int_tx ? 1 : 0); lvs(lo_mute, RV.spk_mute ? 1 : 0); lvs(lo_cut, RV.mic_t > 180 ? 1 : 0);
}
static AV a_com_a[3] = {{"COM ACTIVE FREQUENCY", "Hz", 1}, {"COM ACTIVE FREQUENCY", "Hz", 2}, {"COM ACTIVE FREQUENCY", "Hz", 3}};
static AV a_com_s[3] = {{"COM STANDBY FREQUENCY", "Hz", 1}, {"COM STANDBY FREQUENCY", "Hz", 2}, {"COM STANDBY FREQUENCY", "Hz", 3}};
static AV a_nav_a[2] = {{"NAV ACTIVE FREQUENCY", "Hz", 1}, {"NAV ACTIVE FREQUENCY", "Hz", 2}};
static AV a_nav_s[2] = {{"NAV STANDBY FREQUENCY", "Hz", 1}, {"NAV STANDBY FREQUENCY", "Hz", 2}};
static AV a_adf[2] = {{"ADF ACTIVE FREQUENCY", "Hz", 1}, {"ADF ACTIVE FREQUENCY", "Hz", 2}};
static AV a_mkr_snd{"MARKER SOUND", "bool", 0};

// standby lines per section (Hz), what was last sent / read
static double sby[RS_NSEC] = {121500000, 121500000, 110000000, 110000000, 350000, 400000, 131725000};
static double sent[RS_NSEC], seen[RS_NSEC], sent_t[RS_NSEC];
static void chan_step(double t);   // channels kept in dh8d_radio.cfg
static int com_ix(int sec) { return sec == RS_VHF1 ? 0 : sec == RS_VHF2 ? 1 : sec == RS_VHF3 ? 2 : -1; }
static int nav_ix(int sec) { return sec == RS_VOR1 ? 0 : sec == RS_VOR2 ? 1 : -1; }
static int adf_ix(int sec) { return sec == RS_ADF1 ? 0 : sec == RS_ADF2 ? 1 : -1; }
double rad_low_hz(int sec) { return com_ix(sec) >= 0 ? 118000000 : nav_ix(sec) >= 0 ? 108000000 : 190000; }
static const char *COM_SBY_EV[3] = {"COM_STBY_RADIO_SET_HZ", "COM2_STBY_RADIO_SET_HZ", "COM3_STBY_RADIO_SET_HZ"};
static const char *COM_ACT_EV[3] = {"COM_RADIO_SET_HZ", "COM2_RADIO_SET_HZ", "COM3_RADIO_SET_HZ"};

static unsigned bcd32(unsigned v) {   // decimal digits in nibbles
  unsigned r = 0, sh = 0;
  while (v && sh < 32) { r |= (v % 10) << sh; v /= 10; sh += 4; }
  return r;
}
static double adf_want[2], adf_t[2];
static int adf_try[2];
static void adf_send(int r) { kev(r ? "ADF2_COMPLETE_SET" : "ADF_COMPLETE_SET", bcd32((unsigned)std::lround(adf_want[r] * 10))); adf_t[r] = now(); }
void rad_set_adf(int r, double hz) { if (r < 0 || r > 1 || hz < 1e5) return; adf_want[r] = std::round(hz / 100) * 100; adf_try[r] = 0; adf_send(r); }
static void adf_step() {
  for (int r = 0; r < 2; r++) {
    if (adf_want[r] <= 0) continue;
    if (std::fabs(a_adf[r].get() - adf_want[r]) < 60) { adf_want[r] = 0; continue; }
    if (now() - adf_t[r] < 1) continue;
    if (++adf_try[r] < 4) adf_send(r);
    else { dh8::log("dh8d: ADF %d stays on %.1f kHz, %.1f kHz not accepted", r + 1, a_adf[r].get() / 1000, adf_want[r] / 1000); adf_want[r] = 0; }
  }
}
static double com_name_hz(int c, double hz) {   // read-back (maybe a real 8.33 frequency) -> channel name (Hz)
  if (c > 1) return std::round(hz / 1000) * 1000;
  return std::round(dh8::misc::radio_msfs::com_name_unit(c, hz / 1000)) * 1000;
}

static double step_com(double hz, int outer, int inner) {
  double k = std::round(hz / 1000);
  if (k < 118000 || k > 136999) k = 118000;
  for (int i = 0; i < std::abs(outer); i++) k = dh8::misc::radio_msfs::com_step(k, 1, outer > 0 ? 1 : -1);
  for (int i = 0; i < std::abs(inner); i++) k = dh8::misc::radio_msfs::com_step(k, 0, inner > 0 ? 1 : -1);
  return k * 1000;
}
static double step_nav(double hz, int outer, int inner) {
  double mhz = std::floor(hz / 1e6 + 1e-9), khz = std::round((hz - mhz * 1e6) / 50000) * 50;
  if (mhz < 108 || mhz > 117) { mhz = 108; khz = 0; }
  mhz += outer; while (mhz < 108) mhz += 10; while (mhz > 117) mhz -= 10;
  khz += inner * 50; while (khz < 0) khz += 1000; while (khz > 950) khz -= 1000;
  return mhz * 1e6 + khz * 1e3;
}
static double step_adf(double hz, int outer, int inner, bool half) {
  double k = hz / 1000 + outer * 100 + inner * (half ? 0.5 : 1.0);
  if (!half) k = std::round(k);
  while (k < 190) k += 1610; while (k > 1799.5) k -= 1610;
  return k * 1000;
}
void rad_step_hz(int sec, double *hz, int outer, int inner) {
  if (com_ix(sec) >= 0) *hz = step_com(*hz, outer, inner);
  else if (nav_ix(sec) >= 0) *hz = step_nav(*hz, outer, inner);
  else if (adf_ix(sec) >= 0) *hz = step_adf(*hz > 0 ? *hz : 190000, outer, inner, RV.adf_half[adf_ix(sec)]);
}

static void push_stby(int sec) {
  const int c = com_ix(sec), n = nav_ix(sec);
  if (c >= 0) kev(COM_SBY_EV[c], sby[sec]);
  else if (n >= 0) kev(n ? "NAV2_STBY_SET_HZ" : "NAV1_STBY_SET_HZ", sby[sec]);
  sent[sec] = sby[sec]; sent_t[sec] = now();
}
double rad_stby(int sec) { return sec >= 0 && sec < RS_NSEC ? sby[sec] : 0; }
void rad_set_stby(int sec, double hz) { if (sec < 0 || sec >= RS_NSEC || hz <= 0) return; sby[sec] = hz; push_stby(sec); }

void rad_tune(int sec, int outer, int inner) {
  if (sec < 0 || sec >= RS_NSEC || (!outer && !inner)) return;
  if (RV.chan_mode[sec]) {   // channel mode: the knobs cycle through the stored presets
    const int d = outer + inner > 0 ? 1 : -1;
    for (int k = 1; k <= 8; k++) {
      const int i = ((RV.chan_idx[sec] + d * k) % 8 + 8) % 8;
      if (RV.chan[sec][i] > 0) { RV.chan_idx[sec] = i; rad_set_stby(sec, RV.chan[sec][i]); break; }
    }
    return;
  }
  const int n = nav_ix(sec);
  if (n >= 0 && NAUX.dme_hold[n]) {   // DME HOLD: tune the active line directly
    kev(n ? "NAV2_RADIO_SET_HZ" : "NAV1_RADIO_SET_HZ", step_nav(a_nav_a[n].get(), outer, inner)); RV.fms_tune[n] = false;
    return;
  }
  double f = sby[sec];
  rad_step_hz(sec, &f, outer, inner);
  rad_set_stby(sec, f);
}

void rad_swap(int sec) {
  const int c = com_ix(sec), n = nav_ix(sec), a = adf_ix(sec);
  if (c >= 0) {
    const double act = com_name_hz(c, a_com_a[c].get());
    kev(COM_ACT_EV[c], sby[sec]);
    if (act > 0) sby[sec] = act;
    push_stby(sec);
  } else if (n >= 0) {
    const double act = a_nav_a[n].get();
    kev(n ? "NAV2_RADIO_SET_HZ" : "NAV1_RADIO_SET_HZ", sby[sec]);
    if (act > 0) sby[sec] = act;
    push_stby(sec);
    RV.fms_tune[n] = false;   // a frequency set by hand ends the FMS tuning of this receiver (back: FMS TUNE on its page, or the mode selector to FMS)
  } else if (a >= 0) {
    const double act = a_adf[a].get();
    rad_set_adf(a, sby[sec]);
    if (act > 0) sby[sec] = act;
  }
}

void rad_defaults() {   // once per start; a saved panel (efb panel restore) comes later and wins, the standby lines stay
  kev("COM_RADIO_SET_HZ", 122800000); kev("COM2_RADIO_SET_HZ", 121500000);
  kev("NAV1_RADIO_SET_HZ", 110300000); kev("NAV2_RADIO_SET_HZ", 110300000);
  rad_set_adf(0, 400000); rad_set_adf(1, 400000);
  dh8::log("dh8d: default radios - VHF1 122.800, VHF2 121.500, ILS1 / 2 110.30, ADF1 / 2 400");
}

// ---- standby COM panel: raw inputs
static RawKey k_scom_mode{"DH8D_SCOM_MODE"}, k_scom_xfr{"DH8D_SCOM_XFR"};
static RawEnc e_scom_o{"DH8D_SCOM_OUTER_INC", nullptr}, e_scom_i{"DH8D_SCOM_INNER_INC", nullptr};
static double k_vol[3] = {-1, -1, -1}, k_id[6] = {-1, -1, -1, -1, -1, -1}, k_rx3 = -1, k_tx = -1;
static dh8::SimH h_sel1, h_sel2, h_out;

static void update() {
  const bool pwr = S.el.dc_any();
  const double tnow = now();
  adf_step();
  // read MSFS, adopt standby changes made outside (hardware / tools)
  for (int c = 0; c < 3; c++) {
    const int sec = c == 0 ? RS_VHF1 : c == 1 ? RS_VHF2 : RS_VHF3;
    const double ms = com_name_hz(c, a_com_s[c].get());
    if (ms > 0 && std::fabs(ms - seen[sec]) > 1 && tnow - sent_t[sec] > 1.5 && std::fabs(ms - sent[sec]) > 1 && seen[sec] >= 0) sby[sec] = ms;
    seen[sec] = ms;
  }
  for (int n = 0; n < 2; n++) {
    const int sec = n ? RS_VOR2 : RS_VOR1;
    const double ms = a_nav_s[n].get();
    if (ms > 0 && std::fabs(ms - seen[sec]) > 1 && tnow - sent_t[sec] > 1.5 && std::fabs(ms - sent[sec]) > 1 && seen[sec] >= 0) sby[sec] = ms;
    seen[sec] = ms;
  }
  for (int r = 0; r < 2; r++) {
    RV.com_a[r] = com_name_hz(r, a_com_a[r].get()); RV.com_s[r] = sby[r ? RS_VHF2 : RS_VHF1];
    RV.nav_a[r] = a_nav_a[r].get(); RV.nav_s[r] = sby[r ? RS_VOR2 : RS_VOR1];
    RV.adf_a[r] = a_adf[r].get(); RV.adf_s[r] = sby[r ? RS_ADF2 : RS_ADF1];
    RV.dme_hold[r] = NAUX.dme_hold[r]; RV.dme_hold_hz[r] = NAUX.dme_hold_mhz[r] * 1e6;
    NAUX.adf_mode[r] = RV.adf_mode[r]; NAUX.adf_bfo[r] = RV.adf_bfo[r]; NAUX.adf_half_khz[r] = RV.adf_half[r];
  }
  RV.com3_a = com_name_hz(2, a_com_a[2].get()); RV.com3_s = sby[RS_VHF3];
  RV.mkr_hi = NAUX.mkr_hi;

  { const bool ok[RS_NSEC] = {eqp(EQ_VHF1), eqp(EQ_VHF2), eqp(EQ_NAV1), eqp(EQ_NAV2), cbp(CB_ADF1), cbp(CB_ADF2), pwr};
    for (int s = 0; s < RS_NSEC; s++) RV.rad_ok[s] = ok[s]; }

  // standby COM panel
  k_scom_mode.upd(); k_scom_xfr.upd();
  RV.scom_mode = pwr && !cb_off(CB_VHF_STBY) && !cold_dark(CU_SCOM) ? (int)clamp(k_scom_mode.pos(), 0, 2) : 0;
  {
    const int o = e_scom_o.take(), i = e_scom_i.take();
    if (!RV.scom_mode) RV.scom_direct = false;
    if (RV.scom_mode && (o || i)) { if (RV.scom_direct) kev("COM_RADIO_SET_HZ", step_com(RV.com_a[0], o, i)); else RV.scom_s = step_com(RV.scom_s, o, i); }
    static double xh = 0;   // how long the transfer key has been down; it acts on the release, at 7 s at once
    if (RV.scom_mode && k_scom_xfr.down()) {
      if (xh < 7 && k_scom_xfr.held >= 7) { kev("COM_RADIO_SET_HZ", 121500000); dh8::log("dh8d: standby COM panel: 121.500 (transfer key held)"); }
      xh = std::fmax(k_scom_xfr.held, 1e-3);
    } else {
      if (RV.scom_mode && xh > 0 && xh < 2 && !RV.scom_direct) {
        const double act = RV.com_a[0];
        kev("COM_RADIO_SET_HZ", RV.scom_s);
        if (act > 0) RV.scom_s = act;
      } else if (RV.scom_mode && xh >= 2 && xh < 7) RV.scom_direct = !RV.scom_direct;
      xh = 0;
    }
  }

  // ---- audio routing
  const bool aud_off[2] = {cb_off(CB_AUDIO1, CB_AUDIO1_M) && !pa_relay(), cb_off(CB_AUDIO2, CB_AUDIO2_M)};
  obs_update(dt());
  { static int lro = -2; if (lro == -2) lro = lv("DH8D_RAD_OK");     // L:DH8D_RAD_OK (tests): 1.. VHF1 VHF2 NAV1 NAV2 ADF1 ADF2 VHF3, 128 standby COM, 256 / 512 audio left / right, 1024 / 2048 DME, 4096 / 8192 clocks
    int m = 0; for (int s = 0; s < RS_NSEC; s++) m |= RV.rad_ok[s] ? 1 << s : 0;
    lvs(lro, m | (RV.scom_mode ? 128 : 0) | (aud_off[0] ? 0 : 256) | (aud_off[1] ? 0 : 512) | (RX[0].dme_valid ? 1024 : 0) | (RX[1].dme_valid ? 2048 : 0) |
               (cbp(CB_CLOCK1) || cbp(CB_CLOCK1_B) ? 4096 : 0) | (cbp(CB_CLOCK2) || cbp(CB_CLOCK2_B) ? 8192 : 0)); }
  bool rx[3] = {false, false, false}; double vmax[3] = {0, 0, 0};
  bool vor_id[2] = {false, false}, adf_id[2] = {false, false}, dme_id[2] = {false, false}, mkr = false;
  for (int s = 0; s < 2; s++) {
    const int u = RV.aux_jack[s] ? 1 - s : s;       // plug in the AUX jack: the channel of the other side
    if (!S.di.arcdu_pwr[u] || RV.u[u].mode == 0) continue;
    if (aud_off[u] && !RV.u[u].emer) continue;
    const bool *on = RV.vol_on[u]; const double *v = RV.vol[u];
    const bool em = RV.u[u].emer;   // EMER: onside VHF fixed on, level not settable
    const bool spk = RV.spk_mute && on[VS_SPKR] && v[VS_SPKR] > 0.02 && cbp(u ? CB_SPKR2 : CB_SPKR1);   // loudspeaker 6 dB down
    for (int c = 0; c < 3; c++) {
      const bool e = (on[VS_VHF1 + c] && v[VS_VHF1 + c] > 0.02) || (em && c == u);
      rx[c] = rx[c] || e;
      if (e) vmax[c] = std::fmax(vmax[c], (em && c == u ? 0.8 : v[VS_VHF1 + c]) * (spk ? 0.5 : 1));
    }
    for (int r = 0; r < 2; r++) {
      vor_id[r] = vor_id[r] || (on[VS_VOR1 + r] && v[VS_VOR1 + r] > 0.02);
      adf_id[r] = adf_id[r] || (on[VS_ADF1 + r] && v[VS_ADF1 + r] > 0.02);
      dme_id[r] = dme_id[r] || (on[VS_DME1 + r] && v[VS_DME1 + r] > 0.02);
    }
    mkr = mkr || (on[VS_MKR] && v[VS_MKR] > 0.02);
  }
  if (RV.obs.pwr) {                      // the observer hears what the knobs of the own panel let through
    const double *v = RV.obs.vol; static const int kC[3] = {OV_VHF1, OV_VHF2, OV_AUX1};
    for (int c = 0; c < 3; c++) if (v[kC[c]] > 0.02) { rx[c] = true; vmax[c] = std::fmax(vmax[c], v[kC[c]]); }
    for (int r = 0; r < 2; r++) { vor_id[r] = vor_id[r] || v[OV_VOR1 + r] > 0.02; adf_id[r] = adf_id[r] || v[OV_ADF1 + r] > 0.02; dme_id[r] = dme_id[r] || v[OV_DME1 + r] > 0.02; }
    mkr = mkr || v[OV_MKR] > 0.02;
  }
  if (RV.scom_mode == 2) rx[0] = true;   // standby COM TEST: squelch open on VHF1
  if (!pwr) rx[0] = rx[1] = rx[2] = false;
  if (!eqp(EQ_VHF1)) rx[0] = false; if (!eqp(EQ_VHF2)) rx[1] = false;
  int tx = -1;
  for (int u = 0; u < 2 && tx < 0; u++) {
    const RadioUnit &ru = RV.u[u];
    if (ru.emer) tx = u;
    else if (S.di.arcdu_pwr[u] && ru.mode != 0 && ru.mic <= 2 && !aud_off[u]) tx = ru.mic;
  }
  if (RV.obs.tx && pilot_ptt(0) < 1.5 && pilot_ptt(1) < 1.5) tx = RV.obs.key == OV_AUX1 ? 2 : RV.obs.key;   // the observer talks: that radio while RAD is held
  dh8::sim_set(h_sel1, rx[0] ? 1 : 0); dh8::sim_set(h_sel2, rx[1] ? 1 : 0);
  if (tx == 0) dh8::sim_set(h_out, 6); else if (tx == 1) dh8::sim_set(h_out, 7); else if (tx == 2) dh8::sim_set(h_out, 8);
  if (tx >= 0) kev_once("PILOT_TRANSMITTER_SET", tx, k_tx);
  kev_once("COM3_RECEIVE_SELECT", rx[2] ? 1 : 0, k_rx3);
  kev_once("COM1_VOLUME_SET", std::round(vmax[0] * 100), k_vol[0]);
  kev_once("COM2_VOLUME_SET", std::round(vmax[1] * 100), k_vol[1]);
  kev_once("COM3_VOLUME_SET", std::round(vmax[2] * 100), k_vol[2]);
  kev_once("RADIO_VOR1_IDENT_SET", vor_id[0] && pwr, k_id[0]);
  kev_once("RADIO_VOR2_IDENT_SET", vor_id[1] && pwr, k_id[1]);
  kev_once("RADIO_ADF_IDENT_SET", adf_id[0] && pwr, k_id[2]);
  kev_once("RADIO_ADF2_IDENT_SET", adf_id[1] && pwr, k_id[3]);
  kev_once("RADIO_DME1_IDENT_SET", dme_id[0] && cbp(CB_DME1), k_id[4]);
  kev_once("RADIO_DME2_IDENT_SET", dme_id[1] && cbp(CB_DME2), k_id[5]);
  // Tx flags: of a VHF section while its PTT is held; of the interphone (PTT with the selector at INT, INPH side of the yoke switch, or the
  // hot microphone all the time) and of the PA (PTT with the PA mode on) in the INT section
  for (int c = 0; c < 3; c++) RV.tx[c] = false;
  if (RV.obs.tx) RV.tx[RV.obs.key == OV_AUX1 ? 2 : RV.obs.key] = true;
  for (int u = 0; u < 2; u++) {
    RadioUnit &ru = RV.u[u];
    const double pt = pilot_ptt(u);
    const bool aud = (pwr || (!u && pa_relay())) && S.di.arcdu_pwr[u] && ru.mode != 0 && !aud_off[u] && !ru.emer;
    ru.pa_tx = aud && ru.pa && pt >= 1.5;
    ru.int_tx = aud && !ru.pa_tx && (ru.hot_mic || pt < 0.5 || (pt >= 1.5 && ru.mic == MIC_INT));
    if (pt < 1.5) continue;
    const int c = ru.emer ? u : !aud_off[u] && S.di.arcdu_pwr[u] && ru.mode != 0 && ru.mic <= MIC_VHF3 ? ru.mic : -1;
    if (c >= 0 && pwr && RV.rad_ok[c == 2 ? RS_VHF3 : c]) RV.tx[c] = true;
  }
  chan_step(tnow);
  static double mkr_t = -10;
  if ((a_mkr_snd.get() > 0.5) != (mkr && pwr) && tnow - mkr_t > 1) { kev("MARKER_SOUND_TOGGLE"); mkr_t = tnow; }
}

static const char *kChanCfg = "dh8d_radio.cfg";
static const char *kChanKey[RS_NSEC] = {"vhf1", "vhf2", "vor1", "vor2", "adf1", "adf2", "vhf3"};
static double chan_saved[RS_NSEC][8], chan_t = 0;   // as in the file; when the last change was seen
static bool chan_ok(int s, double hz) { return com_ix(s) >= 0 ? hz >= 118e6 && hz < 137e6 : nav_ix(s) >= 0 ? hz >= 108e6 && hz < 118e6 : hz >= 190e3 && hz < 1750e3; }
static void chan_load() {
  FILE *f = dh8::misc::open_work_file(kChanCfg, "rb");
  int n = 0;
  char l[256];
  while (f && std::fgets(l, sizeof l, f)) {
    char *e = std::strchr(l, '=');
    if (!e) continue;
    *e++ = 0;
    for (int s = 0; s < RS_NSEC; s++) {
      if (std::strcmp(l, kChanKey[s])) continue;
      for (int i = 0; i < 8 && *e; i++) {
        char *z = e;
        const double hz = std::strtod(e, &z);
        if (z == e) break;
        if (chan_ok(s, hz)) { RV.chan[s][i] = hz; n += hz != rad_low_hz(s); }
        e = z;
      }
    }
  }
  if (f) { std::fclose(f); dh8::log("dh8d: radio channels loaded: %d set", n); }
  std::memcpy(chan_saved, RV.chan, sizeof chan_saved);
}
static void chan_step(double t) {   // written 3 s after the last turn of the knob
  static double prev[RS_NSEC][8];
  if (std::memcmp(prev, RV.chan, sizeof prev)) { std::memcpy(prev, RV.chan, sizeof prev); chan_t = t; }
  if (chan_t > t) chan_t = t;
  if (t - chan_t < 3 || !std::memcmp(chan_saved, RV.chan, sizeof chan_saved)) return;
  std::memcpy(chan_saved, RV.chan, sizeof chan_saved);
  FILE *f = dh8::misc::open_work_file(kChanCfg, "wb");
  if (!f) return;
  for (int s = 0; s < RS_NSEC; s++) {
    std::fprintf(f, "%s=", kChanKey[s]);
    for (int i = 0; i < 8; i++) std::fprintf(f, "%s%.0f", i ? " " : "", RV.chan[s][i]);
    std::fprintf(f, "\n");
  }
  std::fclose(f);
}

// ---- radio tuning by the FMS (fms_radio.h, TUNE page of the FMS)
static int sec_side(int s) { return s == RS_VHF1 || s == RS_VOR1 || s == RS_ADF1 ? 0 : s == RS_VHF2 || s == RS_VOR2 || s == RS_ADF2 ? 1 : -1; }
FmsRadState frad_state(int fms, int sec) {
  const int k = fms == 2 ? 1 : 0, side = sec_side(sec);
  const RadioUnit &u = RV.u[k];
  if (u.on ? u.mode != 3 : side >= 0 && side != k) return FR_ARCDU;
  if (sec == RS_VHF1 && RV.scom_mode) return FR_SBY;
  if (sec >= 0 && sec < RS_NSEC && !RV.rad_ok[sec]) return FR_FAIL;
  if (sec == RS_ATC && !eqp(EQ_XPDR)) return FR_FAIL;
  return FR_OK;
}
double frad_get(int sec) {
  const int c = com_ix(sec), n = nav_ix(sec), a = adf_ix(sec);
  return c >= 0 ? com_name_hz(c, a_com_a[c].get()) : n >= 0 ? a_nav_a[n].get() : a >= 0 ? a_adf[a].get() : RV.xpdr;
}
void frad_set(int sec, double v) {
  const int c = com_ix(sec), n = nav_ix(sec), a = adf_ix(sec);
  if (c >= 0) kev(COM_ACT_EV[c], v);
  else if (n >= 0) { kev(n ? "NAV2_RADIO_SET_HZ" : "NAV1_RADIO_SET_HZ", v); RV.fms_tune[n] = false; }   // chosen by hand: no automatic tuning until AUTO again
  else if (a >= 0) rad_set_adf(a, v);
  else if (sec == RS_ATC) { const int keep = RV.xpdr_sby; RV.xpdr_sby = (int)v; xpdr_swap(); RV.xpdr_sby = keep; }
  dh8::g::cache_touch();
}
double frad_chan(int sec, int i) { return sec >= 0 && sec < RS_NSEC && RV.chan[sec][i] != rad_low_hz(sec) ? RV.chan[sec][i] : 0; }
void frad_set_chan(int sec, int i, double hz) { if (sec >= 0 && sec < RS_NSEC && chan_ok(sec, hz)) { RV.chan[sec][i] = hz; dh8::g::cache_touch(); } }
bool frad_auto(int nav) { return RV.fms_tune[nav]; }
int frad_sec(FmsRadKey k) {
  switch (k) {
    case FK_AUTO1: case FK_DMEH1: return RS_VOR1; case FK_AUTO2: case FK_DMEH2: return RS_VOR2;
    case FK_ADF1: case FK_BFO1: return RS_ADF1; case FK_ADF2: case FK_BFO2: return RS_ADF2;
    case FK_MKR: return -1; default: return RS_ATC;
  }
}
const char *frad_val(FmsRadKey k, bool *lit) {
  bool on = true; const char *t = "";
  const int r = k == FK_AUTO2 || k == FK_DMEH2 || k == FK_ADF2 || k == FK_BFO2 ? 1 : 0;
  switch (k) {
    case FK_AUTO1: case FK_AUTO2: on = RV.fms_tune[r]; t = on ? "AUTO" : "MANUAL"; break;
    case FK_DMEH1: case FK_DMEH2: on = NAUX.dme_hold[r]; t = on ? "ON" : "OFF"; break;
    case FK_ADF1: case FK_ADF2: t = RV.adf_mode[r] ? "ANT" : "ADF"; break;
    case FK_BFO1: case FK_BFO2: on = RV.adf_bfo[r]; t = on ? "ON" : "OFF"; break;
    case FK_MKR: on = NAUX.mkr_hi; t = on ? "HI" : "LO"; break;
    case FK_ATC: on = RV.xpdr_on; t = !on ? "SBY" : RV.atc_unit == 2 ? "ATC 2" : "ATC 1"; break;
    case FK_ALT: on = RV.alt_src != 0; t = !on ? "OFF" : RV.alt_src == 2 ? "ALT 2" : "ALT 1"; break;
    case FK_TCAS: on = RV.tcas_mode != 0; t = !on ? "STBY" : RV.tcas_mode == 1 ? "TA ONLY" : "TA/RA"; break;
    case FK_VERT: t = RV.tcas_vert == 0 ? "ABOVE" : RV.tcas_vert == 2 ? "BELOW" : "NORM"; break;
    case FK_ABS: on = RV.tcas_abs; t = on ? "ABS" : "REL"; break;
    case FK_TEST: on = RV.atc_test_t > 0; t = "TEST"; break;
    case FK_IDENT: on = RV.ident; t = "IDENT"; break;
  }
  if (lit) *lit = on;
  return t;
}
const char *frad_press(int fms, FmsRadKey k) {
  const FmsRadState st = frad_state(fms, frad_sec(k));
  if (st == FR_ARCDU) return "ARCDU NOT IN FMS MODE";
  if (st != FR_OK) return "RADIO FAIL";
  const int r = k == FK_AUTO2 || k == FK_DMEH2 || k == FK_ADF2 || k == FK_BFO2 ? 1 : 0;
  switch (k) {
    case FK_AUTO1: case FK_AUTO2: RV.fms_tune[r] = !RV.fms_tune[r]; if (RV.fms_tune[r] && NAUX.dme_hold[r]) nav_dme_hold_toggle(r); break;
    case FK_DMEH1: case FK_DMEH2: { const bool h = NAUX.dme_hold[r]; nav_dme_hold_toggle(r); if (NAUX.dme_hold[r] == h) return "NO DME"; RV.dme_hold[r] = !h; break; }
    case FK_ADF1: case FK_ADF2: if (RV.adf_bfo[r]) return "BFO ON"; RV.adf_mode[r] = RV.adf_mode[r] ? 0 : 1; break;
    case FK_BFO1: case FK_BFO2: RV.adf_bfo[r] = !RV.adf_bfo[r]; if (RV.adf_bfo[r]) RV.adf_mode[r] = 0; break;
    case FK_MKR: nav_mkr_sense(!NAUX.mkr_hi); break;
    case FK_ATC: xpdr_atc_step(); break;
    case FK_ALT: xpdr_alt_step(); break;
    case FK_TCAS: RV.tcas_mode = (RV.tcas_mode + 2) % 3; break;
    case FK_VERT: RV.tcas_vert = (RV.tcas_vert + 1) % 3; break;
    case FK_ABS: RV.tcas_abs = !RV.tcas_abs; RV.tcas_abs_t = RV.tcas_abs ? 15 : 0; break;
    case FK_TEST: if (!S.on_ground) return "ON GROUND ONLY"; xpdr_tcas_test(); break;
    case FK_IDENT: if (!RV.xpdr_on) return "ATC IN STANDBY"; if (!RV.ident) xpdr_ident(); break;
  }
  dh8::g::cache_touch();
  return nullptr;
}
const char *frad_test_result() {
  static char b[16]; int n = 0; b[0] = 0;
  if (RV.atc_test_t > 0) return "IN TEST";
  for (int i = 0; i < 2; i++) if (RV.atc_res[i]) n += std::snprintf(b + n, sizeof b - n, "%s%d %s", n ? " " : "", i + 1, RV.atc_res[i] == 1 ? "OK" : "FAIL");
  return b;
}

static void init() {
  for (int s = 0; s < RS_NSEC; s++) {
    sent[s] = 0; seen[s] = -1; sent_t[s] = -10; RV.chan_mode[s] = false; RV.chan_idx[s] = 0;
    RV.rad_ok[s] = true;
    for (int i = 0; i < 8; i++) RV.chan[s][i] = rad_low_hz(s);
  }
  for (int u = 0; u < 2; u++) for (int v = 0; v < VS_N; v++) {
    RV.vol[u][v] = v == VS_VHF1 + u || v == VS_INT ? 0.7 : 0.5;
    RV.vol_on[u][v] = v == VS_VHF1 + u || v == VS_INT || v == VS_PA || v == VS_SPKR;
  }
  RV.u[0].mic = 0; RV.u[1].mic = 1;
  obs_init();
  chan_load();
  h_sel1 = dh8::sim_h("sim/cockpit2/radios/actuators/audio_selection_com1");
  h_sel2 = dh8::sim_h("sim/cockpit2/radios/actuators/audio_selection_com2");
  h_out = dh8::sim_h("sim/cockpit/switches/audio_panel_out");
}

// ---- state slots (keep.h)
DH8D_KEEP(radios) {
  KEEP(sby, RV.chan_mode, RV.chan_idx, RV.vol, RV.vol_on, RV.call_aux, RV.mkr_hi, RV.adf_mode, RV.fms_tune, RV.adf_bfo, RV.adf_half);
  KEEP(RV.xpdr, RV.xpdr_mode, RV.tcas_range, RV.xpdr_sby, RV.atc_unit, RV.xpdr_on, RV.alt_src, RV.atc_res, RV.tcas_mode, RV.tcas_abs, RV.tcas_abs_t, RV.tcas_vert, RV.scom_mode, RV.scom_s, RV.scom_direct);
  for (int i = 0; i < 2; i++) { RadioUnit &u = RV.u[i]; char n[8]; std::snprintf(n, sizeof n, "unit%d", i + 1); k.block(n, &u, sizeof u); }
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(radios, ::dh8d::O_RADIO, ::dh8d::init, ::dh8d::update)
