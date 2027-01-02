#include "dh8d.h"
#include "keep.h"
#include "dh8d_radio.h"
#include "nav.h"
#include "rawin.h"
#include "cb.h"
#include <cmath>
#include <cstdio>

namespace dh8d {

struct UnitIn {
  RawKey exp, dmeh, ch, atcid, mode, emer, mic, pa, chime, call, paemer, dimrtn, prev, next, maint;
  RawEnc vol[VS_N];
};
static const char *VN[VS_N] = {"VHF1", "VHF2", "VHF3", "VOR1", "VOR2", "ADF1", "ADF2", "MKR", "INT", "PA", "SPKR", "DME1", "DME2", "AUX_2"};
static char names[2][VS_N][2][40];
static UnitIn IN[2] = {
  {{"DH8D_ARCDU1_EXP"}, {"DH8D_ARCDU1_DMEH"}, {"DH8D_ARCDU1_CH"}, {"DH8D_ARCDU1_ATCID"}, {"DH8D_ARCDU1_MODE", -2, 0, 0, 0, 1},
   {"DH8D_ARCDU1_EMER"}, {"DH8D_ARCDU1_MIC"}, {"DH8D_ARCDU1_PA"}, {"DH8D_ARCDU1_CHIME"}, {"DH8D_ARCDU1_CALL"}, {"DH8D_ARCDU1_PAEMER"},
   {"DH8D_ARCDU1_DIMRTN"}, {"DH8D_ARCDU1_PREV"}, {"DH8D_ARCDU1_NEXT"}, {"DH8D_ARCDU1_MAINT"}, {}},
  {{"DH8D_ARCDU2_EXP"}, {"DH8D_ARCDU2_DMEH"}, {"DH8D_ARCDU2_CH"}, {"DH8D_ARCDU2_ATCID"}, {"DH8D_ARCDU2_MODE", -2, 0, 0, 0, 1},
   {"DH8D_ARCDU2_EMER"}, {"DH8D_ARCDU2_MIC", -2, 0, 0, 0, 1}, {"DH8D_ARCDU2_PA"}, {"DH8D_ARCDU2_CHIME"}, {"DH8D_ARCDU2_CALL"},
   {"DH8D_ARCDU2_PAEMER"}, {"DH8D_ARCDU2_DIMRTN"}, {"DH8D_ARCDU2_PREV"}, {"DH8D_ARCDU2_NEXT"}, {"DH8D_ARCDU2_MAINT"}, {}},
};
static int lv_chime = -1, lv_call = -1, lv_paemer = -1, lv_pa = -1;
static int lv_cabpa = -1, lv_cabcall = -1;   // key segments PA / CALL / EMER; the cabin's own PA and call
static RawKey k_yatc[2] = {{"DH8D_ATC_ID1"}, {"DH8D_ATC_ID2"}};
static int lv_mask[2] = {-1, -1}, lv_hot[2] = {-1, -1}, lv_int_live = -1, lv_selcal = -1, lv_pac[2] = {-1, -1};
static int lv_out[2][4], lv_conf[2], lv_auto[2], lv_ftoff[2];
static double tune_t[2] = {0, 0};
static bool r4_down[2], was_pwr[2];
static const double DIM_SHOW_S = 5;      // DIM/BRT goes away 5 s after the last knob click
static const double SEL_S = 5;           // so does the tune window
static const double FLASH_S = 5;         // title of a section whose key is not allowed
static const double ABS_S = 15;          // absolute altitude tags, then REL again (estimate)

static bool can_tune(int u, int s) {
  const RadioUnit &ru = RV.u[u];
  if (s < 0 || ru.mode == 0) return false;
  if (s == RS_VHF1 && RV.scom_mode) return false;              // standby COM panel owns VHF1
  if (s < RS_NSEC && !RV.rad_ok[s]) return false;              // dead receiver: FAIL stands in its standby line
  return true;
}
static int exp_page(int s) {
  return s == RS_VHF1 || s == RS_VHF2 || s == RS_VHF3 ? PG_EXP_VHF : s == RS_VOR1 || s == RS_VOR2 ? PG_EXP_VOR
       : s == RS_ADF1 || s == RS_ADF2 ? PG_EXP_ADF : s == RS_ATC ? PG_EXP_ATC : PG_MAIN1;
}
static bool is_exp(int pg) { return pg >= PG_EXP_VHF && pg <= PG_EXP_ATC; }
// main-page section at a line key (0..3 L1..L4, 4..7 R1..R4)
static int main_sec(int pg, int k) {
  if (k == 7) return RS_ATC;
  if (pg == PG_MAIN1) { static const int M[8] = {RS_VHF1, RS_VOR1, RS_ADF1, -1, RS_VHF2, RS_VOR2, RS_ADF2, RS_ATC}; return M[k]; }
  if (pg == PG_MAIN2) return k == 0 ? RS_VHF3 : -1;
  return -1;
}
// the section is on the page shown
static bool sec_shown(const RadioUnit &ru, int s) {
  if (ru.pg == PG_CDS) return false;
  if (s == RS_ATC) return true;
  if (ru.pg == PG_MAIN1) return s >= 0 && s != RS_VHF3;
  if (ru.pg == PG_MAIN2) return s == RS_VHF3;
  return s == ru.exp;
}
static void go(int u, int pg, int exp = -1) {
  RadioUnit &ru = RV.u[u];
  ru.pg = pg; ru.exp_line = -1;
  if (exp >= 0) ru.exp = exp;
  if (ru.sel >= 0 && !sec_shown(ru, ru.sel)) ru.sel = -1;
}

static void select_or_swap(int u, int s) {
  RadioUnit &ru = RV.u[u];
  if (!can_tune(u, s)) { if (s >= 0 && s <= RS_NSEC && ru.mode) RV.flash_t[s] = FLASH_S; return; }
  ru.sel_t = SEL_S;
  if (ru.sel != s) { ru.sel = s; ru.exp_line = -1; return; }
  if (s == RS_ATC) xpdr_swap(); else rad_swap(s);
}

// CHANNELS page: L1 / R1 step through the radios listed beside them (estimate)
static void chan_radio(int u, int side) {
  static const int LST[2][4] = {{RS_VHF1, RS_VHF3, RS_VOR1, RS_ADF1}, {RS_VHF2, RS_VOR2, RS_ADF2, -1}};
  RadioUnit &ru = RV.u[u];
  int i = -1;
  for (int k = 0; k < 4; k++) if (LST[side][k] == ru.exp) i = k;
  for (int k = 1; k <= 4; k++) { const int s = LST[side][(i + k) % 4]; if (can_tune(u, s)) { ru.exp = s; ru.exp_line = -1; ru.sel = s; ru.sel_t = SEL_S; return; } }
}

static void lsk(int u, int k) {   // k 0..3 = L1..L4, 4..7 = R1..R4 (R4 = ATC section, handled on release)
  RadioUnit &ru = RV.u[u];
  const int pg = ru.pg, s = ru.exp;
  if (pg == PG_CDS) { cds_line(u, k); return; }
  if (k == 3 || k == 7) return;             // INT has no line key function
  if (pg == PG_MAIN1 || pg == PG_MAIN2) { const int m = main_sec(pg, k); if (m >= 0) select_or_swap(u, m); return; }
  if (pg == PG_CHAN) {
    if (k == 0 || k == 4) { chan_radio(u, k == 4); return; }
    static const int CH[8] = {-1, 0, 2, -1, -1, 4, 6, -1};   // first channel beside the key
    const int c = CH[k];                                     // presses: upper, lower channel in turn
    ru.exp_line = ru.exp_line == c ? c + 1 : c;
    if (ru.sel == RS_ATC) ru.sel = ru.exp;
    ru.sel_t = SEL_S;
    return;
  }
  if (k == 0 && pg != PG_EXP_ATC) { select_or_swap(u, s); return; }
  if (k == 2 && pg != PG_EXP_ATC) { go(u, PG_CHAN, s); return; }
  if (pg == PG_EXP_VHF) {
    if (k == 5) RV.sql_t[s == RS_VHF1 ? 0 : s == RS_VHF2 ? 1 : 2] = 1;
  } else if (pg == PG_EXP_VOR) {
    const int r = s == RS_VOR2 ? 1 : 0;
    if (k == 1) { RV.fms_tune[r] = !RV.fms_tune[r]; if (RV.fms_tune[r] && NAUX.dme_hold[r]) nav_dme_hold_toggle(r);   // the FMS tuning ends a DME HOLD
                  tune_t[r] = RV.fms_tune[r] && !S.di.cdu_pwr[0] && !S.di.cdu_pwr[1] ? 3 : 0; }
    else if (k == 5) nav_mkr_test();
    else if (k == 6) nav_mkr_sense(!NAUX.mkr_hi);
  } else if (pg == PG_EXP_ADF) {
    const int r = s == RS_ADF2 ? 1 : 0;
    if (k == 4) { if (!RV.adf_bfo[r]) RV.adf_mode[r] = RV.adf_mode[r] ? 0 : 1; }   // BFO ON holds the ADF mode
    else if (k == 5) { RV.adf_test_t[r] = 5; RV.adf_ok_t[r] = 0; }                  // length: estimate
    else if (k == 1) RV.adf_half[r] = !RV.adf_half[r];
    else if (k == 6) { RV.adf_bfo[r] = !RV.adf_bfo[r]; if (RV.adf_bfo[r]) RV.adf_mode[r] = 0; }
  } else if (pg == PG_EXP_ATC) {
    if (k == 0) { RV.tcas_abs = !RV.tcas_abs; RV.tcas_abs_t = RV.tcas_abs ? ABS_S : 0; }
    else if (k == 1) RV.tcas_vert = (RV.tcas_vert + 1) % 3;      // NORM, BELOW, ABOVE
    else if (k == 2) RV.tcas_mode = (RV.tcas_mode + 2) % 3;      // STBY, TA/RA, TA ONLY
    else if (k == 4) xpdr_tcas_test();
    else if (k == 5) xpdr_alt_step();
    else if (k == 6) xpdr_atc_step();
  }
}

static void unit(int u) {
  RadioUnit &ru = RV.u[u];
  UnitIn &in = IN[u];
  in.exp.upd(); in.dmeh.upd(); in.ch.upd(); in.atcid.upd(); in.mode.upd(); in.emer.upd(); in.mic.upd();
  in.pa.upd(); in.chime.upd(); in.call.upd(); in.paemer.upd(); in.dimrtn.upd(); in.prev.upd(); in.next.upd(); in.maint.upd();
  { static int pm[2] = {-1, -1}; ru.mode = (int)clamp(in.mode.pos(), 0, 3);
    if (ru.mode == 3 && pm[u] >= 0 && pm[u] != 3) RV.fms_tune[0] = RV.fms_tune[1] = true;   // the FMS tunes the receivers of both sides again
    pm[u] = ru.mode; }
  ru.emer = in.emer.down();
  ru.mic = (int)clamp(in.mic.pos(), 0, MIC_N - 1);
  const bool pwr = S.di.arcdu_pwr[u] && ru.mode != 0;
  ru.on = pwr;
  if (lvg(lv_conf[u]) > 0.5 && !RV.bad_conf[u] && pwr && was_pwr[u]) RV.bad_conf[u] = true;
  if (!pwr && RV.bad_conf[u]) { RV.bad_conf[u] = false; lvs(lv_conf[u], 0); }
  // volumes (EMER: onside VHF and INT not settable)
  for (int v = 0; v < VS_N; v++) {
    const int n = in.vol[v].take();
    const bool fixed = ru.emer && (v == VS_VHF1 + u || v == VS_INT);
    if (n && pwr && !fixed) RV.vol[u][v] = clamp(RV.vol[u][v] + 0.05 * n, 0, 1);
    if (in.vol[v].pushed() && pwr && !fixed) RV.vol_on[u][v] = !RV.vol_on[u][v];
  }
  // MIC BOOM / MASK and HOT MIC (audio is an essential service; EMER audio keeps the selected microphone but the
  // interphone amplifier is bypassed, so the hot microphone is lost with it)
  ru.mask_mic = on(u ? ARCDU2_BOOM_MASK : ARCDU1_BOOM_MASK);
  ru.hot_mic = on(u ? ARCDU2_HOT_MIC : ARCDU1_HOT_MIC) && S.el.dc_any() && !ru.emer;
  lvs(lv_mask[u], ru.mask_mic ? 1 : 0); lvs(lv_hot[u], ru.hot_mic ? 1 : 0);
  // cabin interphone: PA, CALL and EMER only with the MIC selector on PA; one of them at a time
  { const int k = in.pa.edge() ? 1 : in.call.edge() ? 2 : in.paemer.edge() ? 3 : 0;
    const bool live = S.el.dc_any() || (!u && pa_relay());        // unit 1 works from the battery bus while the emergency lights are on
    const bool sup = live && (k == 1 || (k == 2 && !cb_off(CB_FA_ANN) && !cb_off(CB_FA_HANDSET)) || (k == 3 && !cb_off(CB_PA_EMER)));
    if (k && ru.pacis == k) ru.pacis = 0;
    else if (k && ru.mic == MIC_PA && !ru.emer && sup) { ru.pacis = k; if (k != 1) lvs(lv_call, lvg(lv_call) + 1); }
    if (ru.mic != MIC_PA || ru.emer || !live) ru.pacis = 0;
    ru.pa = ru.pacis == 1; }
  if (in.chime.edge() && (S.el.dc_any() || (!u && pa_relay())) && pa_amp()) lvs(lv_chime, lvg(lv_chime) + 1);

  const Ctl Lk[4] = {u ? ARCDU2_L1 : ARCDU1_L1, u ? ARCDU2_L2 : ARCDU1_L2, u ? ARCDU2_L3 : ARCDU1_L3, u ? ARCDU2_L4 : ARCDU1_L4};
  const Ctl Rk[4] = {u ? ARCDU2_R1 : ARCDU1_R1, u ? ARCDU2_R2 : ARCDU1_R2, u ? ARCDU2_R3 : ARCDU1_R3, u ? ARCDU2_R4 : ARCDU1_R4};
  const Ctl kOut = u ? ARCDU2_OUTER : ARCDU1_OUTER, kIn = u ? ARCDU2_INNER : ARCDU1_INNER;
  if (!pwr) {   // dark: drain the inputs; the next power-up starts on radio page 1/2 with nothing selected
    enc(kOut); enc(kIn);
    RV.r4_hold[u] = 0; r4_down[u] = false; ru.dim_t = 0; was_pwr[u] = false;
    ru.pg = PG_MAIN1; ru.sel = ru.exp_line = -1;
    return;
  }
  was_pwr[u] = true;
  if (ru.pg == PG_CDS && !cds_allowed()) go(u, PG_MAIN1);          // left by itself when the aircraft moves / flies
  for (int i = 0; i < 4; i++) { if (edge(Lk[i])) lsk(u, i); if (i < 3 && edge(Rk[i])) lsk(u, 4 + i); }
  // R4: ATC section on every radio page; held 2 s = SBY <-> ON ALT
  if (ru.pg == PG_CDS) { if (edge(Rk[3])) lsk(u, 7); r4_down[u] = false; RV.r4_hold[u] = 0; }
  else {
    const bool d = on(Rk[3]);
    if (d) {
      RV.r4_hold[u] += dt();
      if (RV.r4_hold[u] >= 2 && r4_down[u]) { xpdr_toggle_on(); r4_down[u] = false; }   // fires once per hold
      if (edge(Rk[3])) r4_down[u] = true;
    } else {
      if (r4_down[u] && RV.r4_hold[u] > 0) select_or_swap(u, RS_ATC);
      r4_down[u] = false; RV.r4_hold[u] = 0;
    }
  }
  const bool cds = ru.pg == PG_CDS;
  // ---- function keys
  if (in.maint.edge() && cds_allowed()) { cds_open(u); ru.dim_t = 0; go(u, PG_CDS); }
  if (in.prev.edge() && cds) cds_prev(u);
  if (in.next.edge() && cds) cds_next(u);
  if (in.dimrtn.edge()) {
    if (cds) go(u, PG_MAIN1);                                     // RTN: radio page 1/2
    else ru.dim_t = ru.dim_t > 0 ? 0 : DIM_SHOW_S;               // DIM (a second press takes DIM/BRT away: estimate)
  }
  if (!cds) {
    if (edge(u ? ARCDU2_COM1 : ARCDU1_COM1)) { go(u, PG_MAIN1); if (can_tune(u, RS_VHF1 + u)) { ru.sel = RS_VHF1 + u; ru.sel_t = SEL_S; } }
    if (edge(u ? ARCDU2_NAV1 : ARCDU1_NAV1)) { go(u, PG_MAIN1); if (can_tune(u, RS_VOR1 + u)) { ru.sel = RS_VOR1 + u; ru.sel_t = SEL_S; } }
    if (edge(u ? ARCDU2_MENU : ARCDU1_MENU)) go(u, ru.pg == PG_MAIN1 ? PG_MAIN2 : PG_MAIN1);
    if (in.exp.edge() && (ru.pg == PG_MAIN1 || ru.pg == PG_MAIN2) && ru.sel >= 0) { ru.sel_t = SEL_S; go(u, exp_page(ru.sel), ru.sel); }
    if (edge(u ? ARCDU2_SWAP : ARCDU1_SWAP) && ru.sel >= 0) { if (ru.sel == RS_ATC) xpdr_swap(); else if (can_tune(u, ru.sel)) rad_swap(ru.sel); }
    if (in.ch.edge() && ru.sel >= 0 && ru.sel < RS_NSEC && ru.pg != PG_CHAN) RV.chan_mode[ru.sel] = !RV.chan_mode[ru.sel];
    if (in.dmeh.edge()) {
      const int r = ru.sel == RS_VOR1 ? 0 : ru.sel == RS_VOR2 ? 1 : (ru.exp == RS_VOR2 && ru.pg == PG_EXP_VOR) ? 1 : (ru.exp == RS_VOR1 && ru.pg == PG_EXP_VOR) ? 0 : u;
      nav_dme_hold_toggle(r);
      const int s = RS_VOR1 + r;                                  // held: the knobs go straight to the active frequency, so its window opens
      if (NAUX.dme_hold[r] && can_tune(u, s) && sec_shown(ru, s)) { ru.sel = s; ru.sel_t = SEL_S; }
    }
  }
  k_yatc[u].upd();
  if (in.atcid.edge() || k_yatc[u].edge()) xpdr_ident();
  // knobs: DIM/BRT shown = brightness, a highlighted channel = its frequency, else the selected section (standby line inverse)
  enc_even(kOut, ru.dim_t > 0); enc_even(kIn, ru.dim_t > 0);
  const int o = enc(kOut), i = enc(kIn);
  if (o || i) {
    ru.sel_t = SEL_S;
    if (ru.pg == PG_CDS) {
    } else if (ru.dim_t > 0) {
      ru.brt = clamp(std::round((ru.brt + 0.10 * o + 0.05 * i) * 20) / 20, 0.1, 1); ru.dim_t = DIM_SHOW_S;
    } else if (ru.pg == PG_CHAN && ru.sel != RS_ATC) {
      if (ru.exp >= 0 && ru.exp < RS_NSEC && ru.exp_line >= 0) rad_step_hz(ru.exp, &RV.chan[ru.exp][ru.exp_line], o, i);
    } else if (ru.sel == RS_ATC) xpdr_tune(o, i);
    else if (can_tune(u, ru.sel)) rad_tune(ru.sel, o, i);
  }
  if (ru.dim_t > 0) ru.dim_t = std::fmax(0, ru.dim_t - dt());
  if (ru.sel_t > 0) { ru.sel_t = std::fmax(0, ru.sel_t - dt()); if (ru.sel_t <= 0) { ru.sel = ru.exp_line = -1; dh8::g::cache_touch(); } }
  if (ru.sel >= 0 && !can_tune(u, ru.sel) && ru.sel != RS_ATC) ru.sel = -1;
  if ((ru.pg == PG_CHAN || is_exp(ru.pg)) && ru.exp != RS_ATC && !can_tune(u, ru.exp)) go(u, PG_MAIN1);   // its radio failed or the unit was switched off
}

static void init() {
  for (int u = 0; u < 2; u++)
    for (int v = 0; v < VS_N; v++) {
      std::snprintf(names[u][v][0], 40, "DH8D_ARCDU%d_VOL_%s_INC", u + 1, VN[v]);
      std::snprintf(names[u][v][1], 40, "DH8D_ARCDU%d_VOL_%s_PUSH", u + 1, VN[v]);
      IN[u].vol[v] = RawEnc{names[u][v][0], names[u][v][1]};
    }
  lv_mask[0] = lv("DH8D_AUD_MASK_MIC1"); lv_mask[1] = lv("DH8D_AUD_MASK_MIC2"); lv_hot[0] = lv("DH8D_AUD_HOT_MIC1"); lv_hot[1] = lv("DH8D_AUD_HOT_MIC2");
  lv_int_live = lv("DH8D_AUD_INT_LIVE"); lv_selcal = lv("DH8D_SND_SELCAL");
  lv_chime = lv("DH8D_SND_CABIN_CHIME"); lv_call = lv("DH8D_SND_CABIN_CALL"); lv_paemer = lv("DH8D_PA_EMER"); lv_pa = lv("DH8D_PA_ACTIVE");
  static const char *const O[2][4] = {{"DH8D_ARCDU1_PG", "DH8D_ARCDU1_SEL", "DH8D_ARCDU1_BRT", "DH8D_ARCDU1_DIM"}, {"DH8D_ARCDU2_PG", "DH8D_ARCDU2_SEL", "DH8D_ARCDU2_BRT", "DH8D_ARCDU2_DIM"}};
  for (int u = 0; u < 2; u++) for (int i = 0; i < 4; i++) lv_out[u][i] = lv(O[u][i]);
  lv_conf[0] = lv("DH8D_FAIL_ARCDU1_CONF"); lv_conf[1] = lv("DH8D_FAIL_ARCDU2_CONF");
  lv_cabpa = lv("DH8D_CAB_PA"); lv_cabcall = lv("DH8D_CAB_CALL_FD");
  lv_pac[0] = lv("DH8D_ARCDU1_PACIS"); lv_pac[1] = lv("DH8D_ARCDU2_PACIS");
  lv_auto[0] = lv("DH8D_FMS_TUNED_NAV1"); lv_auto[1] = lv("DH8D_FMS_TUNED_NAV2"); lv_ftoff[0] = lv("DH8D_FMS_TUNE_OFF1"); lv_ftoff[1] = lv("DH8D_FMS_TUNE_OFF2");
}

}  // namespace dh8d
namespace dh8 { namespace avx { namespace fms { int &dl_waiting(); } } }   // messages not yet acknowledged (fms_dl.cpp)
namespace dh8d {
// Datalink message: CALL AUX 1 on both units and one SELCAL chime per message until it is acknowledged in the FMS. Nothing is shown
// or heard during take-off and landing (roll above 60 kt, below 400 ft: estimate); what came in meanwhile is announced afterwards.
static void datalink_call() {
  static int told = 0; static double chime_t = 0;
  const int n = dh8::avx::fms::dl_waiting();
  const bool quiet = S.on_ground ? S.ias > 60 : S.ra < 400;
  if (n < told) told = n;
  const bool on = n > 0 && !quiet && (RV.u[0].mode || RV.u[1].mode);   // no unit alive: nothing to show or hear
  if (on && n > told) { told = n; chime_t = 1; lvs(lv_selcal, 1); }
  if (on != RV.call_aux) { RV.call_aux = on; dh8::g::cache_touch(); }
  if (chime_t > 0 && (chime_t -= dt()) <= 0) lvs(lv_selcal, 0);   // written at its start and end only: others may ring it too
}
#if defined(DH8D_EFB_SMOKE)
extern "C" __attribute__((export_name("dh8darc_smoke_unread"))) void dh8darc_smoke_unread(int n) { dh8::avx::fms::dl_waiting() = n; }
#endif

static void update() {
  unit(0); unit(1); datalink_call();
  for (int u = 0; u < 2; u++) {   // legacy view fields
    RadioUnit &ru = RV.u[u];
    const int s = ru.sel;
    ru.row = s == RS_VHF1 || s == RS_VHF2 || s == RS_VHF3 ? 0 : s == RS_VOR1 || s == RS_VOR2 ? 1 : s == RS_ADF1 || s == RS_ADF2 ? 2 : 3;
    ru.right = s == RS_VHF2 || s == RS_VOR2 || s == RS_ADF2 || s == RS_ATC;
    ru.page = ru.pg == PG_MAIN2 ? 1 : 0;
    lvs(lv_pac[u], ru.pacis);
    lvs(lv_out[u][0], ru.pg); lvs(lv_out[u][1], ru.sel); lvs(lv_out[u][2], ru.brt); lvs(lv_out[u][3], ru.dim_t > 0 ? 1 : 0);
    // FMS auto tune: the FMS leaves a mark when it has set the receiver (fms_lnav.cpp appr_tune); AUTO shows for 2 s (the time
    // until the receiver confirms the frequency: estimate)
    if (tune_t[u] > 0) { if (S.di.cdu_pwr[0] || S.di.cdu_pwr[1] || !RV.fms_tune[u]) tune_t[u] = 0; else if ((tune_t[u] -= dt()) <= 0) RV.fms_tune[u] = false; }
    lvs(lv_ftoff[u], RV.fms_tune[u] ? 0 : 1);
    if (lvg(lv_auto[u]) > 0.5) { lvs(lv_auto[u], 0); RV.auto_t[u] = 2; }
    if (RV.auto_t[u] > 0) RV.auto_t[u] = std::fmax(0, RV.auto_t[u] - dt());
  }
  { const double t = dt(); bool bl = false;
    for (double &f : RV.flash_t) if (f > 0) { f = std::fmax(0, f - t); bl = true; }
    for (double &q : RV.sql_t) if (q > 0) { q = std::fmax(0, q - t); if (q <= 0) dh8::g::cache_touch(); }
    for (int r = 0; r < 2; r++) {   // ADF test: the bearing parks (nav.cpp), then OK for 5 s; a receiver that dies meanwhile shows FAIL
      if (RV.adf_ok_t[r] > 0) { RV.adf_ok_t[r] = std::fmax(0, RV.adf_ok_t[r] - t); if (RV.adf_ok_t[r] <= 0) dh8::g::cache_touch(); }
      if (RV.adf_test_t[r] > 0) { RV.adf_test_t[r] = std::fmax(0, RV.adf_test_t[r] - t); if (RV.adf_test_t[r] <= 0) { RV.adf_ok_t[r] = 5; dh8::g::cache_touch(); } }
      if (!RV.rad_ok[RS_ADF1 + r]) RV.adf_test_t[r] = RV.adf_ok_t[r] = 0;
      NAUX.adf_test[r] = RV.adf_test_t[r] > 0;
    }
    const bool off = bl && std::fmod(now(), 1.0) >= 0.5; if (off != RV.flash_off) { RV.flash_off = off; dh8::g::cache_touch(); } }
  RV.pa_emer = RV.u[0].pacis == 3 || RV.u[1].pacis == 3;
  // key segments: the same on both units, also for a PA or a call of the cabin crew; EMER flashes and suspends CALL; a unit on EMER audio shows none
  { const int cc = (int)std::lround(lvg(lv_cabcall)), m0 = RV.u[0].pacis, m1 = RV.u[1].pacis;
    const bool em = RV.pa_emer || cc == 2, sg[3] = {m0 == 1 || m1 == 1 || lvg(lv_cabpa) > 0.5, !em && (m0 == 2 || m1 == 2 || cc == 1), em && std::fmod(now(), 0.8) < 0.45};
    static const Ctl kl[2][3] = {{ARCDU1_PA, ARCDU1_CALL, ARCDU1_PAEMER}, {ARCDU2_PA, ARCDU2_CALL, ARCDU2_PAEMER}};   // lights of the control table: written by lamp() only
    for (int u = 0; u < 2; u++) for (int i = 0; i < 3; i++) lamp(kl[u][i], sg[i] && RV.u[u].on && !RV.u[u].emer ? 1 : 0); }
  lvs(lv_paemer, RV.pa_emer); lvs(lv_pa, (RV.u[0].pa || RV.u[1].pa) && pa_amp());
  lvs(lv_int_live, RV.u[0].hot_mic || RV.u[1].hot_mic ? 1 : 0);   // flight interphone open (crew talk without PTT)
}

// ---- state slots (keep.h)
DH8D_KEEP(arcdu) { KEEP(was_pwr); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(arcdu, ::dh8d::O_RADIO - 1, ::dh8d::init, ::dh8d::update)
