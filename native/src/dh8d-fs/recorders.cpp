#include "rec.h"
#include "keep.h"
#include "sys.h"
#include "cb.h"
#include "dh8d_radio.h"

namespace dh8d {

Rec REC;

static int lv_fail = -1, lv_run = -1, lv_test = -1, lv_ev = -1, lv_cvr = -1, lv_cvr_ok = -1, lv_cvr_er = -1, lv_cvr_tone = -1;
static int lv_cvr_ers = -1, lv_elt = -1, lv_elt_snd = -1, lv_cvr_st = -1, lv_fail_cvr = -1;
static AV a_park{"BRAKE PARKING POSITION", "bool", 0}, a_gx{"ACCELERATION BODY Z", "feet per second squared", 0};
static double cvr_test_t = -1, erase_t = 0, erase_run = -1, erase_tone_t = 0, elt_t = 0, elt_rt = 0;
static int lv_fail_elt = -1;
static bool erase_done = false;

static void init() {
  lv_fail = lv("DH8D_FAIL_FDR"); lv_run = lv("DH8D_FDR_RUN"); lv_test = lv("DH8D_FDR_TEST"); lv_ev = lv("DH8D_FDR_EVENTS");
  lv_cvr = lv("DH8D_CVR_RUN"); lv_cvr_ok = lv("DH8D_CVR_TEST_OK"); lv_cvr_er = lv("DH8D_CVR_ERASED"); lv_cvr_tone = lv("DH8D_SND_CVR_TONE");
  lv_cvr_ers = lv("DH8D_SND_CVR_ERASE"); lv_elt = lv("DH8D_ELT_TX"); lv_elt_snd = lv("DH8D_SND_ELT");
  lv_cvr_st = lv("DH8D_CVR_STATUS"); lv_fail_cvr = lv("DH8D_FAIL_CVR"); lv_fail_elt = lv("DH8D_FAIL_ELT");
}

static void update() {
  const double t = dt();
  const bool ess = S.el.v_l_ess > 18 || S.el.v_r_ess > 18;
  const bool gnd = S.on_ground;

  // ---------------------------------------------------------------- flight data recorder
  REC.fdr_pwr = ess;
  REC.fdr_fail = lvg(lv_fail) > 0.5;
  REC.fdr_test = on(FDR_TEST) && ess && gnd;
  const bool acol = std::lround(ctl(LT_ACOL)) != 0;
  REC.fdr_run = ess && eqp(EQ_FDR) && !REC.fdr_fail && (acol || !gnd || (S.en.running[0] && S.en.running[1]) || REC.fdr_test);
  REC.fdr_caut = ess && !REC.fdr_run;
  if (edge(ENG_EVENT) && ess && !REC.fdr_fail) { REC.events++; dh8::log("dh8d: EVENT marker %d stored (t %.0f s)", REC.events, now()); }
  lvs(lv_run, REC.fdr_run ? 1 : 0); lvs(lv_test, REC.fdr_test ? 1 : 0); lvs(lv_ev, REC.events);

  // ---------------------------------------------------------------- cockpit voice recorder
  const bool cvr = cbp(CB_CVR), cvr_bad = lvg(lv_fail_cvr) > 0.5;   // own breaker
  REC.cvr_run = cvr && !cvr_bad;
  { static int lv_qar = -2; if (lv_qar == -2) lv_qar = lv("DH8D_QAR_RUN"); lvs(lv_qar, cbp(CB_QAR) && REC.fdr_run ? 1 : 0); }   // quick access recorder: with the FDR data
  // self test: 1.5 s, then the tone for 2 s and the light for 1 s; one test per push
  if (!REC.cvr_run) cvr_test_t = -1;
  else if (edge(CVR_TEST) && cvr_test_t < 0) cvr_test_t = 0;
  else if (cvr_test_t >= 0 && (cvr_test_t += t) > 3.5) cvr_test_t = -1;
  REC.cvr_test = cvr_test_t >= 0;
  REC.cvr_test_ok = cvr_test_t > 1.5;
  lvs(lv_cvr_st, cvr && (cvr_bad || (cvr_test_t > 1.5 && cvr_test_t <= 2.5)) ? 1 : 0);
  // erase: ground and parking brake, pushed for 0.5 s; one erase per push, finished after 4 s
  const bool erase_ok = on(CVR_ERASE) && REC.cvr_run && gnd && a_park.get() > 0.5;
  erase_t = erase_ok ? erase_t + t : 0;
  if (!on(CVR_ERASE)) erase_done = false;
  if (erase_t >= 0.5 && !erase_done) { erase_done = true; erase_run = 0; }
  if (erase_run >= 0 && (erase_run += t) >= 4) { erase_run = -1; REC.cvr_erased++; erase_tone_t = 1.5; dh8::log("dh8d: CVR erased"); }
  erase_tone_t = std::fmax(0, erase_tone_t - t);
  lvs(lv_cvr, REC.cvr_run ? 1 : 0); lvs(lv_cvr_ok, REC.cvr_test_ok ? 1 : 0); lvs(lv_cvr_er, REC.cvr_erased);
  lvs(lv_cvr_tone, REC.cvr_test_ok ? 1 : 0); lvs(lv_cvr_ers, erase_tone_t > 0 ? 1 : 0);

  // ---------------------------------------------------------------- emergency locator transmitter
  const bool elt_p = !cb_off(CB_ELT);                               // the panel (remote switch and light); the beacon has its own battery
  const int elt_sw = elt_p ? (int)std::lround(ctl(ELT)) : 0;         // 0 ARM, 1 ON, 2 RESET & TEST
  const bool sw_on = elt_sw == 1, elt_bad = lvg(lv_fail_elt) > 0.5;
  elt_rt = elt_sw == 2 ? elt_rt + t : 0;                            // time held at RESET & TEST
  if (elt_sw == 2) REC.elt_auto = false;
  if (elt_sw == 0 && now() > 10) {                                  // armed: G switch (not during the first seconds of a load)
    const double g = -a_gx.get() / 32.174;                          // deceleration along the aircraft
    if (g > 6.0) { if (!REC.elt_auto) dh8::log("dh8d: ELT inertia switch (%.1f g)", g); REC.elt_auto = true; }
  }
  REC.elt_tx = (sw_on || REC.elt_auto) && !elt_bad;
  elt_t = REC.elt_tx ? elt_t + t : 0;
  double heard = 0;                                                 // the sweep tone on any VHF receiver tuned to 121.5
  if (REC.elt_tx && ess) {
    const double f[3] = {RV.com_a[0], RV.com_a[1], RV.com3_a};
    const int src[3] = {VS_VHF1, VS_VHF2, VS_VHF3};
    for (int i = 0; i < 3; i++)
      if (std::fabs(f[i] - 121500000.0) < 3000)
        for (int u = 0; u < 2; u++) if (RV.u[u].on && RV.vol_on[u][src[i]]) heard = std::fmax(heard, RV.vol[u][src[i]]);
  }
  lvs(lv_elt, REC.elt_tx ? 1 : 0);
  {   // transmit light L:DH8D_ELT_LT: the switch's lamp when the spec gives ELT one (cwp.cpp publishes it, unpowered
      // too), written here directly otherwise
    static int lv_elt_lt = -2; if (lv_elt_lt == -2) lv_elt_lt = lv("DH8D_ELT_LT");
    // (flash lengths are estimates)
    const bool test = elt_rt >= 3 && (elt_bad ? elt_rt < 6 && std::fmod(elt_rt - 3, 0.4) < 0.2 : elt_rt < 4.5);
    const double v = elt_p && (test || (REC.elt_tx && std::fmod(elt_t, 4) < 0.35)) ? 1 : 0;
    lamp(ELT, v);
    if (!kCtl[ELT].lamp) lvs(lv_elt_lt, v);
  }
  lvs(lv_elt_snd, heard);
}

// ---- state slots (keep.h)
DH8D_KEEP(recorders) { KEEP(REC.events, REC.cvr_erased); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(recorders, ::dh8d::O_LIGHTS + 2, ::dh8d::init, ::dh8d::update)
