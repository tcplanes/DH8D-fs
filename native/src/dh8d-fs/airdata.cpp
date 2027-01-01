#include "dh8d.h"
#include "keep.h"
#include "ahrs.h"
#include "sys.h"
#include "cb.h"
#include "warn.h"
#include <cmath>
#include <cstdio>

namespace dh8d {

int adc_unit(int side) { const int k = (int)std::lround(ctl(ADC_SRC1)); return k == 1 ? side : k == 0 ? 0 : 1; }
int ahrs_unit(int side) { const int k = (int)std::lround(ctl(ATT_HDG_SRC1)); return k == 1 ? side : k == 0 ? 0 : 1; }

static AV a_alt1{"INDICATED ALTITUDE", "feet", 1}, a_alt0{"INDICATED ALTITUDE", "feet", 0}, a_kohl1{"KOHLSMAN SETTING MB", "millibars", 1};
enum { E_IAS, E_ALT, E_PITCH, E_BANK, E_HDG, E_N };
static const char *const kHook[E_N] = {"DH8D_FAIL_IAS_MISMATCH", "DH8D_FAIL_ALT_MISMATCH", "DH8D_FAIL_PITCH_MISMATCH", "DH8D_FAIL_ROLL_MISMATCH", "DH8D_FAIL_HDG_MISMATCH"};
static const double kErr[E_N] = {-22, 300, 5, 7, 12}, kTc[E_N] = {6, 6, 2, 2, 3}, kLim[E_N] = {10, 0, 3, 3, 8}, kHold[E_N] = {2, 2, 1, 1, 1};
static int lv_h[E_N], lv_ias[3], lv_alt[2], lv_ah[2][3], unit[E_N];
static int lv_strike, lv_isol, lv_isol_lt, lv_norm_lt, lv_lost, lv_isi[2];
static bool was[E_N];
static double err[2][E_N], mis_t[E_N];

// altitude change when the setting goes from `from` to `to` hPa (standard atmosphere)
double baro_ft(double from, double to) { return 145442 * (std::pow(to / 1013.25, 0.190263) - std::pow(from / 1013.25, 0.190263)); }
double alt_at(double mb) {   // indicated altitude with the setting mb, without the error of an air data computer
  const double z = a_alt0.get(), a1 = a_alt1.get(), k = a_kohl1.get();
  const bool bad = !(std::fabs(a1 - z) <= 2000) || (a1 == 0 && std::fabs(z) > 50);
  const double b1 = k > 800 && k < 1100 ? k : S.ap.baro[0] > 700 ? S.ap.baro[0] : 1013.25, b = mb > 700 && mb < 1101 ? mb : b1;
  return (bad ? z : a1) + (std::fabs(b - b1) > 0.04 ? baro_ft(b1, b) : 0);
}
double adc_alt(int unit) { return alt_at(S.ap.baro[unit]) + SX.adc_alt_err[unit]; }
double side_alt(int side) { return adc_alt(adc_unit(side)); }

static void init() {
  char n[32];
  for (int k = 0; k < E_N; k++) { lv_h[k] = lv(kHook[k]); was[k] = false; mis_t[k] = 0; err[0][k] = err[1][k] = 0; }
  for (int i = 0; i < 3; i++) { std::snprintf(n, sizeof n, "DH8D_ADC%d_IAS", i + 1); lv_ias[i] = lv(n); }
  lv_strike = lv("DH8D_FAIL_PITOT_STRIKE"); lv_isol = lv("DH8D_PITOT_ISOL"); lv_isol_lt = lv("DH8D_LT_PITOT_ISOL"); lv_norm_lt = lv("DH8D_LT2_PITOT_ISOL"); lv_lost = lv("DH8D_AIR_DATA_LOST");
  lv_isi[0] = lv("DH8D_FAIL_ISI_IAS"); lv_isi[1] = lv("DH8D_FAIL_ISI_ALT");
  static const char *const kA[3] = {"PITCH", "BANK", "HDG"};
  for (int i = 0; i < 2; i++) {
    std::snprintf(n, sizeof n, "DH8D_ADC%d_ALT", i + 1); lv_alt[i] = lv(n);
    for (int k = 0; k < 3; k++) { std::snprintf(n, sizeof n, "DH8D_AHRS%d_%s", i + 1, kA[k]); lv_ah[i][k] = lv(n); }
  }
}

static void isolation() {
  const bool ess = cbp(CB_PS_ISOL), hit = lvg(lv_strike) > 0.5, shut = on(PITOT_ISOL) && ess;
  SX.probe_lost[0] = hit && !shut; SX.probe_lost[1] = SX.probe_lost[2] = hit;
  for (int id : lv_isi) lv_force(id, hit ? 1 : 0);
  lamp(PITOT_ISOL, shut ? 1 : 0); lamp2(PITOT_ISOL, ess && !shut ? 1 : 0);   // ISOL amber, NORM green
  lvs(lv_lost, SX.probe_lost[0] + 2 * SX.probe_lost[1] + 4 * SX.probe_lost[2]);
}

static double wr180(double a) { return a - 360 * std::floor((a + 180) / 360); }

static void update() {
  const double t = dt();
  isolation();
  for (int k = 0; k < E_N; k++) {
    const double h = lvg(lv_h[k]); const bool f = h > 0.5;
    if (f && !was[k]) { unit[k] = h > 2.5 ? 1 : h > 1.5 ? 0 : (int)std::fmod(now() * 7, 2.0);
      dh8::log("dh8d: %s unit %d reads wrong", kHook[k] + 8, unit[k] + 1); }
    was[k] = f;
    for (int i = 0; i < 2; i++) { err[i][k] = lag(err[i][k], f && unit[k] == i ? kErr[k] : 0, kTc[k], t); if (!f && std::fabs(err[i][k]) < 0.05) err[i][k] = 0; }
  }
  for (int i = 0; i < 2; i++) {
    SX.adc_ias[i] = std::fmax(0, SX.adc_ias[i] + (SX.adc_ias[i] > 40 ? err[i][E_IAS] : 0));
    SX.adc_alt_err[i] = err[i][E_ALT];
    for (int k = 0; k < 3; k++) SX.ahrs_err[i][k] = err[i][E_PITCH + k] + AH[i].err[k];
    lvs(lv_alt[i], std::round(adc_alt(i)));
    lvs(lv_ah[i][0], std::round((S.pitch + SX.ahrs_err[i][0]) * 10) / 10); lvs(lv_ah[i][1], std::round((S.bank + SX.ahrs_err[i][1]) * 10) / 10);
    double hd = std::fmod(S.hdg_m + SX.ahrs_err[i][2] + 360, 360); lvs(lv_ah[i][2], std::round(hd * 10) / 10);
  }
  for (int i = 0; i < 3; i++) lvs(lv_ias[i], std::round(SX.adc_ias[i] * 10) / 10);
  // comparators: unit 1 against unit 2 (altitude without the two barometric settings, so a different setting is no failure)
  const double d[E_N] = {S.on_ground ? 0 : SX.adc_ias[0] - SX.adc_ias[1], SX.adc_alt_err[0] - SX.adc_alt_err[1], SX.ahrs_err[0][0] - SX.ahrs_err[1][0],
                         SX.ahrs_err[0][1] - SX.ahrs_err[1][1], wr180(SX.ahrs_err[0][2] - SX.ahrs_err[1][2])};
  const double z_lim = 60 + 120 * clamp(alt_at(1013.25) / 27000, 0, 1);
  for (int k = 0; k < E_N; k++) { mis_t[k] = std::fabs(d[k]) > (k == E_ALT ? z_lim : kLim[k]) ? mis_t[k] + t : 0; SX.sens_mis[k] = mis_t[k] > kHold[k]; }
  { static double sp_t = 0; sp_t = std::fabs(d[E_IAS]) > 17 ? sp_t + t : 0; SX.ias_split = sp_t > kHold[E_IAS]; }   // the message comes at 10 kt, the flight control computers give up at 17 kt
}

// ---- state slots (keep.h)
DH8D_KEEP(airdata) { KEEP(was, err, mis_t); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(airdata, ::dh8d::O_ICE + 1, ::dh8d::init, ::dh8d::update)
