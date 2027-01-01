#include "dh8d.h"
#include "keep.h"
#include "nav.h"
#include "cb.h"

namespace dh8d {

NavSrc NS[2], NDS[2], RX[4];
FmsView FMSV;
NavAux NAUX;

static AV a_has[2] = {{"NAV HAS NAV", "bool", 1}, {"NAV HAS NAV", "bool", 2}};
static AV a_loc[2] = {{"NAV HAS LOCALIZER", "bool", 1}, {"NAV HAS LOCALIZER", "bool", 2}};
static AV a_hgs[2] = {{"NAV HAS GLIDE SLOPE", "bool", 1}, {"NAV HAS GLIDE SLOPE", "bool", 2}};
static AV a_cdi[2] = {{"NAV CDI", "number", 1}, {"NAV CDI", "number", 2}};
static AV a_gsi[2] = {{"NAV GSI", "number", 1}, {"NAV GSI", "number", 2}};
static AV a_tf[2] = {{"NAV TOFROM", "enum", 1}, {"NAV TOFROM", "enum", 2}};
static AV a_hdme[2] = {{"NAV HAS DME", "bool", 1}, {"NAV HAS DME", "bool", 2}};
static AV a_dme[2] = {{"NAV DME", "nautical miles", 1}, {"NAV DME", "nautical miles", 2}};
static AV a_rad[2] = {{"NAV RADIAL", "degrees", 1}, {"NAV RADIAL", "degrees", 2}};
static AV a_frq[2] = {{"NAV ACTIVE FREQUENCY", "MHz", 1}, {"NAV ACTIVE FREQUENCY", "MHz", 2}};
static AV a_obs[2] = {{"NAV OBS", "degrees", 1}, {"NAV OBS", "degrees", 2}};
static AV a_adf[2] = {{"ADF RADIAL", "degrees", 1}, {"ADF RADIAL", "degrees", 2}};
static AV a_adfs[2] = {{"ADF SIGNAL", "number", 1}, {"ADF SIGNAL", "number", 2}};
static AV a_mkr{"MARKER BEACON STATE", "enum", 0};
static AV a_lat{"PLANE LATITUDE", "degrees", 0}, a_lon{"PLANE LONGITUDE", "degrees", 0}, a_var{"MAGVAR", "degrees", 0};

static double held_lat[2], held_lon[2];
static double k_mkr = -1;

static double wrap360(double a) { a = std::fmod(a, 360); return a < 0 ? a + 360 : a; }
static const double D2R = 0.017453292519943295;
static double dist_nm(double la1, double lo1, double la2, double lo2) {
  const double p1 = la1 * D2R, p2 = la2 * D2R, dp = p2 - p1, dl = (lo2 - lo1) * D2R;
  const double a = std::sin(dp / 2) * std::sin(dp / 2) + std::cos(p1) * std::cos(p2) * std::sin(dl / 2) * std::sin(dl / 2);
  return 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a)) * 3440.065;
}

void nav_dme_hold_toggle(int r) {
  if (r < 0 || r > 1) return;
  if (NAUX.dme_hold[r]) { NAUX.dme_hold[r] = false; return; }
  if (a_hdme[r].get() < 0.5) return;   // nothing received: nothing to hold
  // station = aircraft position moved back along the radial (radial = magnetic bearing FROM the station)
  const double d = a_dme[r].get(), brg = wrap360(a_rad[r].get() + a_var.get()) + 180;
  const double la = a_lat.get() * D2R, lo = a_lon.get() * D2R, dr = d / 3440.065, b = brg * D2R;
  const double la2 = std::asin(std::sin(la) * std::cos(dr) + std::cos(la) * std::sin(dr) * std::cos(b));
  const double lo2 = lo + std::atan2(std::sin(b) * std::sin(dr) * std::cos(la), std::cos(dr) - std::sin(la) * std::sin(la2));
  held_lat[r] = la2 / D2R; held_lon[r] = lo2 / D2R;
  NAUX.dme_hold[r] = true; NAUX.dme_hold_mhz[r] = a_frq[r].get();
}
void nav_mkr_test() { NAUX.mkr_test_t = 3; }
void nav_mkr_sense(bool hi) { NAUX.mkr_hi = hi; }

static void receiver(int r, bool pwr) {
  NavSrc &n = RX[r];
  n.rx = r;
  n.freq_mhz = a_frq[r].get();
  const bool has = pwr && a_has[r].get() > 0.5;
  const bool loc = has && a_loc[r].get() > 0.5;
  n.kind = !has ? NK_NONE : loc ? NK_LOC : NK_VOR;
  n.valid = has;
  n.full_scale_deg = loc ? 2.5 : 10;
  n.dev = has ? clamp(a_cdi[r].get() / 127.0, -1.0, 1.0) : 0;
  n.crs = a_obs[r].get();
  n.tofrom = has ? (int)a_tf[r].get() : 0;
  n.gs_valid = loc && a_hgs[r].get() > 0.5;
  // ours is + = needle up = below it.
  n.gs_dev = n.gs_valid ? clamp(-a_gsi[r].get() / 119.0, -1.0, 1.0) : 0;
  n.dme_hold = NAUX.dme_hold[r];
  const bool dp = pwr && !(cb_off(CB_DME1) && cb_off(CB_DME2));   // with one DME lost both sides use the other one
  if (n.dme_hold) { n.dme_valid = dp; n.dme_nm = dist_nm(a_lat.get(), a_lon.get(), held_lat[r], held_lon[r]); }
  else { n.dme_valid = dp && a_hdme[r].get() > 0.5; n.dme_nm = n.dme_valid ? a_dme[r].get() : 0; }
}

static NavSrc NDF[2];
static void fms_src(int f, NavSrc &n, const FmsView &FMSV) {
  n.rx = 2 + f;
  n.kind = NK_FMS;
  n.valid = FMSV.on && FMSV.lnav_valid;
  const double fs = FMSV.fs_nm > 0 ? FMSV.fs_nm : 5;
  n.dev = n.valid ? clamp(-FMSV.hsi_xtk_nm / fs, -1.0, 1.0) : 0;   // display only: LNAV is flown on FMSV.roll_cmd
  n.crs = FMSV.hsi_dtk; n.tofrom = n.valid ? 1 : 0;
  n.gs_valid = n.valid && FMSV.vnav_valid;
  n.gs_dev = n.gs_valid ? clamp(-FMSV.vdev_ft / 500.0, -1.0, 1.0) : 0;   // VNAV pointer: full scale 500 ft
  n.dme_valid = n.valid; n.dme_nm = FMSV.dist_nm; n.dme_hold = false;
  n.freq_mhz = 0; n.full_scale_deg = 0;
}

static void update() {
  const bool pwr1 = eqp(EQ_NAV1), pwr2 = eqp(EQ_NAV2);
  receiver(0, pwr1); receiver(1, pwr2);
  { static double pf[2] = {-1, -1}; static int pk[2] = {-1, -1}; static double hold_t[2] = {0, 0}; static int n_l = 0;
    for (int r = 0; r < 2; r++) {
      const int k = (a_has[r].get() > 0.5 ? 1 : 0) | (a_loc[r].get() > 0.5 ? 2 : 0) | (a_hgs[r].get() > 0.5 ? 4 : 0) | (a_hdme[r].get() > 0.5 ? 8 : 0) | ((r ? pwr2 : pwr1) ? 16 : 0);
      const double f = a_frq[r].get();
      if (std::fabs(f - pf[r]) < 0.001 && k == pk[r]) { hold_t[r] = 0; continue; }
      if ((hold_t[r] += dt()) < 2 || n_l >= 300) continue;
      hold_t[r] = 0; pf[r] = f; pk[r] = k; n_l++;
      dh8::log("dh8d: NAV%d %.2f MHz: signal %d LOC %d GS %d DME %d, our power %d", r + 1, f, k & 1, k >> 1 & 1, k >> 2 & 1, k >> 3 & 1, k >> 4 & 1);
    } }
  // The coupled one is the same view as FMSV (bridge.cpp).
  fms_src(0, RX[2], FMSVN[0]); fms_src(1, RX[3], FMSVN[1]);
  fms_src(0, NDF[0], FMSVN[0]); fms_src(1, NDF[1], FMSVN[1]);
  for (int s = 0; s < 2; s++) {
    int src = S.ap.nav_src[s];
    if (src < 0 || src > 3) src = 0;
    NS[s] = RX[src];
    NDS[s] = S.di.nd_ils[s] ? RX[s] : NDF[s];   // ND: on-side FMS, on-side VOR/ILS while the FORMAT ILS latch is set
  }
  // ADF: relative bearing, no signal = no bearing. The pointer is parked at 90 deg in the ANT mode and during the test
  for (int r = 0; r < 2; r++) {
    const bool pwr = cbp(r ? CB_ADF2 : CB_ADF1);
    if (NAUX.adf_test[r] || NAUX.adf_mode[r]) { NAUX.adf_valid[r] = pwr; NAUX.adf_rel[r] = 90; continue; }
    NAUX.adf_valid[r] = pwr && a_adfs[r].get() > 0;
    NAUX.adf_rel[r] = wrap360(a_adf[r].get());
  }
  // markers: test tones outer / middle / inner (1 s each; the PFD shows all three meanwhile), else the MSFS receiver
  if (NAUX.mkr_test_t > 0) {
    NAUX.mkr_test_t = std::fmax(0, NAUX.mkr_test_t - dt());
    NAUX.marker = NAUX.mkr_test_t > 2 ? 1 : NAUX.mkr_test_t > 1 ? 2 : NAUX.mkr_test_t > 0 ? 3 : 0;
  } else NAUX.marker = (pwr1 || pwr2) ? (int)a_mkr.get() : 0;
  kev_once("MARKER_BEACON_SENSITIVITY_HIGH", NAUX.mkr_hi ? 1 : 0, k_mkr);
}

// ---- state slots (keep.h)
DH8D_KEEP(nav) {
  KEEP(NAUX.adf_mode, NAUX.adf_bfo, NAUX.adf_half_khz, NAUX.mkr_hi, NAUX.dme_hold, NAUX.dme_hold_mhz, held_lat, held_lon);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(nav, ::dh8d::O_AFCS - 5, nullptr, ::dh8d::update)
