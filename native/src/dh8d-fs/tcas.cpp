// dh8d-fs TCAS II: traffic from the core's SimConnect sweep (sim/cockpit2/tcas/targets/*, own aircraft at index 0), modes from the transponder
// knob (STBY / ON / ALT = no TCAS, TA = TA only, TA/RA), sensitivity levels by altitude, modified-tau range test + vertical test for TA and RA,
// RA sense selection (climb / descend, crossing, preventive), strengthening, reversal, CLEAR OF CONFLICT, low-altitude inhibits, MFD intruder
// list (TCL) with the 10 NM range force, VSI green / red bands, self test (on the ground, 8 s, L:DH8D_TCAS_TEST from the ARCDU ATC page).
// Inhibits: all RAs below 1100 ft AGL climbing / 900 ft descending (= the automatic TA ONLY mode, L:DH8D_TCAS_RA_INH), DESCEND below 1200 /
// 1000 ft, INCREASE DESCENT below 1450 ft, every announcement below 600 / 400 ft, INCREASE CLIMB with gear down + flaps 15 or more or with
// autofeather ARM, every climb RA with an engine out. The climbing / descending pairs are hysteresis latches.
#include "dh8d.h"
#include "keep.h"
#include "pwr.h"
#include "dh8d_radio.h"
#include <cstdio>

namespace dh8d {

TcasList TCL;

static AV a_hdg_t{"PLANE HEADING DEGREES TRUE", "degrees", 0};
static AV a_gear_t{"GEAR HANDLE POSITION", "bool", 0}, a_flaps_t{"FLAPS HANDLE INDEX", "number", 0};
static int lv_test = -1, lv_pub[6], lv_tfail = -1;   // L:DH8D_FAIL_TCAS_FAIL = TCAS computer failed
static double prev_test = 0, test_t = -1;
static bool prev_tfail = false;
struct Trk { double r = -1, rt = 0, rdot = 0; bool gnd = false; double vf = 1e9; int arr = 0; };   // gnd: seen as standing on the ground; vf, arr: vertical speed and arrow of the traffic symbol
static Trk TK[20];
static bool prev_ta = false, prev_ra = false;
static int ra_kind = 0;        // last announced RA aural (Aural id) / 0
static double ra_t = 0, coc_t = 0, nag_t = 0;
static bool reversed = false, strengthened = false;
static int ra_trk = -1;         // intruder of the present RA
static bool ra_en = false, desc_en = false, voice_en = false;   // altitude latches (see above)
static bool near_gnd = true;                                    // own aircraft low: standing traffic is left out
static int lv_rainh = -1;
// ABOVE / NORM / BELOW display band + offline test traffic. L:DH8D_TEST_TCAS = n (1..4) replaces the
// sweep by n intruders from L:DH8D_TEST_TCAS_R<i> (NM), _B<i> (relative bearing, deg), _DZ<i> (ft, + above), _VS<i> (fpm),
// _RDOT<i> (range rate, kt, - = closing), i = 1..n. Test outputs: L:DH8D_TCAS_SHOWN (intruders on the MFD list),
// L:DH8D_TCAS_BAND (0 ABOVE, 1 NORM, 2 BELOW).
static int lv_tst = -1, lv_tst_v[4][5], lv_shown = -1, lv_band = -1;

static void init() {
  lv_test = lv("DH8D_TCAS_TEST"); lv_tfail = lv("DH8D_FAIL_TCAS_FAIL");
  const char *pub[6] = {"DH8D_TCAS_TA", "DH8D_TCAS_RA", "DH8D_TCAS_RA_SENSE", "DH8D_TCAS_VS_LO", "DH8D_TCAS_VS_HI", "DH8D_TCAS_RANGE10"};
  for (int i = 0; i < 6; i++) lv_pub[i] = lv(pub[i]);
  lv_rainh = lv("DH8D_TCAS_RA_INH");
  lv_tst = lv("DH8D_TEST_TCAS"); lv_shown = lv("DH8D_TCAS_SHOWN"); lv_band = lv("DH8D_TCAS_BAND");
  static const char *SUF[5] = {"R", "B", "DZ", "VS", "RDOT"};
  for (int i = 0; i < 4; i++) for (int k = 0; k < 5; k++) { char n[32]; std::snprintf(n, sizeof n, "DH8D_TEST_TCAS_%s%d", SUF[k], i + 1); lv_tst_v[i][k] = lv(n); }
}
// the ARCDU ATC page ABOVE / NORM / BELOW sets the vertical range of the traffic shown on the MFD (relative altitude): ABOVE -2700 .. +8700 ft,
// NORM +-2700 ft, BELOW -8700 .. +2700 ft. Threats (TA / RA) are always shown.
static bool in_band(double dz, int level) {
  if (level >= 2) return true;
  const int v = RV.tcas_vert;
  const double lo = v == 2 ? -8700 : -2700, hi = v == 0 ? 8700 : 2700;
  return dz >= lo && dz <= hi;
}
static bool latch(bool st, double agl, double on, double off) { return st ? agl >= off : agl >= on; }

struct SL { double tau_ta, tau_ra, dmod_ta, dmod_ra, z_ta, z_ra, alim; };
static SL level(double agl, double msl) {
  if (agl < 1000) return {20, 0, 0.30, 0, 850, 0, 0};
  if (agl < 2350) return {25, 15, 0.33, 0.20, 850, 600, 300};
  if (msl < 5000) return {30, 20, 0.48, 0.35, 850, 600, 300};
  if (msl < 10000) return {40, 25, 0.75, 0.55, 850, 600, 350};
  if (msl < 20000) return {45, 30, 1.00, 0.80, 850, 600, 400};
  return {48, 35, 1.30, 1.10, 850, 700, 600};
}

static void update() {
  const double t = dt();
  // no own altitude (xpdr.cpp) or a dead transponder = TCAS FAIL, not in flight with TCAS in standby
  const bool tfail = (lvg(lv_tfail) > 0.5 || RV.alt_rep_fail || RV.atc_fail) && (S.on_ground || RV.xpdr_mode >= 3);
  const bool dc = eqp(EQ_TCAS) && !tfail;
  const int xm = RV.xpdr_mode;                   // 0 STBY 1 ON 2 ALT 3 TA 4 TA/RA
  W2.tcas_mode = !dc ? 0 : xm == 3 ? 1 : xm == 4 ? 2 : 0;
  // ---------------------------------------------------------------- test (ground only)
  const double tv = lvg(lv_test);
  if (tv >= 0.5 && prev_test < 0.5 && S.on_ground && dc) test_t = 8;
  prev_test = tv;
  W2.tcas_test = test_t > 0;
  if (tfail) W2.tcas_fail = true; else if (!W2.tcas_test && prev_tfail) W2.tcas_fail = false;
  prev_tfail = tfail;
  if (test_t > 0) {
    test_t -= t;
    if (test_t <= 0) { W2.tcas_fail = xm == 0; aural(W2.tcas_fail ? AU_TCAS_TEST_FAIL : AU_TCAS_TEST_OK, 3); }
  }
  // ---------------------------------------------------------------- traffic
  using dh8::sim;
  const double ox = sim("sim/cockpit2/tcas/targets/position/x", 0), oz = sim("sim/cockpit2/tcas/targets/position/z", 0);
  const double oy = sim("sim/cockpit2/tcas/targets/position/y", 0);   // own altitude (m) as the sweep saw it
  const double oalt = S.alt, agl = S.on_ground ? 0 : S.ra, hdg = a_hdg_t.get();
  ra_en = !S.on_ground && latch(ra_en, agl, 1100, 900);
  // the TA-only sensitivity level (below 1000 ft) follows the same 1100 / 900 ft latch as the RA inhibit
  // with TA/RA selected the mode in force, and so the annunciation on PFD and ND, is TA ONLY on the ground, up to 1100 ft AGL climbing and
  // from 900 ft descending
  const bool ra_inh = W2.tcas_mode == 2 && !ra_en;
  if (ra_inh) W2.tcas_mode = 1;
  // aircraft on the ground give no advisory and no symbol: near the ground (own height below 1700 ft, latched 1750 / 1650) an
  // intruder less than 380 ft above our own ground level (400 / 360 for one seen as flying / as standing) counts as standing
  near_gnd = S.on_ground || !latch(!near_gnd, agl, 1750, 1650);
  const SL sl = level(ra_en ? std::fmax(agl, 1000.0) : std::fmin(agl, 999.0), oalt);
  desc_en = !S.on_ground && latch(desc_en, agl, 1200, 1000);
  voice_en = !S.on_ground && latch(voice_en, agl, 600, 400);
  const bool incr_desc_ok = agl >= 1450;
  const bool ra_ok = W2.tcas_mode == 2 && ra_en;
  bool any_ta = false, any_ra = false, seen = false;
  double best_tau = 1e9; int best = -1;
  TCL.n = 0;
  const int n_tst = (int)clamp(std::lround(lvg(lv_tst)), 0, 4);
  for (int i = 1; i < 20 && W2.tcas_mode > 0 && !W2.tcas_test; i++) {
    double x, z, y, vsi, r, dz, brg_t = 0;
    Trk &k = TK[i];
    if (n_tst > 0) {   // offline test traffic (see init)
      if (i > n_tst) { TK[i] = Trk{}; continue; }
      const int *tv = lv_tst_v[i - 1];
      r = std::fmax(0.01, lvg(tv[0])); dz = lvg(tv[2]); vsi = lvg(tv[3]); k.r = r; k.rdot = lvg(tv[4]);
      brg_t = (hdg + lvg(tv[1])) * 0.0174533;
      x = ox + std::sin(brg_t) * r * 1852; z = oz - std::cos(brg_t) * r * 1852; y = oy + dz / 3.28084;
    } else {
    if (sim("sim/cockpit2/tcas/targets/threat", i) < 0.5) { TK[i] = Trk{}; continue; }
    x = sim("sim/cockpit2/tcas/targets/position/x", i); z = sim("sim/cockpit2/tcas/targets/position/z", i);
    y = sim("sim/cockpit2/tcas/targets/position/y", i); vsi = sim("sim/cockpit2/tcas/targets/position/vertical_speed", i);
    }
    const double de = x - ox, dn = -(z - oz);
    r = std::sqrt(de * de + dn * dn) / 1852.0;                          // NM
    // range rate from successive traffic samples (the sweep refreshes once a second)
    if (n_tst > 0) k.r = r;
    else if (k.r < 0 || std::fabs(r - k.r) > 2) { k.r = r; k.rt = now(); k.rdot = 0; }
    else if (r != k.r && now() - k.rt > 0.2) { k.rdot = (r - k.r) / (now() - k.rt) * 3600; k.r = r; k.rt = now(); }   // kt
    dz = (y - oy) * 3.28084;                                            // ft, + = intruder above
    k.gnd = near_gnd && agl + dz < (k.gnd ? 400 : 360);
    if (k.gnd) continue;
    seen |= i == ra_trk;
    const double closure = -k.rdot;                                     // kt, + = closing
    const double tau = closure > 1 ? (r * r - sl.dmod_ta * sl.dmod_ta) / (r * closure) * 3600 : 1e9;
    const double tau_ra = closure > 1 ? (r * r - sl.dmod_ra * sl.dmod_ra) / (r * closure) * 3600 : 1e9;
    const double vclose = (dz > 0 ? 1 : -1) * (S.vs - vsi);             // fpm, + = vertical closing
    const double vtau = vclose > 100 ? std::fabs(dz) / vclose * 60 : 1e9;
    const bool ta = (r < sl.dmod_ta || tau < sl.tau_ta) && (std::fabs(dz) < sl.z_ta || vtau < sl.tau_ta);
    const bool ra = ra_ok && (r < sl.dmod_ra || tau_ra < sl.tau_ra) && (std::fabs(dz) < sl.z_ra || vtau < sl.tau_ra);
    int type = ra ? 3 : ta ? 2 : (r < 6 && std::fabs(dz) < 1200) ? 1 : 0;
    any_ta |= ta; any_ra |= ra;
    if (ra && tau_ra < best_tau) { best_tau = std::fmin(tau_ra, 60); best = i; }
    if (TCL.n < 20 && in_band(dz, type)) {
      double brg = std::atan2(de, dn) * 57.29578 - hdg;
      brg = std::fmod(brg + 540, 360) - 180;
      // climb / descent arrow of the symbol: vertical speed over 2 s, on at 500, off below 350 fpm
      k.vf = std::fabs(k.vf) > 1e8 ? vsi : lag(k.vf, vsi, 2.0, dt());
      k.arr = std::fabs(k.vf) >= (k.arr && k.arr * k.vf > 0 ? 350 : 500) ? (k.vf > 0 ? 1 : -1) : 0;
      TCL.t[TCL.n++] = {brg, r, dz, k.arr ? k.arr * std::fmax(std::fabs(k.vf), 500) : clamp(k.vf, -499.0, 499.0), type};
    }
    // keep the RA intruder's projection for the sense logic
    if (best == i) {
      const double T = clamp(best_tau, 5, 40);
      const double zi = dz + vsi * T / 60;                              // intruder relative alt at CPA (own alt now = 0)
      const double own_c = std::fmax(S.vs, 1500) * T / 60, own_d = std::fmin(S.vs, -1500) * T / 60, own_now = S.vs * T / 60;
      const double sep_c = own_c - zi, sep_d = zi - own_d;
      int sense = sep_c >= sep_d + (dz > 100 ? 150 : 0) ? 1 : -1;       // prefer not to cross the intruder's altitude
      // engine out = no climb RAs; gear down + flaps >= 15 or A/F ARM = no INCREASE CLIMB; DESCEND only above the 1200 / 1000 ft latch. Neither side allowed: preventive only.
      const bool eng_out = S.en.running[0] != S.en.running[1];
      const bool climb_ok = !eng_out;
      const bool no_incr_climb = eng_out || (a_gear_t.get() > 0.5 && a_flaps_t.get() >= 2.5) || PW.af_arm;
      bool force_prev = false;
      auto allowed = [&](int sn) {
        if (sn > 0 && !climb_ok) { if (desc_en) return -1; force_prev = true; return sn; }
        if (sn < 0 && !desc_en) { if (climb_ok) return 1; force_prev = true; return sn; }
        return sn;
      };
      sense = allowed(sense);
      if (prev_ra && W2.ra_sense != 0 && sense != W2.ra_sense) {        // reversal only if clearly better, once
        const double gain = sense > 0 ? sep_c - sep_d : sep_d - sep_c;
        if (reversed || gain < 400) sense = W2.ra_sense; else reversed = true;
        sense = allowed(sense);                                         // the kept sense may have become inhibited
      }
      const bool crossing = (sense > 0 && dz > 100) || (sense < 0 && dz < -100);
      // preventive: the present vertical speed already gives ALIM at CPA on the chosen side
      const bool preventive = force_prev || ((sense > 0 ? own_now - zi : zi - own_now) >= sl.alim && !reversed && ra_t < 1);
      W2.ra_sense = preventive ? 0 : sense;
      if (preventive) { if (dz > 0) { W2.ra_vs_lo = -6000; W2.ra_vs_hi = std::fmin(0, std::fmax(S.vs, -6000)); } else { W2.ra_vs_lo = std::fmax(0, S.vs); W2.ra_vs_hi = 6000; } }
      else if (sense > 0) { W2.ra_vs_lo = strengthened ? 2500 : 1500; W2.ra_vs_hi = strengthened ? 3000 : 2000; }
      else { W2.ra_vs_lo = strengthened ? -3000 : -2000; W2.ra_vs_hi = strengthened ? -2500 : -1500; }
      // strengthen after 6 s of a corrective RA when the projected separation is still short
      if (!preventive && !strengthened && !(sense > 0 && no_incr_climb) && !(sense < 0 && !incr_desc_ok) && ra_t > 6 && (sense > 0 ? own_now - zi : zi - own_now) < sl.alim * 0.5) strengthened = true;
      // aurals: announce each new RA type, nag every 5 s while the VSI is outside the green band
      int au = preventive ? (std::fabs(S.vs) < 300 ? AU_MAINTAIN_VS : AU_MONITOR_VS)
             : reversed && ra_kind != AU_CLIMB_NOW && ra_kind != AU_DESCEND_NOW ? (sense > 0 ? AU_CLIMB_NOW : AU_DESCEND_NOW)
             : strengthened ? (sense > 0 ? AU_INCREASE_CLIMB : AU_INCREASE_DESCENT)
             : sense > 0 ? (crossing ? AU_CLIMB_CROSSING : AU_CLIMB) : (crossing ? AU_DESCEND_CROSSING : AU_DESCEND);
      if (preventive && crossing && au == AU_MAINTAIN_VS) au = AU_MAINTAIN_VS_CROSSING;
      if (reversed && (ra_kind == AU_CLIMB_NOW || ra_kind == AU_DESCEND_NOW) && !strengthened) au = ra_kind;
      const bool outside = S.vs < W2.ra_vs_lo - 100 || S.vs > W2.ra_vs_hi + 100;
      if (au != ra_kind) {
        // corrective -> preventive (weakening) = ADJUST VERTICAL SPEED
        const int say = (preventive && ra_kind != 0 && ra_kind != AU_MONITOR_VS && ra_kind != AU_MAINTAIN_VS) ? AU_ADJUST_VS : au;
        if (voice_en) aural(say, 3);
        ra_kind = au; nag_t = 5;
      } else if (outside && (nag_t -= t) <= 0) { if (voice_en) aural(au, 3); nag_t = 5; }
    }
  }
  // ---------------------------------------------------------------- state machine
  if (W2.tcas_test) {   // test traffic: RA at 3 o'clock 2 NM +200 ft level, TA at 9 o'clock 2 NM -200 ft climbing, proximate at 1 o'clock 3.6 NM -1000 ft
                        // descending, other at 11 o'clock 3.6 NM +1000 ft level
    TCL.t[0] = {90, 2.0, 200, 0, 3}; TCL.t[1] = {-90, 2.0, -200, 600, 2}; TCL.t[2] = {30, 3.6, -1000, -600, 1}; TCL.t[3] = {-30, 3.6, 1000, 0, 0}; TCL.n = 4;
  }
  if (any_ra && best >= 0) { ra_t += t; coc_t = 1.0; ra_trk = best; }
  bool ra_now = any_ra && best >= 0;
  if (!ra_now && prev_ra) {
    coc_t -= t;
    if (coc_t > 0) ra_now = true;                                     // hold 1 s against flicker
    else { if (voice_en && seen) aural(AU_CLEAR_OF_CONFLICT, 3);   // the intruder's track or altitude lost: the advisory ends without a word
      ra_kind = 0; ra_t = 0; reversed = strengthened = false; W2.ra_sense = 0; }
  }
  // TA aural once per new TA (inhibited below 600 / 400 ft AGL and on the ground; not during an RA)
  if (any_ta && !prev_ta && !ra_now && voice_en) aural(AU_TRAFFIC, 3);
  W2.tcas_ta = any_ta; W2.tcas_ra = ra_now;
  W2.tcas_range10 = any_ta || ra_now;
  if (!ra_now) { W2.ra_vs_lo = W2.ra_vs_hi = 0; }
  prev_ta = any_ta; prev_ra = ra_now;
  lvs(lv_pub[0], W2.tcas_ta); lvs(lv_pub[1], W2.tcas_ra); lvs(lv_pub[2], W2.tcas_ra ? W2.ra_sense : 0);
  lvs(lv_pub[3], W2.ra_vs_lo); lvs(lv_pub[4], W2.ra_vs_hi); lvs(lv_pub[5], W2.tcas_range10);
  lvs(lv_rainh, ra_inh ? 1 : 0);
  lvs(lv_shown, TCL.n); lvs(lv_band, RV.tcas_vert);
}

// ---- state slots (keep.h)
DH8D_KEEP(tcas) { if (k.here()) KEEP(ra_en, desc_en, voice_en, near_gnd); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(tcas, ::dh8d::O_CWP - 6, ::dh8d::init, ::dh8d::update)
