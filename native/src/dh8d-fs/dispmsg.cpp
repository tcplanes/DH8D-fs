#include "warn.h"
#include "rec.h"
#include "sys.h"
#include "pwr.h"
#include "afcs.h"
#include "coldsoak.h"
#include "gfx/disp_api.h"

namespace dh8d {

DispMsg DM;

static int lv_pm[2] = {-1, -1}, lv_ed = -1;
static double last_pm[2] = {-1, -1};

// Engine display maintenance advisories. Each has its training hook L:DH8D_FAIL_<NAME>; the ED draws them (dh8d_ed.cpp, both units of a pair =
// the plural legend). grp 1 = IFC message, 2 = display message: both groups light the AVIONICS caution (ground only, warn.cpp WF_GND_ONLY)
// via L:DH8D_DISP_AVX (bit 0 AVIONICS, bit 1 IFC); GPWS I/F FAIL, RA, POWERPLANT, FADEC / DU and the LINK FAIL messages do not light it.
// gnd 1 = message on the ground only, 2 = found at power-up on the ground, stays afterwards. System effects: both IOPs lost = no system data
// on the MFD pages (dh8d_mfd.cpp), both WTGs lost = no voice aurals (gpws.cpp). ADC TEST 1 / 2 on the ground gives WTG 2 FAIL / WTG 1 FAIL and
// publishes the tested ADC (L:DH8D_ADC_TEST_ON 0 / 1 / 2) for the PFD test pattern.
struct EdHook { const char *hook; unsigned bit; int grp, gnd; };
static const EdHook EDH[] = {
  {"DH8D_FAIL_IOP1", disp::EM_IOP1_FAIL, 1, 0}, {"DH8D_FAIL_IOP2", disp::EM_IOP2_FAIL, 1, 0},
  {"DH8D_FAIL_IOM1", disp::EM_IOM1_FAIL, 1, 0}, {"DH8D_FAIL_IOM2", disp::EM_IOM2_FAIL, 1, 0},
  {"DH8D_FAIL_WTG1", disp::EM_WTG1_FAIL, 1, 0}, {"DH8D_FAIL_WTG2", disp::EM_WTG2_FAIL, 1, 0},
  {"DH8D_FAIL_WOW_IOP1", disp::EM_WOW_IOP1, 1, 1}, {"DH8D_FAIL_WOW_IOP2", disp::EM_WOW_IOP2, 1, 1},
  {"DH8D_FAIL_IOP_BAD_CONF", disp::EM_IOP_BAD_CONF, 1, 2},
  {"DH8D_FAIL_DU_BAD_CONF", disp::EM_DU_BAD_CONF, 2, 2}, {"DH8D_FAIL_ED_MON", disp::EM_ED_MON_FAIL, 2, 0},
  {"DH8D_FAIL_PFD1_MON", disp::EM_PFD1_MON_FAIL, 2, 0}, {"DH8D_FAIL_PFD2_MON", disp::EM_PFD2_MON_FAIL, 2, 0},
  {"DH8D_FAIL_HOT_PFD1", disp::EM_HOT_PFD1, 2, 0}, {"DH8D_FAIL_HOT_PFD2", disp::EM_HOT_PFD2, 2, 0},
  {"DH8D_FAIL_HOT_MFD1", disp::EM_HOT_MFD1, 2, 0}, {"DH8D_FAIL_HOT_MFD2", disp::EM_HOT_MFD2, 2, 0}, {"DH8D_FAIL_HOT_ED", disp::EM_HOT_ED, 2, 0},
  {"DH8D_FAIL_PFD1_LINK", disp::EM_PFD1_LINK, 0, 1}, {"DH8D_FAIL_PFD2_LINK", disp::EM_PFD2_LINK, 0, 1},
  {"DH8D_FAIL_MFD1_LINK", disp::EM_MFD1_LINK, 0, 1}, {"DH8D_FAIL_MFD2_LINK", disp::EM_MFD2_LINK, 0, 1}};
static const int N_EDH = sizeof EDH / sizeof EDH[0];
static bool edh_on[N_EDH];
static int lv_edh[N_EDH], lv_iop = -1, lv_adct = -1, lv_dav = -1, lv_adc_test = -1;
// ED bits written here (bit 0 CHECK ED and the table above, GPWS I/F, RA); HOT DISPLAYS / FANS FAIL belong to warn.cpp
static unsigned ed_mine() {
  unsigned m = disp::EM_CHECK_ED | disp::EM_GPWS_IF_FAIL | disp::EM_RA1_FAIL;
  for (int i = 0; i < N_EDH; i++) m |= EDH[i].bit;
  return m;
}

// seconds since I/O processor 1 / 2 went off line (0 = working): what only that unit reads is lost at once, the ED message comes when it has
// been silent for more than 10 s
static double iop_t[2] = {0, 0};
double iop_lost(int i) { return i == 0 || i == 1 ? iop_t[i] : 0; }
bool oilp_ind(int i) { static int id[2] = {-2, -2}; if (id[0] == -2) { id[0] = lv("DH8D_FAIL_OILP_IND1"); id[1] = lv("DH8D_FAIL_OILP_IND2"); } return (i != 0 && i != 1) || lvg(id[i]) < 0.5; }
static void init() {
  lv_pm[0] = lv("DH8D_PFD1_MSG"); lv_pm[1] = lv("DH8D_PFD2_MSG"); lv_ed = lv("DH8D_ED_MSG");
  for (int i = 0; i < N_EDH; i++) lv_edh[i] = lv(EDH[i].hook);
  lv_iop = lv("DH8D_FAIL_IOP"); lv_adct = lv("DH8D_ADC_TEST_ON"); lv_dav = lv("DH8D_DISP_AVX"); lv_adc_test = lv("DH8D_ADC_TEST");
}

static void update() {
  const bool pwr = S.el.dc_any();
  // ---- conditions owned by other systems, for warn.cpp (next frame)
  DM.pwrplant = PW.pwrplant_adv[0] || PW.pwrplant_adv[1];
  DM.af_test_fail = PW.af_test == 3 || PW.af_test == 4;
  DM.fadec_du = pwr && !S.di.ed_pwr && (S.en.running[0] || S.en.running[1]);
  { static int lv_ea = -2; if (lv_ea == -2) lv_ea = lv("DH8D_FCS_ELEV_ASYM"); DM.elev_asym = pwr && lvg(lv_ea) > 0.5; }   // split elevators apart (fcs.cpp)
  DM.yd_not_centered = FMA.yd_not_centered;

  // ---- ADC functional test (same switch reading as warn.cpp: positions TEST 2 / OFF / TEST 1, ground, powered)
  int adc_tst = 0;
  { const int pos = (int)std::lround(ctl(ADC_TEST));
    const int a = pos == 2 ? 1 : pos == 0 ? 2 : (int)std::lround(lvg(lv_adc_test));
    if (pwr && S.on_ground && (a == 1 || a == 2)) adc_tst = a;
    lvs(lv_adct, adc_tst); }
  // ---- message words from the warning items
  const bool *r = WS.raw;
  const int att_k = (int)std::lround(ctl(ATT_HDG_SRC1)), adc_k = (int)std::lround(ctl(ADC_SRC1));
  const bool two_att = att_k == 1, two_adc = adc_k == 1;
  for (int s = 0; s < 2; s++) {
    const int ahrs = att_k == 1 ? s : att_k == 0 ? 0 : 1, adc = adc_k == 1 ? s : adc_k == 0 ? 0 : 1;
    int m = 0;
    if (r[ahrs ? W_ATT_FAIL_2 : W_ATT_FAIL_1]) m |= disp::PM_ATT_FAIL;
    if (r[ahrs ? W_HDG_FAIL_2 : W_HDG_FAIL_1]) m |= disp::PM_HDG_FAIL;
    if (r[adc ? W_IAS_FAIL_2 : W_IAS_FAIL_1]) m |= disp::PM_IAS_FAIL;
    if (r[adc ? W_ALT_FAIL_2 : W_ALT_FAIL_1]) m |= disp::PM_ALT_FAIL;
    if (two_att) {
      if (r[W_ROLL_MISMATCH]) m |= disp::PM_ROLL_MIS;
      if (r[W_PITCH_MISMATCH]) m |= disp::PM_PITCH_MIS;
      if (r[W_HDG_MISMATCH]) m |= disp::PM_HDG_MIS;
    }
    if (two_adc) {
      if (r[W_IAS_MISMATCH]) m |= disp::PM_IAS_MIS;
      if (r[W_ALT_MISMATCH]) m |= disp::PM_ALT_MIS;
    }
    // vertical speed: attitude and heading unit or air data computer of the side lost (not during the ADC test), or the hook alone (both sides)
    { const bool any = r[W_ALT_FAIL_1] || r[W_ALT_FAIL_2] || r[W_ATT_FAIL_1] || r[W_ATT_FAIL_2];
      if (adc_tst == 0 && (r[adc ? W_ALT_FAIL_2 : W_ALT_FAIL_1] || r[ahrs ? W_ATT_FAIL_2 : W_ATT_FAIL_1] || (r[W_IVSI_FAIL] && !any))) m |= disp::PM_IVSI_FAIL; }
    if (r[s ? W_CHECK_PFD2 : W_CHECK_PFD1]) m |= disp::PM_CHECK_PFD;
    if (r[W_RA_FAIL]) m |= disp::PM_RA_FAIL;
    if (!pwr) m = 0;
    if (last_pm[s] != (double)m) { lvs(lv_pm[s], m); last_pm[s] = m; }
  }
  // engine display: CHECK ED (bit 0) + the maintenance advisories above; the other bits belong to their writers
  {
    const double cur = lvg(lv_ed);
    const unsigned e = cur == cur && cur > 0 ? (unsigned)cur : 0u;
    unsigned mine = r[W_CHECK_ED] ? (unsigned)disp::EM_CHECK_ED : 0u;
    int dav = 0;
    for (int i = 0; i < N_EDH; i++) edh_on[i] = lvg(lv_edh[i]) > 0.5 && (EDH[i].gnd == 0 || S.on_ground || (EDH[i].gnd == 2 && edh_on[i]));
    for (int i = 0; i < N_EDH; i++) if (edh_on[i]) { mine |= EDH[i].bit; if (EDH[i].grp) dav |= EDH[i].grp == 1 ? 3 : 1; }
    // DU BAD CONF hook 2: goes when the displays have been switched OFF and ON one at a time, 30 s each
    const Ctl bk[5] = {EFIS_BRT1, EFIS_BRT2, ED_BRT, MFD_BRT1, MFD_BRT2};
    bool off[5]; int noff = 0; for (int i = 0; i < 5; i++) noff += off[i] = ctl(bk[i]) < 0.3;
    static double back[5] = {-1, -1, -1, -1, -1};
    static int lv_bc = -1; if (lv_bc < 0) lv_bc = lv("DH8D_FAIL_DU_BAD_CONF");
    if (lvg(lv_bc) < 1.5) { for (double &b : back) b = -1; }
    else {
      for (int i = 0; i < 5; i++) if (off[i]) back[i] = noff == 1 ? 0 : -1; else if (back[i] >= 0 && noff == 0) back[i] += dt();
      int ok = 0; for (double b : back) ok += b >= 30;
      if (ok == 5) lvs(lv_bc, 0);
    }
    if (lvg(lv_iop) > 0.5) { mine |= disp::EM_IOP1_FAIL | disp::EM_IOP2_FAIL; dav |= 3; }    // legacy hook: both IOPs
    for (int i = 0; i < 2; i++) {
      const unsigned b = i ? disp::EM_IOP2_FAIL : disp::EM_IOP1_FAIL;
      iop_t[i] = (mine & b) ? iop_t[i] + std::fmax(dt(), 1e-3) : 0;
      if (iop_t[i] > 0 && iop_t[i] < 10) mine &= ~b;
    }
    if (adc_tst == 1) { mine |= disp::EM_WTG2_FAIL; dav |= 3; }                               // ADC TEST 1
    if (adc_tst == 2) { mine |= disp::EM_WTG1_FAIL; dav |= 3; }                               // ADC TEST 2
    if (r[W_GPWS_IF_FAIL]) mine |= disp::EM_GPWS_IF_FAIL;
    if (r[W_RA_FAIL]) mine |= disp::EM_RA1_FAIL;
    if (!pwr) { mine = 0; dav = 0; }
    const unsigned want = (e & ~ed_mine()) | mine;
    if (want != e) lvs(lv_ed, (double)want);
    lvs(lv_dav, dav);
  }
}

// a failed display unit goes blank as if unpowered for every reader (screens, MFD reversion / composite logic, ESCP, ARCDU tuning and audio):
// L:DH8D_FAIL_PFD1 / PFD2 / MFD1 / MFD2 / ED / ESID / ARCDU1 / ARCDU2. Runs right after the power map (elec.cpp, O_ELEC); a repaired unit powers
// up through its self test again (dh8d_screens.cpp boot_phase).
static int lv_duf[8] = {-1, -1, -1, -1, -1, -1, -1, -1};
static void du_fail_init() {
  static const char *N[8] = {"DH8D_FAIL_PFD1", "DH8D_FAIL_PFD2", "DH8D_FAIL_MFD1", "DH8D_FAIL_MFD2", "DH8D_FAIL_ED", "DH8D_FAIL_ESID",
                             "DH8D_FAIL_ARCDU1", "DH8D_FAIL_ARCDU2"};
  for (int i = 0; i < 8; i++) lv_duf[i] = lv(N[i]);
}
static void du_fail_update() {
  Disp &d = S.di;
  cold_update();       // after hours in the cold the units need a warm-up with power on before they work
  for (int k = 0; k < 2; k++) {
    d.pfd_pwr[k] = d.pfd_pwr[k] && !cold_dark(CU_PFD1 + k); d.mfd_pwr[k] = d.mfd_pwr[k] && !cold_dark(CU_MFD1 + k);
    d.arcdu_pwr[k] = d.arcdu_pwr[k] && !cold_dark(CU_ARCDU1 + k); d.cdu_pwr[k] = d.cdu_pwr[k] && !cold_dark(CU_FMS1 + k);
  }
  d.ed_pwr = d.ed_pwr && !cold_dark(CU_ED);
  bool f[8]; for (int i = 0; i < 8; i++) f[i] = lvg(lv_duf[i]) > 0.5;
  d.pfd_pwr[0] = d.pfd_pwr[0] && !f[0]; d.pfd_pwr[1] = d.pfd_pwr[1] && !f[1];
  d.mfd_pwr[0] = d.mfd_pwr[0] && !f[2]; d.mfd_pwr[1] = d.mfd_pwr[1] && !f[3];
  // the lower stop of the PFD, MFD and ED BRT knobs is OFF
  d.pfd_pwr[0] = d.pfd_pwr[0] && ctl(EFIS_BRT1) > 0.3; d.pfd_pwr[1] = d.pfd_pwr[1] && ctl(EFIS_BRT2) > 0.3; f[4] = f[4] || ctl(ED_BRT) < 0.3;
  d.mfd_pwr[0] = d.mfd_pwr[0] && ctl(MFD_BRT1) > 0.3; d.mfd_pwr[1] = d.mfd_pwr[1] && ctl(MFD_BRT2) > 0.3;
  d.ed_pwr = d.ed_pwr && !f[4]; d.isis_pwr = d.isis_pwr && !f[5];
  d.arcdu_pwr[0] = d.arcdu_pwr[0] && !f[6]; d.arcdu_pwr[1] = d.arcdu_pwr[1] && !f[7];
  static int l_dpwr = -2; if (l_dpwr == -2) l_dpwr = lv("DH8D_PWR_FMS");   // 1 FMS 1, 2 FMS 2, 4 MFD 1, 8 MFD 2 (tests / EFB)
  lvs(l_dpwr, (d.cdu_pwr[0] ? 1 : 0) + (d.cdu_pwr[1] ? 2 : 0) + (d.mfd_pwr[0] ? 4 : 0) + (d.mfd_pwr[1] ? 8 : 0));
  static int l_ppwr = -2; if (l_ppwr == -2) l_ppwr = lv("DH8D_PWR_DISP");   // 1 PFD 1, 2 PFD 2, 4 ED, 8 standby instrument
  lvs(l_ppwr, (d.pfd_pwr[0] ? 1 : 0) + (d.pfd_pwr[1] ? 2 : 0) + (d.ed_pwr ? 4 : 0) + (d.isis_pwr ? 8 : 0));
}

}  // namespace dh8d

DH8D_SYSTEM(dispmsg, ::dh8d::O_CWP + 1, ::dh8d::init, ::dh8d::update)
DH8D_SYSTEM(dispfail, ::dh8d::O_ELEC + 1, ::dh8d::du_fail_init, ::dh8d::du_fail_update)
