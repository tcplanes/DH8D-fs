#include "fms_pg.h"
#include "../../dh8d-fs/dh8d_radio.h"
#include "../../dh8d-fs/fms_radio.h"
#include <cmath>
#include <cstdlib>
namespace dh8 { namespace misc { namespace radio_msfs { double com_name_unit(int unit, double real_khz); double com_real(double name_khz); void com_tuned(int unit, double name_khz); } } }

namespace dh8 {
namespace avx {
namespace fms {

// 118.000 .. 136.990; the last two kHz digits name a 25 kHz frequency (00 25 50 75) or one of its 8.33 channels
bool tune_valid(int khz) {
  if (khz < 118000 || khz > 136990) return false;
  switch (khz % 100) { case 0: case 5: case 10: case 15: case 25: case 30: case 35: case 40: case 50: case 55: case 60: case 65: case 75: case 80: case 85: case 90: return true; }
  return false;
}
// keyed text -> channel in kHz (0 = invalid). Decimal point placed automatically; six digits = the full 8.33 channel;
// a 25 kHz short form 12152 / 12157 -> 121.525 / .575
int tune_parse(const char *b) {
  int khz = 0;
  const char *dot = std::strchr(b, '.');
  if (dot) {
    if (dot - b != 3) return 0;
    for (int i = 0; i < 3; i++) if (b[i] < '0' || b[i] > '9') return 0;
    const char *fr = dot + 1; int lf = slen(fr);
    for (int i = 0; i < lf; i++) if (fr[i] < '0' || fr[i] > '9') return 0;
    if (lf > 3) return 0;
    char f[4] = "000"; for (int i = 0; i < lf; i++) f[i] = fr[i];
    khz = ((b[0] - '0') * 100 + (b[1] - '0') * 10 + (b[2] - '0')) * 1000 + std::atoi(f);
    if (lf == 2 && (fr[1] == '2' || fr[1] == '7')) khz += 5;   // 121.52 -> 121.525
  } else {
    int l = slen(b);
    if (!is_digits(b) || l < 3 || l > 6) return 0;
    char s[8]; std::snprintf(s, sizeof s, "%s", b);
    if (l == 5 && (s[4] == '2' || s[4] == '7')) { s[5] = '5'; s[6] = 0; l = 6; }
    char t[8] = "000000"; for (int i = 0; i < l && i < 6; i++) t[i] = s[i];
    khz = std::atoi(t);
  }
  return tune_valid(khz) ? khz : 0;
}
const char *tune_fmt(int khz) {
  if (khz <= 0 || !tune_valid(khz)) return "---.---";
  return F("%03d.%03d", khz / 1000, khz % 1000);
}
// ---- radios of the page: 1 COM 1, 2 COM 2, 3 NAV 1, 4 NAV 2, 5 ADF 1, 6 ADF 2, 7 ATC, 8 COM 3 (the numbers are kept in the settings file)
static const int NR = 8;
static const int SEC[NR + 1] = {-1, dh8d::RS_VHF1, dh8d::RS_VHF2, dh8d::RS_VOR1, dh8d::RS_VOR2, dh8d::RS_ADF1, dh8d::RS_ADF2, dh8d::RS_ATC, dh8d::RS_VHF3};
static const char *const NAME[NR + 1] = {"", "COM 1", "COM 2", "NAV 1", "NAV 2", "ADF 1", "ADF 2", "ATC", "COM 3"};
enum Kind { COM, NAV, ADF, ATC };
static Kind kind(int r) { return r == 3 || r == 4 ? NAV : r == 5 || r == 6 ? ADF : r == 7 ? ATC : COM; }
static int fid() { return FMS_ID == 2 ? 2 : 1; }
static int g_rcl[2][NR + 1];                 // frequency left last (COM 1 / 2: in the settings), 0 = none
static int &rcl(int r) { return r <= 2 ? SETTINGS.tune_rcl[r - 1] : g_rcl[fid() - 1][r]; }

// values: COM kHz (channel name), NAV 10 kHz, ADF 100 Hz, ATC the code
static bool rad_valid(int r, int v) {
  switch (kind(r)) {
    case COM: return tune_valid(v);
    case NAV: return v >= 10800 && v <= 11795 && v % 5 == 0;
    case ADF: return v >= 1900 && v <= 17995 && v % 5 == 0;
    default: if (v < 0 || v > 7777) return false; for (int x = v; x; x /= 10) if (x % 10 > 7) return false; return true;
  }
}
static const char *rad_fmt(int r, int v) {
  const bool ok = rad_valid(r, v) && (v > 0 || kind(r) == ATC);
  switch (kind(r)) {
    case COM: return tune_fmt(v);
    case NAV: return ok ? F("%d.%02d", v / 100, v % 100) : "---.--";
    case ADF: return ok ? F("%d.%d", v / 10, v % 10) : "----.-";
    default: return ok ? F("%04d", v) : "----";
  }
}
static double rad_hz(int r, int v) { return kind(r) == COM ? v * 1e3 : kind(r) == NAV ? v * 1e4 : kind(r) == ADF ? v * 1e2 : v; }
static int hz_rad(int r, double hz) { return (int)std::lround(kind(r) == COM ? hz / 1e3 : kind(r) == NAV ? hz / 1e4 : kind(r) == ADF ? hz / 1e2 : hz); }
// keyed text -> value, -1 = invalid. NAV 110.3 / 1103 / 11030, ADF 350 / 1350 / 3505, ATC four octal digits
static int rad_parse(int r, const char *b) {
  if (kind(r) == COM) { const int k = tune_parse(b); return k ? k : -1; }
  const char *dot = std::strchr(b, '.');
  char a[8] = "", f[8] = "";
  const int la = dot ? (int)(dot - b) : slen(b), lf = dot ? slen(dot + 1) : 0;
  if (la < 1 || la > 6 || lf > 2) return -1;
  std::memcpy(a, b, la); a[la] = 0; if (lf) std::memcpy(f, dot + 1, lf + 1);
  if (!is_digits(a) || (lf && !is_digits(f))) return -1;
  int v = -1;
  if (kind(r) == NAV) {
    if (dot ? la != 3 : la < 3 || la > 5) return -1;
    char t[6] = "00000"; std::memcpy(t, a, la); if (lf) std::memcpy(t + 3, f, lf);
    v = std::atoi(t);
  } else if (kind(r) == ADF) {   // without a point: above 1799 the last digit is the half kHz (3505 = 350.5, 13505 = 1350.5)
    if (lf > 1 || la > (dot ? 4 : 5)) return -1;
    v = std::atoi(a); if (dot || v <= 1799) v = v * 10 + (lf ? f[0] - '0' : 0);
  }
  else { if (dot || la != 4) return -1; v = std::atoi(a); }
  return rad_valid(r, v) ? v : -1;
}
static int preset(int r, int i) { return r <= 2 ? SETTINGS.tune_pre[r - 1][i - 1] : kind(r) == ATC ? 0 : hz_rad(r, dh8d::frad_chan(SEC[r], i - 1)); }   // others: the stored channels of the ARCDU
static void set_preset(int r, int i, int v) {
  if (r <= 2) { SETTINGS.tune_pre[r - 1][i - 1] = v; save_request(); } else dh8d::frad_set_chan(SEC[r], i - 1, rad_hz(r, v));
}
static const char *COM_DREF[2] = {"sim/cockpit2/radios/actuators/com1_frequency_hz_833", "sim/cockpit2/radios/actuators/com2_frequency_hz_833"};
static int act_get(int r) {
  if (r <= 2) return (int)std::floor(misc::radio_msfs::com_name_unit(r - 1, sim(COM_DREF[r - 1])) + 0.5);   // channel name
  return hz_rad(r, dh8d::frad_get(SEC[r]));
}
static bool act_set(int r, int v, const char **err) {
  const dh8d::FmsRadState st = dh8d::frad_state(fid(), SEC[r]);
  if (st != dh8d::FR_OK) { *err = st == dh8d::FR_ARCDU ? "ARCDU NOT IN FMS MODE" : st == dh8d::FR_SBY ? "STBY COM PANEL ON" : "RADIO FAIL"; return false; }
  const int old = act_get(r);
  if (old != v && rad_valid(r, old)) rcl(r) = old;
  if (r <= 2) {
    misc::radio_msfs::com_tuned(r - 1, v);
    sim_set(COM_DREF[r - 1], v);   // MSFS 8.33 radios work with channel names
    save_request();
  } else dh8d::frad_set(SEC[r], rad_hz(r, v));
  SETTINGS.tune_last = r;
  if (kind(r) == ATC) dlog(1, "TUNE ATC code set"); else dlog(1, "TUNE %s %s (RCL %s)", NAME[r], rad_fmt(r, v), rad_fmt(r, rcl(r)));
  return true;
}
static int entry(int r, const char *b) {
  if (kind(r) != ATC && slen(b) == 1 && b[0] >= '1' && b[0] <= '4') { const int v = preset(r, b[0] - '0'); return rad_valid(r, v) ? v : -1; }
  return rad_parse(r, b);
}
static int radio() { int &r = XT.tune.radio; if (r < 1 || r > NR) r = 1; return r; }
static void pick(int r) { XT.tune.radio = r; SETTINGS.tune_last = r; save_request(); set_cursor("act"); }

// pages 2 and 3: the modes of the NAV, ADF, marker, transponder and TCAS. {label, key} at the line keys L1..L5, R1..R4 (R5 = RTN)
struct ModeKey { const char *label; int key; };
static const ModeKey MODES[2][9] = {
  {{"NAV 1 TUNE", dh8d::FK_AUTO1}, {"DME 1 HOLD", dh8d::FK_DMEH1}, {"ADF 1", dh8d::FK_ADF1}, {"BFO 1", dh8d::FK_BFO1}, {"MKR SENS", dh8d::FK_MKR},
   {"NAV 2 TUNE", dh8d::FK_AUTO2}, {"DME 2 HOLD", dh8d::FK_DMEH2}, {"ADF 2", dh8d::FK_ADF2}, {"BFO 2", dh8d::FK_BFO2}},
  {{"ATC", dh8d::FK_ATC}, {"TCAS", dh8d::FK_TCAS}, {"TFC ALT", dh8d::FK_ABS}, {"", dh8d::FK_IDENT}, {"", -1},
   {"ALT RPTG", dh8d::FK_ALT}, {"TCAS VERT", dh8d::FK_VERT}, {"", dh8d::FK_TEST}, {"", -1}}};
static void modes_build(View &v, int pg) {
  if (has_cur()) { UI.cur = ""; UI.buf = ""; }
  const int lab = SW_NEW() ? C_LA : C_W;
  bool arcdu = true;
  for (int i = 0; i < 9; i++) {
    const ModeKey &m = MODES[pg][i];
    if (m.key < 0) continue;
    const dh8d::FmsRadKey k = (dh8d::FmsRadKey)m.key;
    const int row = 3 + 2 * (i < 5 ? i : i - 5);
    bool lit; const char *t = dh8d::frad_val(k, &lit);
    const bool ours = dh8d::frad_state(fid(), dh8d::frad_sec(k)) == dh8d::FR_OK;
    if (dh8d::frad_state(fid(), dh8d::frad_sec(k)) != dh8d::FR_ARCDU) arcdu = false;
    const bool act = k == dh8d::FK_IDENT || k == dh8d::FK_TEST;       // keys, not choices: green while it runs
    const int col = lit ? C_G : C_W;
    if (i < 5) {
      if (*m.label) T(v, row - 1, 1, m.label, lab, true);
      if (ours) PL(v, row, t, col); else T(v, row, 2, t, act ? C_GR : col, true);
    } else {
      const char *l = k == dh8d::FK_TEST ? dh8d::frad_test_result() : m.label;
      if (*l) TR(v, row - 1, l, k == dh8d::FK_TEST && std::strstr(l, "FAIL") ? C_R : k == dh8d::FK_TEST ? C_G : lab, true);
      if (ours) PR(v, row, t, col); else TR(v, row, t, act ? C_GR : col, true, 23);
    }
  }
  if (arcdu) TC(v, 10, "ARCDU CTL", C_W, true);
  PR(v, 11, "RTN");
}
static int tune_n() { return 3; }
static void tune_open() { XT.tune.radio = SETTINGS.tune_last >= 1 && SETTINGS.tune_last <= NR ? SETTINGS.tune_last : 1; set_cursor("act"); }
static void tune_build(View &v, int sub) {
  v.title = "TUNE"; v.tgap = 3;
  if (sub > 1) { modes_build(v, sub - 2); return; }
  Tune &t = XT.tune; const int r = radio(), lab = SW_NEW() ? C_LA : C_W;
  if (!t.next_cur.empty()) { UI.cur = t.next_cur.c(); UI.buf = ""; t.next_cur = ""; }
  PL(v, 3, "COM 1"); PR(v, 3, "COM 2"); PL(v, 5, "NAV 1"); PR(v, 5, "NAV 2"); PL(v, 7, "ADF 1"); PR(v, 7, "ADF 2");
  PL(v, 9, "ATC"); PL(v, 11, "COM 3"); PR(v, 9, "RCL"); PR(v, 11, "RTN");
  { const double c0 = 6.85, c1 = 17.9, r0 = 1.9, r1 = 10.85; const int bc = SW_NEW() ? C_BR : C_O;   // control window
    V_line(v, c0, r0, c1, r0, bc, 1.5); V_line(v, c1, r0, c1, r1, bc, 1.5); V_line(v, c1, r1, c0, r1, bc, 1.5); V_line(v, c0, r1, c0, r0, bc, 1.5); }
  T(v, 3, kind(r) == ATC ? 11 : 10, NAME[r], C_G);
  const dh8d::FmsRadState st = dh8d::frad_state(fid(), SEC[r]);
  if (st == dh8d::FR_ARCDU) T(v, 4, 8, "ARCDU CTL", C_W, true);      // the mode selector of the ARCDU is not at FMS
  else if (st == dh8d::FR_SBY) T(v, 4, 8, "SBY CTL", C_W, true);
  else if (st == dh8d::FR_FAIL) T(v, 4, 8, "FAIL", C_R, true);
  else if (kind(r) == NAV && dh8d::frad_auto(r - 3)) T(v, 4, 8, "AUTO", C_G, true);
  T(v, 5, 8, "ACT", C_G, true); FLD(v, 5, 11, rad_fmt(r, act_get(r)), C_W, "act", 7);
  T(v, 6, 8, "RCL", C_W, true); T(v, 6, 11, kind(r) == ATC && !rcl(r) ? "----" : rad_fmt(r, rcl(r)), C_C);
  if (kind(r) == ATC) {
    static const dh8d::FmsRadKey K[4] = {dh8d::FK_ATC, dh8d::FK_ALT, dh8d::FK_TCAS, dh8d::FK_VERT};
    static const char *const LAB[4] = {"ATC", "ALT", "TCS", "VRT"};
    for (int i = 0; i < 4; i++) { T(v, 7 + i, 8, LAB[i], lab, true); T(v, 7 + i, 12, dh8d::frad_val(K[i], nullptr), C_C, true); }
    return;
  }
  for (int i = 1; i <= 4; i++) { T(v, 6 + i, 9, F("%d", i), C_W, true); FLD(v, 6 + i, 11, rad_fmt(r, preset(r, i)), C_C, F("p%d", i), 7); }
}
static void tune_lsk(char s, int r, int sub) {
  if (s == 'R' && r == 5) { go_back(); return; }
  if (sub > 1) {
    const ModeKey &m = MODES[sub - 2][s == 'L' ? r - 1 : r + 4];
    if (m.key < 0) return;
    if (const char *e = dh8d::frad_press(fid(), (dh8d::FmsRadKey)m.key)) flash(e);
    return;
  }
  static const int LK[5] = {1, 3, 5, 7, 8}, RK[3] = {2, 4, 6};
  if (s == 'L') { pick(LK[r - 1]); return; }
  if (r <= 3) { pick(RK[r - 1]); return; }
  const int rd = radio(), rc = rcl(rd);     // RCL swaps the recall and the active frequency
  const char *err = nullptr;
  if (!rc || !rad_valid(rd, rc)) flash("INVALID ENTRY"); else if (!act_set(rd, rc, &err)) flash(err);
  set_cursor("act");
}
static void tune_prevnext(int d) { UI.sub = (int)lua_mod(UI.sub - 1 + d, tune_n()) + 1; UI.del_armed = 0; set_cursor(UI.sub == 1 ? "act" : ""); }
static int tune_fields(const char *id, int op, const char *b, const char **err) {
  const int r = radio();
  const bool act = streq(id, "act"), p = kind(r) != ATC && id[0] == 'p' && id[1] >= '1' && id[1] <= '4' && !id[2];
  if (op == FE_HAS) return act || p;
  if (!(act || p) || op == FE_PM) return -1;
  Tune &t = XT.tune;
  if (act) {
    if (!*b) { t.next_cur = kind(r) == ATC ? "act" : "p1"; return 1; }
    const int k = entry(r, b); if (k < 0) { *err = "INVALID ENTRY"; return 0; }
    if (!act_set(r, k, err)) return 0;
    t.next_cur = "act"; return 1;
  }
  const int i = id[1] - '0';
  const char *nxt = i < 4 ? F("p%d", i + 1) : "act";
  if (!*b) { t.next_cur = nxt; return 1; }
  const int k = entry(r, b); if (k < 0) { *err = "INVALID ENTRY"; return 0; }
  set_preset(r, i, k); t.next_cur = nxt; return 1;
}
static const Page P_TUNE = {"TUNE", tune_n, tune_build, tune_lsk, tune_open, nullptr, nullptr, tune_prevnext, nullptr, nullptr, nullptr, tune_fields};
void tune_register() { pages_register(&P_TUNE); pages_register_3000(&P_TUNE); }

}  // namespace fms
}  // namespace avx
}  // namespace dh8
