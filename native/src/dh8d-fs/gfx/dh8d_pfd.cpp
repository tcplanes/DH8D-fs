// dh8d-fs PFD. 760 x 960, y up.
#include <initializer_list>
#include "dh8d_disp.h"
#include "../keep.h"
#include "disp_api.h"
#include "../pwr.h"
#include "../ahrs.h"
#include <MSFS/Render/nanovg.h>

namespace dh8 { namespace avx { namespace fms { int vnav_alert_flags(int fms); } } }
namespace dh8d {
namespace disp { TcasSource tcas_source(); FmsSource fms_source(); }
namespace gfx {
using namespace dh8;
static bool iop_dash(int s) { return iop_lost(s & 1) > 1.2; }
int pfd_msg_bits(int s);
int vbug_side(int s, int i);
bool vbug_v1r_off();
bool vbug_dropped(int s, int i);   // V1 / VR / V2 flown past in the air

extern float TXW;
struct Wide { float o; explicit Wide(float k) : o(TXW) { TXW = k; } ~Wide() { TXW = o; } };

// ---- layout (units) -------------------------------------------------------------------------------------------------
static const float ACX = 312, ACY = 620;   // attitude centre = tape readout level
static const float AHW = 157, ATOP = 195, ABOT = 160;   // half width, top, foot
static const float PPD = 6.55f;                      // units per pitch degree
static const float TAPE_H = 188;                     // half height of both tapes
static const float SX0 = 27, SX1 = 120;   // speed tape (scale line on SX1)
static const float AX0 = 563, AX1 = 642;   // altitude tape (scale line on AX0)
static const float VX = 697;                         // IVSI scale line
static const float HCX = 317, HCY = 204, HR = 165;
static const float PFD_XR = 729;

// flash for the first 5 s of a condition, then steady. id = condition, per side
enum { FL_MIS, FL_IAS, FL_ALT, FL_PITCH, FL_ROLL, FL_HDG, FL_GS, FL_LOC, FL_ALIGN, FL_RA, FL_N };
// radio altitude shown differs from the receiver output, compared during DUAL FD only (failure L:DH8D_FAIL_RA_MISMATCH)
static bool ra_mismatch() { static int l = -1; if (l < 0) l = lv("DH8D_FAIL_RA_MISMATCH"); return FMA.dual_fd && lvg(l) > 0.5; }
static bool flash5(int s, int id, bool on, double secs = 5, double period = 1.0) {
  static double t0[2][FL_N]; static bool was[2][FL_N];
  double &t = t0[s & 1][id]; bool &w = was[s & 1][id];
  if (on && !w) t = now();
  w = on;
  const double a = now() - t;
  return on && (a >= secs || std::fmod(a, period) < period / 2);   // starts lit
}
static void vtext(float x, float y, const char *t, float pitch, float sz, Col c) {   // letters below each other, y = middle of the first one
  for (; *t; t++, y -= pitch) if (*t != ' ') { const char b[2] = {*t, 0}; T(x, y - sz * 0.36f, b, sz, c, g::CENTER); }
}
// LOC / GS of the two receivers differ (afcs.cpp): flags on both PFDs, bit 0 localizer, bit 1 glideslope
static int ils_mismatch() { return FMA.gf_msg == AM_LOC_MISMATCH ? 1 : FMA.gf_msg == AM_GS_MISMATCH ? 2 : 0; }
static int s_ils_mis = 0;
// AHRS alignment of the unit that feeds side s (ahrs.cpp): s left, 0 = aligned
static double align_left(int s) { return NAUX.ahrs_align[att_of(s) & 1]; }

// ================================================================== attitude sphere
// Points (half width, dy from the aircraft symbol), top centre -> foot.
static const float ADI_OL[][2] = {
  {0, 195}, {20, 194}, {40, 191.1}, {50, 188.1}, {58, 185.2}, {73, 178.3}, {80, 175.4}, {88, 171.5}, {98, 165.6}, {107, 158.7},
  {112, 155.8}, {117, 150.9}, {122, 146}, {133, 133.3}, {143, 120.5}, {151, 113.7}, {155, 108.8}, {157, 102.9}, {157.5, 98}, {157.5, 93.1},
  {157, 24.5}, {156, -32}, {155, -80.5}, {153, -83.2}, {150.5, -86.9}, {147.5, -91.4}, {144, -96}, {140.5, -100.6}, {136, -105.1}, {132.5, -109.7}, {127.5, -114.3}, {122.5, -118.9},
  {117.5, -123.4}, {111, -128}, {105, -132.6}, {98.5, -137.1}, {91, -141.7}, {82, -146.3}, {72, -150.9}, {66, -153.6}, {58, -156.3}, {50, -158.2}, {46, -160}};
static const int ADI_OLN = sizeof ADI_OL / sizeof ADI_OL[0];
static const float NOTCH_HW = 40, NOTCH_D = 13;   // radio altitude notch in the foot
static const float SPH_XL = ACX - 157.5f;
static float sphere_left(float dy) {
  if (dy > ADI_OL[0][1] || dy < ADI_OL[ADI_OLN - 1][1]) return 1e9f;
  for (int i = 1; i < ADI_OLN; i++)
    if (dy >= ADI_OL[i][1]) { const float u = (dy - ADI_OL[i][1]) / (ADI_OL[i - 1][1] - ADI_OL[i][1]); return ACX - (ADI_OL[i][0] + (ADI_OL[i - 1][0] - ADI_OL[i][0]) * u); }
  return 1e9f;
}

// 178 u below the symbol +-5
static bool s_ra_notch = true;                     // set by attitude() before the sphere is drawn
static const float FOOT_ARC[][2] = {{40, -161}, {30, -163.2f}, {20, -164.8f}, {10, -165.7f}, {0, -166}};
static const float FOOT_D = 6;                     // arc below the flat foot
static void adi_outline_path(NVGcontext *vg, float cx, float cy) {
  nvgMoveTo(vg, cx, cy + ADI_OL[0][1]);
  if (!s_ra_notch) {
    for (int i = 1; i < ADI_OLN - 1; i++) nvgLineTo(vg, cx + ADI_OL[i][0], cy + ADI_OL[i][1]);
    for (int i = 0; i < 5; i++) nvgLineTo(vg, cx + FOOT_ARC[i][0], cy + FOOT_ARC[i][1]);
    for (int i = 3; i >= 0; i--) nvgLineTo(vg, cx - FOOT_ARC[i][0], cy + FOOT_ARC[i][1]);
    for (int i = ADI_OLN - 2; i >= 1; i--) nvgLineTo(vg, cx - ADI_OL[i][0], cy + ADI_OL[i][1]);
    nvgClosePath(vg);
    return;
  }
  for (int i = 1; i < ADI_OLN; i++) nvgLineTo(vg, cx + ADI_OL[i][0], cy + ADI_OL[i][1]);
  nvgLineTo(vg, cx + NOTCH_HW, cy - ABOT); nvgLineTo(vg, cx + NOTCH_HW, cy - ABOT + NOTCH_D);
  nvgLineTo(vg, cx - NOTCH_HW, cy - ABOT + NOTCH_D); nvgLineTo(vg, cx - NOTCH_HW, cy - ABOT);
  for (int i = ADI_OLN - 1; i >= 1; i--) nvgLineTo(vg, cx - ADI_OL[i][0], cy + ADI_OL[i][1]);
  nvgClosePath(vg);
}

static void pfd_sphere(double pitch, double bank) {
  const float top = ACY + ATOP, bot = ACY - ABOT - (s_ra_notch ? 0 : FOOT_D);
  g::save();
  g::clip(ACX - AHW - 2, bot - 2, 2 * AHW + 4, top - bot + 4);
  g::save();
  g::translate(ACX, ACY);
  g::rotate((float)-bank);
  g::translate(0, (float)-pitch * PPD);
  const float big = 900;
  g::rect(-big, 0, 2 * big, big, SKY);
  g::rect(-big, -big, 2 * big, big, GND);
  g::line(-big, 0, big, 0, WHT, 2.5f);
  // every 5 deg between -30 and 30, numbers at 10 / 20 / 30; beyond it 40, 60, 90 and -45, -60, -90, the marks wider with the angle
  static const int LAD[] = {-90, -60, -45, -30, -25, -20, -15, -10, -5, 5, 10, 15, 20, 25, 30, 40, 60, 90};
  for (int p : LAD) {
    if (std::fabs(p - (float)pitch) > 25.5f) continue;   // ladder window +-25 deg around the aircraft symbol
    const bool lbl_ok = p - (float)pitch < 21.5f && p - (float)pitch > -22.5f;   // labels only when wholly inside
    const float y = p * PPD; const int q = std::abs(p);
    const bool num = q % 10 == 0 || q == 45;
    const float w = !num ? 23.f : q <= 20 ? 39.f : q == 30 ? 47.f : q <= 45 ? 55.f : q == 60 ? 63.f : 71.f;
    g::line(-w, y, w, y, WHT, 2.8f);
    if (num && lbl_ok) { TF(-w - 2, y - 10, 27, WHT, g::RIGHT, "%d", q); TF(w + 2, y - 10, 27, WHT, g::LEFT, "%d", q); if (q >= 40) mark(p > 0 ? "PITCH UP MARK" : "PITCH DN MARK", 0, (float)p, WHT); }
  }
  static const float CHV[][2] = {{42, 57}, {63, 86}, {-32, -43}, {-47, -58}, {-63, -86}};   // tip, arm ends
  for (const auto &c : CHV) {
    const float hw = 34;
    if (std::fabs(c[0] - (float)pitch) > 31 && std::fabs(c[1] - (float)pitch) > 31) continue;   // outside the sphere
    float v[6] = {-hw, c[1] * PPD, 0, c[0] * PPD, hw, c[1] * PPD}; g::polyline(v, 3, RED, 7); mark("CHEVRON", 0, c[0], RED);
  }
  g::restore();
  // drawn without the scissor: in the DU active area the clip edge falls between pixels and its soft edge left a sky / ground hairline
  g::unclip();
  {
    NVGcontext *vg = g::vg();
    nvgBeginPath(vg);
    nvgRect(vg, ACX - AHW - 4, bot - 4, 2 * AHW + 8, top - bot + 8);
    adi_outline_path(vg, ACX, ACY);
    nvgPathWinding(vg, NVG_HOLE);
    nvgFillColor(vg, nvgRGBAf(BG.r, BG.g, BG.b, 1)); nvgFill(vg);
  }
  g::unclip(); g::restore();
}

// ================================================================== flight mode annunciators + AFCS messages
static void fma(int s, const char *mis) {
  const Fma &f = FMA;
  g::line(208, 886, 208, 946, WHT, 3); g::line(532, 886, 532, 946, WHT, 3);
  struct Bx { float x0, y0, x1, y1; };
  Bx bx[16]; int nb = 0;
  auto put = [&](float x, float y, const char *t, float sz, Col c, int al, float maxw, bool vis, bool inv) {
    if (!t || !t[0]) return;
    const float w0 = tw(t, sz), w = std::fmin(w0, maxw);
    const float x0 = al == g::CENTER ? x - w / 2 : al == g::RIGHT ? x - w : x;
    if (vis) {
      if (inv) g::rect(x0 - 4, y - sz * 0.24f, w + 8, sz * 0.98f, c);
      Wide k(w0 > maxw ? TXW * maxw / w0 : TXW); T(x, y, t, sz, inv ? BLK : c, al);
    }
    if (nb < 16) bx[nb++] = inv ? Bx{x0 - 4, y - sz * 0.24f, x0 + w + 4, y + sz * 0.74f} : Bx{x0, y, x0 + w, y + sz * 0.72f};
  };
  // lateral column: active mode green, armed mode white below it, both centred
  put(118, 920, f.lat_txt, 33, GRN, g::CENTER, 160, true, f.lat_new > 0);
  put(118, 884, f.lat_arm_txt, 28, WHT, g::CENTER, 160, true, false);
  // vertical column: active mode at the left edge, the selected IAS / VS at the right one (white dashes while TCS is held)
  if (f.vert == V_IAS || f.vert == V_VS) {
    char v[16]; const bool inv = f.vert_new > 0;
    if (f.tcs) std::snprintf(v, sizeof v, "%s", f.vert == V_IAS ? "---" : "----");
    else if (f.vert == V_IAS) std::snprintf(v, sizeof v, "%.0f", clamp(f.ias_tgt, 0, 999)); else std::snprintf(v, sizeof v, "%+.0f", clamp(std::round(f.vs_tgt / 100) * 100, -9900, 9900));
    if (inv) g::rect(541, 920 - 33 * 0.24f, 166, 33 * 0.98f, GRN);
    put(545, 920, f.vert == V_IAS ? "IAS" : "VS", 33, inv ? BLK : GRN, g::LEFT, 60, true, false);
    put(703, 920, v, 33, inv ? BLK : f.tcs ? WHT : GRN, g::RIGHT, 100, true, false);
  } else put(545, 920, f.vert_txt, 33, GRN, g::LEFT, 184, true, f.vert_new > 0);
  // armed: ALT SEL at the left edge, GS / VNAV at the right one
  { const char *a = f.vert_arm_txt, *sel = std::strstr(a, "ALT SEL");
    if (sel == a && a[0]) { put(545, 884, "ALT SEL", 28, WHT, g::LEFT, 104, true, false); a += 7; while (*a == ' ') a++; put(729, 884, a, 28, WHT, g::RIGHT, 76, true, false); }
    else put(729, 884, a, 28, WHT, g::RIGHT, 184, true, false); }
  // AP / YD engagement: TCS white, AP green, AP / YD INHIBIT white. The yaw damper alone is shown green too
  if (f.tcs) put(172, 830, "TCS", 28, WHT, g::CENTER, 130, true, false);
  else if (f.ap) put(172, 830, "AP", 28, GRN, g::CENTER, 130, true, false);
  else if (f.en_msg) put(172, 830, afcs_msg_text(f.en_msg), 28, WHT, g::CENTER, 130, true, false);
  else if (f.yd) put(172, 830, "YD", 28, GRN, g::CENTER, 130, true, false);
  // HSI / dual mode field, right of the sphere top: CAT 2 FAIL, DUAL OFF yellow, DUAL FD green, else on the other side than the
  // selected one a yellow HSI with an arrow to the selected side
  const bool bl = blink(1.0, 0.5);
  if (f.cat2_fail) put(451, 830, afcs_msg_text(AM_CAT2_FAIL), 28, YEL, g::CENTER, 160, !f.du_flash || bl, false);
  else if (f.du_msg) put(451, 830, afcs_msg_text(f.du_msg), 28, YEL, g::CENTER, 160, !f.du_flash || bl, false);
  else if (f.dual_fd) put(451, 830, "DUAL FD", 28, GRN, g::CENTER, 160, true, false);
  // test outputs L:DH8D_PFDn_HSF: 0 nothing, 1 CAT 2 FAIL, 2 DUAL OFF, 3 DUAL FD, 4 HSI arrow; L:DH8D_PFDn_MISM: 0 none, 1 IAS, 2 ALT, 3 PITCH, 4 ROLL, 5 HDG mismatch
  { static int l_hs[2] = {-2, -2}, l_mm[2]; if (l_hs[0] == -2) { l_hs[0] = lv("DH8D_PFD1_HSF"); l_hs[1] = lv("DH8D_PFD2_HSF"); l_mm[0] = lv("DH8D_PFD1_MISM"); l_mm[1] = lv("DH8D_PFD2_MISM"); }
    lvs(l_hs[s & 1], f.cat2_fail ? 1 : f.du_msg ? 2 : f.dual_fd ? 3 : f.cpl != (s & 1) ? 4 : 0);
    static const char *const MM[5] = {"IAS M", "ALT M", "PITCH M", "ROLL M", "HDG M"}; int m = 0; for (int i = 0; mis && i < 5; i++) if (!std::strncmp(mis, MM[i], std::strlen(MM[i]))) m = i + 1; lvs(l_mm[s & 1], m); }
  if (f.cat2_fail || f.du_msg || f.dual_fd) {}
  else if (f.cpl != (s & 1)) {
    const float w = tw("HSI", 28), x0 = 451 - (w + 32) / 2, xt = f.cpl ? x0 : x0 + 32, xb = f.cpl ? x0 + w + 11 : x0 + 21, xa = f.cpl ? xb + 21 : x0;
    T(xt, 830, "HSI", 28, YEL); mark(f.cpl ? "HSI>" : "<HSI", 451, 840, YEL);
    g::line(xb, 830, xb, 850, YEL, 2.2f); g::line(xb, 850, xa, 840, YEL, 2.2f); g::line(xa, 840, xb, 830, YEL, 2.2f);
    if (nb < 16) bx[nb++] = Bx{x0, 830, x0 + w + 32, 850};
  }
  put(370, 884, f.gf_msg ? afcs_msg_text(f.gf_msg) : mis, 26, YEL, g::CENTER, 300, f.gf_msg ? !f.gf_flash || bl : flash5(s, FL_MIS, mis != nullptr), false);
  put(370, 920, f.gf_msg ? mis : nullptr, 26, YEL, g::CENTER, 300, true, false);
  put(35, 858, afcs_msg_text(f.st_msg), 24, YEL, g::LEFT, 390, !f.st_flash || bl, false);
  put(585, 858, afcs_msg_text(f.fd_msg), 24, f.fd_white ? WHT : YEL, g::CENTER, 284, f.fd_white || !f.fd_flash || bl, false);
  {
    const int nf = nb;
    const Bx fixed[4] = {{206.5f, 886, 209.5f, 946}, {530.5f, 886, 533.5f, 946}, {128, 794, 198, 794 + 24 * 0.72f}, {470, 794, 540, 794 + 24 * 0.72f}};
    int ov = 0;
    auto hit = [](const Bx &a, const Bx &b) { return a.x0 < b.x1 && b.x0 < a.x1 && a.y0 < b.y1 && b.y0 < a.y1; };
    for (int i = 0; i < nf; i++) {
      for (int j = i + 1; j < nf; j++) ov += hit(bx[i], bx[j]);
      for (int k = 0; k < 4; k++) ov += hit(bx[i], fixed[k]);
    }
    static int l_ov[2] = {-2, -2};
    if (l_ov[0] == -2) { l_ov[0] = lv("DH8D_PFD1_FMA_OVL"); l_ov[1] = lv("DH8D_PFD2_FMA_OVL"); }
    lvs(l_ov[s & 1], ov);
  }
}

// ================================================================== speed tape
static double vs_stall() {
  static const double F[5] = {0, 5, 10, 15, 35}, V[5] = {127.7, 116.7, 109.8, 102.2, 98.1};
  static const double K[5] = {1.137, 1.137, 1.13, 1.13, 1.127};
  const double f = clamp(D.flaps_deg, 0, 35);
  double v0 = V[4], k0 = K[4];
  for (int i = 1; i < 5; i++) if (f <= F[i]) { const double u = (f - F[i - 1]) / (F[i] - F[i - 1]); v0 = V[i - 1] + (V[i] - V[i - 1]) * u; k0 = K[i - 1] + (K[i] - K[i - 1]) * u; break; }
  const double w = D.weight_kg > 5000 ? D.weight_kg : 26000;
  // the normal acceleration is filtered (1 s) so turbulence does not shake the band. No G data: 1 g.
  static AV a_g{"G FORCE", "gforce", 0}; static double n_f = 1, n_t = -1;
  const double g = a_g.get(), tn = now();
  if (n_t >= 0 && tn > n_t) n_f = lag(n_f, g > 0.2 ? clamp(g, 0.5, 2.5) : 1.0, 1.0, std::fmin(tn - n_t, 0.5));
  n_t = tn;
  return v0 * std::sqrt(w / 28100.0) * (on(REF_SPD) ? k0 : 1.0) * std::sqrt(D.on_ground ? 1.0 : n_f);
}
// VFE 5 200 / 10 181 / 15 172 / 35 158; VLE 215 (gear down), VLO 200 (gear in transit)
static double vmo_at(double alt) {
  static const double A[6] = {0, 8000, 10000, 18000, 20000, 25000}, V[6] = {245, 245, 282, 286, 275, 248};
  if (alt <= A[0]) return V[0];
  for (int i = 1; i < 6; i++) if (alt <= A[i]) return V[i - 1] + (V[i] - V[i - 1]) * (alt - A[i - 1]) / (A[i] - A[i - 1]);
  return V[5];
}
double vmo_kias(double alt) { return vmo_at(alt); }   // standby instrument (dh8d_misc.cpp)
static double g_vmo_test = 0, g_baro_test = 0;
static double vmax() {
  if (g_vmo_test > 0) return g_vmo_test;
  double v = vmo_at(D.alt[0]);
  const double f = D.flaps_deg;
  if (f > 16) v = std::fmin(v, 158); else if (f > 11) v = std::fmin(v, 172); else if (f > 6) v = std::fmin(v, 181);
  else if (f > 1) v = std::fmin(v, 200);
  const bool down = D.gear[0] > 0.98 && D.gear[1] > 0.98 && D.gear[2] > 0.98, up = D.gear[0] < 0.02 && D.gear[1] < 0.02 && D.gear[2] < 0.02;
  if (!up) v = std::fmin(v, down ? 215 : 200);
  return v;
}
static void roll_digits(float xr, float cy, float sz, double v, int step, int digits, Col c, float pitch_k = 1.05f) {
  // rolling right-hand digits (`digits` digits stepping `step`): drawn as a drum, clipped by the caller
  const double frac = std::fmod(v, step * 10.0) / step;   // 0..10
  const int base = (int)std::floor(frac);
  const float off = (float)(frac - base);
  for (int k = -2; k <= 2; k++) {
    int n = ((base + k) % 10 + 10) % 10;
    char b[8];
    if (digits == 2) std::snprintf(b, sizeof b, "%02d", n * step % 100); else std::snprintf(b, sizeof b, "%d", n);
    T(xr, cy - sz * 0.36f + (k - off) * sz * pitch_k, b, sz, c, g::RIGHT);
  }
}
// carry 0..1 = how far the drum to the right has turned past its last row: this digit slides down by that much and the next one
// comes in from above. blank0: a leading 0 is not shown. The caller clips to the window.
static void drum_digit(float xr, float y, float sz, int d, double carry, float pitch, Col c, bool blank0 = false) {
  for (int k = 0; k <= (carry > 0 ? 1 : 0); k++) {
    const int n = (d + k) % 10;
    if (n || !blank0) TF(xr, y + (float)(k - carry) * pitch, sz, c, g::RIGHT, "%d", n);
  }
}
// its 1 has no foot (ONE_ALT, mkfont.py g_one_alt)
static const char *const ONE_ALT = "\xee\x80\x81";
static void alt_digit(float xc, float yc, float sz, int d, double carry, float pitch, bool blank0 = false) {
  for (int k = 0; k <= (carry > 0 ? 1 : 0); k++) {
    const int n = (d + k) % 10; if (!n && blank0) continue;
    const char t[2] = {(char)('0' + n), 0};
    T(xc, yc - sz * 0.36f + (float)(k - carry) * pitch, n == 1 ? ONE_ALT : t, sz, WHT, g::CENTER);
  }
}
static void flag_box(float cx, float cy, const char *s, Col c, float sz = 30) {
  const float w = tw(s, sz) + 14;
  g::rect(cx - w / 2, cy - sz * 0.62f, w, sz * 1.24f, BLK); box(cx - w / 2, cy - sz * 0.62f, w, sz * 1.24f, c, 2.5f);
  T(cx, cy - sz * 0.36f, s, sz, c, g::CENTER);
}

static int vb_bits[2];
// VBUGS bit 15 + i = label i wholly on the tape
static float vb_clr[2], vb_gap[2], vb_off[2];
static void bug_list(int s, bool fail);
// a value past its limit reads red and turns white again 2 kt inside it
static bool past_limit(int s, double ias, double vmo, double vlow) {
  static bool hi[2], lo[2];
  bool &h = hi[s & 1], &l = lo[s & 1];
  h = ias >= vmo || (h && ias > vmo - 2); l = vlow > 0 && (ias <= vlow || (l && ias < vlow + 2));
  return h || l;
}
static void speed_tape(int s, bool fail) {
  const float y0 = ACY - TAPE_H, y1 = ACY + TAPE_H, cy = ACY, ppk = 4.4f;
  const double ias = std::fmax(D.ias, 30.0);   // tape + readout pegged at 30 kt when slower
  int &vbb = vb_bits[s & 1]; vbb = 0;
  vb_clr[s & 1] = vb_gap[s & 1] = 99; vb_off[s & 1] = 0;
  if (fail) {   // open white rectangle with a red IAS FAIL; the bug values below it stay as dashes
    g::rect(SX0, y0, SX1 - SX0, y1 - y0, BG);
    g::line(SX0, y1, SX1 + 13, y1, WHT, 2.8f); g::line(SX0, y0, SX1 + 13, y0, WHT, 2.8f); g::line(SX1, y0, SX1, y1, WHT, 2.8f);
    vtext((SX0 + SX1) / 2, cy + 131, "IAS FAIL", 37.5f, 34, RED); mark("IAS FAIL", (SX0 + SX1) / 2, cy, RED);
    bug_list(s, true); return;
  }
  g::rect(SX0, y0, SX1 - SX0, y1 - y0, TAPE);
  g::save(); g::clip(SX0, y0, SPH_XL - 1 - SX0, y1 - y0);
  g::line(SX1, y0, SX1, y1, WHT, 2.5f);
  for (int k = (int)(ias / 10) * 10 - 50; k <= ias + 50; k += 10) {
    if (k < 30 || k > 500) continue;
    const float ky = cy + (float)(k - ias) * ppk;
    g::line(SX1 - (k % 20 == 0 ? 11 : 6), ky, SX1, ky, WHT, 2.5f);   // long tick at the numerals, short between
    if (k % 20 == 0) { Wide w(1.062f); TF(SX0 + (SX1 - SX0) * 0.78f, ky - 10, 28, WHT, g::RIGHT, "%d", k); }   // numerals end just left of the ticks
  }
  // high speed limit barber pole (VMO / VFE / VLE / VLO)
  const float vy = cy + (float)(vmax() - ias) * ppk;
  if (vy < y1) { g::rect(SX1 - 1, vy, 14, y1 - vy, RED); for (float yy = vy + 9; yy < y1; yy += 26) g::rect(SX1 + 2, yy, 8, std::fmin(20.f, y1 - yy), BLK); }
  // low speed cue: red / black from the stall warning speed to the foot of the tape (not on the ground); CUE when neither stall
  // protection module supplies it
  double vlow = 0; bool cue = false;
  if (!D.on_ground) {
    if (W2.spm_fail[0] && W2.spm_fail[1]) cue = true;
    else {
      const double vss = vs_stall();
      { static int l_vss = -2; if (l_vss == -2) l_vss = lv("DH8D_PFD_VSS"); lvs(l_vss, vss); }
      vlow = vss * 1.06;
      const float ly = cy + (float)(vlow - ias) * ppk;
      if (ly > y0) { g::rect(SX1 - 1, y0, 14, ly - y0, RED); for (float yy = ly - 9; yy > y0; yy -= 26) { const float yb = std::fmax(yy - 20.f, y0); g::rect(SX1 + 2, yb, 8, yy - yb, BLK); } }
    }
  }
  if (cue) { g::rect(SX1 - 30, y0 + 1, 20, 74, TAPE); vtext(SX1 - 20, y0 + 60, "CUE", 23, 26, YEL); mark("CUE", SX1 - 20, y0 + 37, YEL); }
  {
    static const char *VN[3] = {"V1", "VR", "V2"};
    const float LX = SX1 + 4, LSZ = 25, CAP = LSZ * 0.35f, P = 21, D = 25, TW = 25;   // label x / size / half cap / pitch,
    float lt[3], ly[3], tt[2]; int li[3], ti[2], nl = 0, nt = 0;                        // label-triangle pitch, triangle width
    for (int i = 0; i < 5; i++) {   // labels by speed (exact y lt, drawn y ly), triangles
      const int v = vbug_side(s, i); if (v <= 0 || (i < 2 && vbug_v1r_off()) || (i < 3 && vbug_dropped(s, i)) || iop_dash(s)) continue;
      const float t = cy + (float)(v - ias) * ppk;
      if (t < y0 || t > y1) continue;
      vbb |= 1 << i;
      if (i >= 3) { tt[nt] = t; ti[nt++] = i; continue; }
      int k = nl++;
      while (k > 0 && lt[k - 1] > t) { lt[k] = lt[k - 1]; li[k] = li[k - 1]; k--; }   // equal speeds keep the V1 VR V2 order
      lt[k] = t; li[k] = i;
    }
    if (nt == 2 && tt[1] < tt[0]) { std::swap(tt[0], tt[1]); std::swap(ti[0], ti[1]); }
    // label layout: labels keep their order and a pitch P, each in one of the free bands between the triangles (D from a
    // triangle) and the tape ends; per band the least-squares shift (isotonic fit of t - j P, clamped into the band); of all
    // label-to-band assignments the least total squared shift wins (<= 10 of them)
    float lo[3], hi[3], best = 1e30f; const int nb = nt + 1;
    for (int b = 0; b < nb; b++) { lo[b] = b ? tt[b - 1] + D : y0 + P / 2; hi[b] = b < nt ? tt[b] - D : y1 - P / 2; }
    for (int c = 0; c < 27; c++) {
      const int bd[3] = {c % 3, c / 3 % 3, c / 9};
      bool ok = true;
      for (int k = 0; k < 3; k++) ok = ok && (k >= nl ? bd[k] == 0 : bd[k] < nb && (!k || bd[k] >= bd[k - 1]));
      float y[3], cost = 0;
      for (int k = 0; k < nl && ok;) {
        int e = k; while (e + 1 < nl && bd[e + 1] == bd[k]) e++;
        const float za = lo[bd[k]], zb = hi[bd[k]] - (e - k) * P;
        if (zb < za) { ok = false; break; }
        float z[3], w[3]; int g = 0;   // pool adjacent violators
        for (int j = 0; j <= e - k; j++) {
          z[g] = lt[k + j] - j * P; w[g++] = 1;
          while (g > 1 && z[g - 2] > z[g - 1]) { z[g - 2] = (z[g - 2] * w[g - 2] + z[g - 1] * w[g - 1]) / (w[g - 2] + w[g - 1]); w[g - 2] += w[g - 1]; g--; }
        }
        for (int q = 0, j = 0; q < g; q++) for (int r = 0; r < (int)w[q]; r++, j++) y[k + j] = (float)clamp(z[q], za, zb) + j * P;
        for (int j = k; j <= e; j++) cost += (y[j] - lt[j]) * (y[j] - lt[j]);
        k = e + 1;
      }
      if (ok && cost < best) { best = cost; for (int k = 0; k < nl; k++) ly[k] = y[k]; }
    }
    if (best > 1e29f) for (int k = 0; k < nl; k++) ly[k] = lt[k];   // no room at all (crowded between triangles): unshifted
    // draw: triangles, then ticks + leaders + labels; test values (clearance to the sphere, gap between marks, shift)
    float &clr = vb_clr[s & 1], &gap = vb_gap[s & 1], &off = vb_off[s & 1];
    float bx[5][3]; int nbx = 0;   // drawn marks: bottom, top, right edge
    for (int k = 0; k < nt; k++) {
      const float t = tt[k];
      if (ti[k] == 3) g::tri(SX1 + 1, t, SX1 + 1 + TW, t + 14, SX1 + 1 + TW, t - 14, CYN);
      else { float tp[6] = {SX1 + 2, t, SX1 + TW, t + 12.5f, SX1 + TW, t - 12.5f}; g::polyline(tp, 3, CYN, 2.5f, true); }
      bx[nbx][0] = t - 14; bx[nbx][1] = t + 14; bx[nbx++][2] = SX1 + 2.25f + TW;
    }
    for (int k = 0; k < nl; k++) {
      const float t = lt[k], y = ly[k];
      g::line(SX1 - 5, t, SX1 + 2.5f, t, CYN, 3);
      if (std::fabs(y - t) > 1.5f) { float lp[6] = {SX1 + 2, t, SX1 + 2, y, LX - 0.5f, y}; g::polyline(lp, 3, CYN, 2, false); }   // shifted: leader from the tick
      T(LX, y - CAP, VN[li[k]], LSZ, CYN);
      off = std::fmax(off, std::fabs(y - t));
      // right edge: the drawn width, at least two cells of the fixed-pitch face
      bx[nbx][0] = y - CAP - 0.5f; bx[nbx][1] = y + CAP + 0.5f; bx[nbx++][2] = LX + std::fmax(tw(VN[li[k]], LSZ), LSZ * 1.12f);
      if (bx[nbx - 1][0] >= y0 && bx[nbx - 1][1] <= y1) vbb |= 1 << (15 + li[k]);   // label wholly on the tape
    }
    for (int k = 0; k < nbx; k++) {
      for (float yy : {bx[k][0], (bx[k][0] + bx[k][1]) / 2, bx[k][1]}) clr = std::fmin(clr, sphere_left(yy - ACY) - bx[k][2]);
      for (int j = 0; j < k; j++) gap = std::fmin(gap, std::fmax(bx[k][0] - bx[j][1], bx[j][0] - bx[k][1]));
    }
  }
  if (FMA.vert == V_IAS) {   // IAS target bug (magenta)
    const float by = (float)clamp(cy + (FMA.ias_tgt - ias) * ppk, y0, y1);
    float bp[10] = {SX1, by, SX1 + 10, by + 10, SX1 + 18, by + 10, SX1 + 18, by - 10, SX1 + 10, by - 10};
    g::poly(bp, 5, MAG);
  }
  // airspeed trend vector: white arrow from the readout to the speed expected in 10 s
  const double trend = D.accel * 10;
  if (D.trend_on && D.ias > 35 && std::fabs(trend) >= 1) {   // also on the take-off roll; none below 1 kt
    const float ty = cy + (float)clamp(trend, -42, 42) * ppk, k = trend > 0 ? 1.f : -1.f;
    if (k * (ty - cy) > 11) g::line(SX1 - 8, cy, SX1 - 8, ty - k * 10, WHT, 3);
    float ah[6] = {SX1 - 8, ty, SX1 - 15, ty - k * 13, SX1 - 1, ty - k * 13};
    g::polyline(ah, 3, WHT, 2.2f, true);
  }
  g::unclip(); g::restore();
  // end caps: white lines closing the tape top and bottom, running 10 units past the scale line
  g::line(SX0, y1, SX1 + 13, y1, WHT, 2.8f); g::line(SX0, y0, SX1 + 13, y0, WHT, 2.8f);
  // readout: black box with a pointer onto the scale line; left corners cut
  const float bx = SX0 + 5, bw = 59, bh = 38, xt = SX0 + 81;
  float p[14] = {bx + 5, cy - bh / 2, bx + bw, cy - bh / 2, xt, cy, bx + bw, cy + bh / 2, bx + 5, cy + bh / 2, bx, cy + bh / 2 - 5, bx, cy - bh / 2 + 5};
  g::poly(p, 7, BLK); g::polyline(p, 7, WHT, 3, true);   // outline as heavy as the digit strokes
  g::line(xt, cy, SX1 + 14, cy, WHT, 2.5f);
  const Col rc = past_limit(s, ias, vmax(), vlow) ? RED : WHT;
  mark("IAS", (bx + xt) / 2, cy, rc);
  const double iv = ias;
  Wide wide_digits(1.125f);   // readout digits (to the end of the function)
  const float dw = tw("0", 32);
  if (iv >= 10) {
    const int tens = (int)(iv / 10) % 10, hun = (int)(iv / 100);
    const double r1 = std::fmod(iv, 10.0), c_t = r1 > 9 ? r1 - 9 : 0, c_h = tens == 9 ? c_t : 0;
    g::save(); g::clip(bx, cy - bh / 2 + 2, bw - 3 - dw, bh - 4);
    drum_digit(bx + bw - 3 - dw, cy - 11, 32, tens, c_t, 34, rc);
    drum_digit(bx + bw - 3 - 2 * dw, cy - 11, 32, hun, c_h, 34, rc, true);
    g::unclip(); g::restore();
  }
  g::save(); g::clip(bx + bw - 4 - dw, cy - bh / 2 + 2, dw + 4, bh - 4);
  roll_digits(bx + bw - 3, cy + 1, 32, iv, 1, 1, rc, 1.0f);
  g::unclip(); g::restore();
  if (flash5(s, FL_IAS, pfd_msg_bits(s) & disp::PM_IAS_MIS)) flag_box((SX0 + SX1) / 2 - 6, cy + 37, "IAS", YEL, 26);   // the two air data computers differ
  bug_list(s, false);
}
// bug values: V2 / VR / V1 stack up from the tape foot, #1 / #2 symbols under the tape; the bug being set is boxed. Air data
// invalid: V values out of view, three white dashes at the #1 / #2 symbols
static void bug_list(int s, bool fail) {
  const float y0 = ACY - TAPE_H;
  Wide wide_digits(1.125f);
  int &vbb = vb_bits[s & 1];
  const int bs = bug_sel(s);
  float vy0 = y0 + 10;
  int nv = 0;
  auto vlisted = [&](int i) { if (fail || (i < 2 && vbug_v1r_off()) || iop_dash(s)) return false; return i == bs || (vbug_side(s, i) > 0 && !vbug_dropped(s, i)); };
  for (int i = 0; i < 3; i++) if (vlisted(i)) nv++;
  if (nv > 0) g::rect(SX0, y0 + 1, SX1 - SX0 - 7, 6 + nv * 31, BLK);   // the list sits on a black field covering the tape foot
  for (int i = 2; i >= 0; i--) {
    const int v = vbug_side(s, i);
    if (!vlisted(i)) continue;
    static const char *BL[3] = {"1", "R", "2"};
    if (i == bs) { if (v > 0) g::rect(SX1 - 62, vy0 - 5, 50, 28, CYN); else box(SX1 - 62, vy0 - 5, 50, 28, CYN, 2); }
    vbb |= (1 << (5 + i)) | (i == bs ? 1 << (10 + i) : 0);
    T(SX0 + 4, vy0, "V", 24, CYN); T(SX0 + 4 + tw("V", 24) + 1, vy0 - 4, BL[i], 18, CYN);   // V with a lowered small 1 / R / 2
    if (v > 0) TF(SX1 - 14, vy0, 25, i == bs ? BLK : CYN, g::RIGHT, "%d", v);
    vy0 += 31;
  }
  for (int i = 3; i < 5; i++) {
    const float ry = y0 - 28 - (i - 3) * 31;
    const bool lost = fail || iop_dash(s); const int v = lost ? 0 : vbug_side(s, i);
    if (v <= 0 && i != bs && !lost) continue;
    if (lost) T(SX0 + 34, ry, "---", 25, WHT, g::LEFT);   // white dashes, the symbols stay
    if (i == bs && !lost) { if (v > 0) g::rect(SX0 + 29, ry - 5, 60, 28, CYN); else box(SX0 + 29, ry - 5, 60, 28, CYN, 2); }
    vbb |= (1 << (5 + i)) | (i == bs ? 1 << (10 + i) : 0);
    if (i == 3) g::tri(SX0 + 16, ry + 20, SX0 + 5, ry + 1, SX0 + 27, ry + 1, CYN);
    else { float tp[6] = {SX0 + 16, ry + 20, SX0 + 5, ry + 1, SX0 + 27, ry + 1}; g::polyline(tp, 3, CYN, 2.5f, true); }
    if (v > 0) TF(SX0 + 33, ry, 25, i == bs ? BLK : CYN, g::LEFT, "%d", v);   // value right after the symbol
  }
}

// baro unit per side: L:DH8D_BARO_IN1 / 2 = 1 shows inches (EFB option), else hPa
static bool min_below(int s);
static bool min_lit(int s);
static bool baro_in(int s) {
  static int id[2] = {-2, -2};
  if (id[0] == -2) { id[0] = lv("DH8D_BARO_IN1"); id[1] = lv("DH8D_BARO_IN2"); }
  return lvg(id[s & 1]) > 0.5;
}
// ================================================================== altitude tape, baro, IVSI
static void alt_tape(int s, bool fail) {
  const float y0 = ACY - TAPE_H, y1 = ACY + TAPE_H, cy = ACY, ppf = 0.348f;
  const int ad = adc_of(s);
  const double alt = D.alt[ad];
  g::rect(AX0, y0, AX1 - AX0, y1 - y0, fail ? BG : TAPE);
  if (fail) {   // open white rectangle with a red ALT FAIL
    g::line(AX0 - 14, y1, AX1, y1, WHT, 2.8f); g::line(AX0 - 14, y0, AX1, y0, WHT, 2.8f); g::line(AX0, y0, AX0, y1, WHT, 2.8f);
    vtext((AX0 + AX1) / 2 + 6, cy + 131, "ALT FAIL", 37.5f, 34, RED); mark("ALT FAIL", (AX0 + AX1) / 2, cy, RED);
  } else {
    g::save(); g::clip(AX0 - 20, y0, AX1 - AX0 + 20, y1 - y0);
    // ground band: below the radio altitude zero, from 550 ft
    if ((D.ra < 550 || D.on_ground) && !(pfd_msg_bits(s) & disp::PM_RA_FAIL)) {
      const float gy = cy - (float)std::fmax(D.on_ground ? 0 : D.ra, 0) * ppf;
      if (gy > y0) g::rect(AX0 + 2, y0, AX1 - AX0 - 2, gy - y0, GND);
    }
    g::line(AX0, y0, AX0, y1, WHT, 2.5f);
    for (int k = (int)(alt / 100) * 100 - 600; k <= alt + 600; k += 100) {
      const float ky = cy + (float)(k - alt) * ppf;
      g::line(AX0, ky, AX0 + (k % 500 == 0 ? 16 : 9), ky, WHT, 2.5f);
      if (k % 500 == 0) TF(AX0 + 74, ky - 11, 30, WHT, g::RIGHT, "%d", std::abs(k) / 100);
    }
    for (int i = 0; i < 3; i++) { static const char *NG[3] = {"N", "E", "G"}; T(AX0 + 30, cy + (float)(0 - alt) * ppf - 68 - 24 * i - 11, NG[i], 30, WHT, g::CENTER); }
    // DH / MDA bug: cyan, at the set altitude yellow (flashing for 3 s, then steady). A DH stands at its height above the ground
    { const double mda = mda_ft(s), dh = dh_ft(s), at = mda > 0 ? mda : dh > 0 && D.ra < 2500 && !D.on_ground ? alt - D.ra + dh : 0;
      const float my = cy + (float)(at - alt) * ppf;
      if ((mda > 0 || (dh > 0 && at != 0)) && my > y0 && my < y1) {
        const Col c = min_below(s) ? YEL : CYN;
        if (!min_below(s) || min_lit(s)) { g::tri(AX0 + 3, my, AX0 - 12, my + 10, AX0 - 12, my - 10, c); g::line(AX0, my, AX1, my, c, 3.5f); }
        mark("MIN BUG", AX0, my, c);
      } }
    const float sy = (float)clamp(cy + (S.ap.alt_sel - alt) * ppf, y0, y1);
    { const Col bc = FMA.alt_alert ? YEL : CYN; const float xb = AX0 - 10;
      const float bp[14] = {xb, sy + 19, AX0 + 2, sy + 19, AX0 + 2, sy - 19, xb, sy - 19, xb, sy - 4, xb + 5, sy, xb, sy + 4};
      g::poly(bp, 7, bc); }
    g::unclip(); g::restore();
    // end caps
    g::line(AX0 - 14, y1, AX1, y1, WHT, 2.8f); g::line(AX0 - 14, y0, AX1, y0, WHT, 2.8f);
    // main window 42 high, drum window 96
    const float bx = AX0 + 11, bxe = 639, dxe = 680, bh = 42, dh = 96;   // 76 / 41 kept so two thousands digits fit
    float q[18] = {AX0, cy, bx, cy + bh / 2, bxe, cy + bh / 2, bxe, cy + dh / 2, dxe, cy + dh / 2,
                   dxe, cy - dh / 2, bxe, cy - dh / 2, bxe, cy - bh / 2, bx, cy - bh / 2};
    g::rect(bx, cy - bh / 2, bxe - bx, bh, BLK); g::rect(bxe, cy - dh / 2, dxe - bxe, dh, BLK); g::tri(AX0, cy, bx + 1, cy + bh / 2, bx + 1, cy - bh / 2, BLK);
    g::polyline(q, 9, WHT, 3, true);
    g::line(AX0 - 17, cy, AX0, cy, WHT, 2.5f);
    const double aa = std::fabs(alt);
    const int hund = (int)(aa / 100) % 10, thou = (int)(aa / 1000);
    // Ten thousands and thousands are 1.12 x the other digits, all on one centre height; centres 23.4 / 45.5 / 68.8 / 86.8 / 102.9 from
    // the scale line: the hundreds stand right in front of the drum; cap 19.9; its 1 has no foot.
    const double r100 = std::fmod(aa, 100.0), c_h = r100 > 82 ? (r100 - 82) / 18 : 0;
    const double c_t = hund == 9 ? c_h : 0, c_tt = thou % 10 == 9 ? c_t : 0;
    // The hatch stands for a zero in the ten-thousands place
    const float SZ = 28.5f, SZT = 32, PITCH = 31, ROW = 28.5f;
    const float x5 = AX0 + 23.4f, x4 = AX0 + 45.5f, x3 = AX0 + 68.8f, x1 = AX0 + 102.9f;
    g::save(); g::clip(bx - 2, cy - bh / 2 + 2, bxe - bx + 3.5f, bh - 4);
    alt_digit(x3, cy, SZ, hund, c_h, ROW);
    if (alt < -10) {   // NEG left of the digits
      for (int i = 0; i < 3; i++) { const char b[2] = {"NEG"[i], 0}; T(x5 - 8, cy + 6 - 13 * i - 5, b, 15, WHT, g::CENTER); }
      mark("NEG", x5 - 8, cy, WHT);
      if (thou > 0) alt_digit(x4, cy, SZT, thou % 10, c_t, ROW);
    } else {
      alt_digit(x4, cy, SZT, thou % 10, c_t, ROW, thou == 0);
      if (thou >= 10) alt_digit(x5, cy, SZT, thou / 10, c_tt, ROW);
      else {   // white like the digits; it slides out for the 1
        const float dy = (float)(-c_tt * 40);
        if (c_tt > 0) T(x5, cy - SZT * 0.36f + dy + 40, ONE_ALT, SZT, WHT, g::CENTER);
        g::clip(AX0 + 11, cy - 14 + dy, 23, 28);
        for (int k = -2; k < 4; k++) g::line(AX0 + 4 + k * 10, cy - 14 + dy, AX0 + 22 + k * 10, cy + 14 + dy, WHT, 3.4f);
      }
    }
    g::unclip(); g::restore();
    g::save(); g::clip(bxe + 2, cy - dh / 2 + 3, dxe - bxe - 4, dh - 6);
    { Wide w(1.035f); roll_digits(x1 + tw("0", SZ) / 2, cy, SZ, aa, 20, 2, WHT, PITCH / SZ); }   // cells 16.1 wide, rows 31 apart
    g::unclip(); g::restore();
    // metric readout (overhead ALT UNITS FT+M, L:DH8D_ALT_UNITS = 1): boxed metres above the drum, 5 m steps
    static int lv_mu = -2; if (lv_mu == -2) lv_mu = lv("DH8D_ALT_UNITS");
    if (lvg(lv_mu) > 0.5) {
      const float my = cy + dh / 2 + 6, mw = dxe - bx;
      g::rect(bx, my, mw, 32, BLK); box(bx, my, mw, 32, WHT, 2);
      TF(dxe - 26, my + 4, 26, WHT, g::RIGHT, "%.0f", std::round(alt * 0.3048 / 5) * 5);
      T(dxe - 22, my + 5, "M", 21, CYN);
    }
    if (flash5(s, FL_ALT, pfd_msg_bits(s) & disp::PM_ALT_MIS)) flag_box((AX0 + AX1) / 2 + 6, cy + 37, "ALT", YEL, 26);   // the two air data computers differ
  }
  const Col sc = FMA.alt_alert ? YEL : CYN;
  if (fail || !FMA.alt_sel_ok) T(AX1, y1 + 12, "-----", 30, WHT, g::RIGHT);
  else TF(AX1, y1 + 12, 30, sc, g::RIGHT, "%.0f", S.ap.alt_sel);
  { const NavSrc &nv = NS[s & 1]; const FmsView &fv = FMSVN[nv.rx >= 3 ? 1 : 0];
    if (nv.rx >= 2 && S.ap.vnav && fv.on && fv.vnav_tgt > 0) { char b[12]; std::snprintf(b, sizeof b, "%.0f", fv.vnav_tgt); T(std::fmin(664.f, 727.f - tw(b, 26.5f)), y1 + 13, b, 26.5f, MAG); } }
  // baro below
  // one line in the selected unit: cyan value, white unit (standard setting reads 1013 HPA / 29.92 IN); four white dashes when invalid
  if (fail) T(AX0 + 21, 403, "----", 28, WHT, g::CENTER);
  else {
    const double mb = g_baro_test > 0 ? g_baro_test : S.ap.baro[s] > 700 ? S.ap.baro[s] : D.baro_mb[ad];
    char bv[16]; const bool in = baro_in(s);
    if (in) std::snprintf(bv, sizeof bv, "%.2f", mb * 0.0295299830714); else std::snprintf(bv, sizeof bv, "%.0f", mb);
    const char *bu = in ? "IN" : "HPA";
    const float wv = tw(bv, 28), wu = tw(bu, 26), x0 = AX0 + 21 - (wv + 8 + wu) / 2;
    T(x0, 403, bv, 28, CYN); T(x0 + wv + 8, 404, bu, 26, WHT);
  }
}

static float vsi_y(double fpm) {
  // nonlinear: 1000 -> 83, 2000 -> 115.5, 4000 -> 146.5 units, parked at 5000
  const double a = std::fmin(std::fabs(fpm), 5000);
  const double f = a <= 1000 ? a / 1000 * 83 : a <= 2000 ? 83 + (a - 1000) / 1000 * 32.5 : 115.5 + (a - 2000) / 2000 * 31;
  return (float)(fpm < 0 ? -f : f);
}
static void ivsi(int s, bool fail) {
  const float cy = ACY;
  // dark blue-grey band only right of the scale line, its outer edge cut back toward the ends
  float shape[12] = {VX, cy - 162, VX + 17, cy - 162, VX + 35, cy - 117, VX + 35, cy + 117, VX + 17, cy + 162, VX, cy + 162};
  g::poly(shape, 6, TAPE_D);
  // TCAS RA bands (W2: fly-to band green, red outside)
  if (W2.tcas_ra && !fail) {
    const float g0 = cy + vsi_y(W2.ra_vs_lo), g1 = cy + vsi_y(W2.ra_vs_hi);
    g::rect(VX + 2, cy - 160, 12, g0 - (cy - 160), RED); g::rect(VX + 2, g1, 12, cy + 160 - g1, RED);
    g::rect(VX + 2, g0, 12, g1 - g0, GRN);
  } else if (W2.tcas_test && !fail) {   // self test: green 0 to +250, red below 0 and above +2000 ft/min
    const float z = cy + vsi_y(0), g1 = cy + vsi_y(250), r1 = cy + vsi_y(2000);
    g::rect(VX + 2, cy - 160, 12, z - (cy - 160), RED); g::rect(VX + 2, r1, 12, cy + 160 - r1, RED);
    g::rect(VX + 2, z, 12, g1 - z, GRN); mark("VS TEST", VX + 8, z, GRN);
  }
  if (fail) {   // open white frame with a red IVSI FAIL
    g::rect(VX - 2, cy - 164, 40, 328, BG);
    g::line(VX - 4, cy - 162, VX - 4, cy + 162, WHT, 2.8f); g::line(VX - 4, cy + 162, VX + 32, cy + 162, WHT, 2.8f); g::line(VX - 4, cy - 162, VX + 32, cy - 162, WHT, 2.8f);
    vtext(VX + 16, cy + 138, "IVSI FAIL", 34.5f, 30, RED); mark("IVSI FAIL", VX + 16, cy, RED); return;
  }
  g::line(VX, cy - 162, VX, cy + 162, WHT, 2.5f);
  g::line(VX - 1, cy + 162, VX + 17, cy + 162, WHT, 2.5f); g::line(VX - 1, cy - 162, VX + 17, cy - 162, WHT, 2.5f);
  for (int k : {-4000, -2000, -1000, 1000, 2000, 4000}) {
    const float ky = cy + vsi_y(k);
    g::line(VX, ky, VX + 14, ky, WHT, 2.5f);
    TF(VX - 9.5f, ky - 9.3f, 24, WHT, g::RIGHT, "%d", std::abs(k) / 1000);
  }
  for (int k : {-500, 500, -1500, 1500, -3000, 3000}) { const float ky = cy + vsi_y(k); g::line(VX, ky, VX + (std::abs(k) == 3000 ? 14 : 7), ky, WHT, std::abs(k) == 3000 ? 2.5f : 1.5f); }
  g::line(VX, cy, VX + 21, cy, WHT, 2.5f);   // long zero mark
  const double vs = D.vs;
  const bool red = W2.tcas_ra && (vs < W2.ra_vs_lo || vs > W2.ra_vs_hi);
  const float py = cy + vsi_y(vs);
  // pointer aimed at a pivot 94 right of the scale line, always drawn to the outer edge of the band; a stem runs from the zero mark to it
  const float slope = (cy - py) / 94, SX = 13.5f;
  g::line(VX + SX, cy, VX + SX, py + slope * SX, red ? RED : WHT, 3);
  g::line(VX, py, VX + 35, py + slope * 35, red ? RED : WHT, 3.4f);
  if (FMA.vert == V_VS) {   // selected rate: cyan bug on the scale line, notched on the left
    const float by = cy + vsi_y(std::fmax(-4000.0, std::fmin(4000.0, FMA.vs_tgt)));
    float up[8] = {VX - 7.4f, by + 19, VX + 1.5f, by + 19, VX + 1.5f, by, VX - 1.5f, by}, dn[8] = {VX - 1.5f, by, VX + 1.5f, by, VX + 1.5f, by - 19, VX - 7.4f, by - 19};
    float u2[6] = {VX - 7.4f, by + 19, VX - 1.5f, by, VX - 7.4f, by + 5}, d2[6] = {VX - 7.4f, by - 5, VX - 1.5f, by, VX - 7.4f, by - 19};
    g::poly(up, 4, CYN); g::poly(u2, 3, CYN); g::poly(dn, 4, CYN); g::poly(d2, 3, CYN);
  }
  if (std::fabs(vs) >= 100) TF(PFD_XR, vs > 0 ? cy + 180 : cy - 197, 25, red ? RED : WHT, g::RIGHT, "%.1f", std::fmin(std::fabs(vs), 9900) / 1000);   // digital rate (x 1000 fpm) above / below the scale
}

// ================================================================== minimums
// below the set DH (until 100 ft above it again) or MDA; the box and the bug flash for 3 s, lit first, then stay
static bool g_min[2][2]; static double g_min_t[2];
static void min_update(int s) {
  s &= 1;
  const double dh = dh_ft(s), mda = mda_ft(s), ra = D.ra, alt = D.alt[adc_of(s)];
  const int b = pfd_msg_bits(s); const bool was = g_min[s][0] || g_min[s][1];
  g_min[s][0] = dh > 0 && !D.on_ground && !(b & disp::PM_RA_FAIL) && ra < (g_min[s][0] ? dh + 100 : dh);
  g_min[s][1] = mda > 0 && !D.on_ground && !(b & disp::PM_ALT_FAIL) && alt < mda;
  if (!was && (g_min[s][0] || g_min[s][1])) g_min_t[s] = now();
}
static bool min_below(int s) { return g_min[s & 1][0] || g_min[s & 1][1]; }
static bool min_lit(int s) { const double a = now() - g_min_t[s & 1]; return a >= 3 || std::fmod(a, 1.0) < 0.5; }

static const float VB_HW = 110, VB_TOP = -17, VB_BOT = -36.5f, VB_IX = 87, VB_IY = -31;
static void fd_vbar(float x, float y, float roll, Col c) {
  static const Col EDGE = {0.20f, 0.03f, 0.22f, 1};
  g::save(); g::translate(x, y); g::rotate(roll);
  for (int sd = -1; sd <= 1; sd += 2) {
    const float p[10] = {0, 2, sd * VB_HW, VB_TOP, sd * VB_HW, VB_BOT, sd * VB_IX, VB_IY, 0, -1.5f};
    g::poly(p, 5, c); g::polyline(p, 5, EDGE, 1.7f, true);
    g::line(sd * VB_HW, VB_TOP, sd * VB_IX, VB_IY, EDGE, 1.7f);
  }
  g::restore();
}
// offset range of the V-bar for its roll angle: the whole V stays inside the sphere outline (ADI_OL; table checked offline
// for every 1 deg of roll, 3 u margin)
static void vbar_range(float roll, float &lo, float &hi) {
  static const float LO[5] = {-83, -70, -60, -52, -47}, HI[5] = {163, 142, 124, 109, 98};   // |roll| 0, 10, 20, 30, 40 deg
  const float k = std::fmin(std::fabs(roll), 40.f) / 10.f;
  const int i = k >= 3 ? 3 : (int)k;
  const float f = k - (float)i;
  lo = LO[i] + (LO[i + 1] - LO[i]) * f; hi = HI[i] + (HI[i + 1] - HI[i]) * f;
}
static void delta_symbol(float cx, float cy) {
  static const float P[14] = {0, 0, 86, -30.5f, 31, -30.5f, 31, -24.5f, -31, -24.5f, -31, -30.5f, -86, -30.5f};
  float p[14], q[14];
  for (int i = 0; i < 14; i += 2) { p[i] = cx + P[i]; p[i + 1] = cy + P[i + 1]; }
  for (int i = 0; i < 7; i++) {   // inset corner = vertex + (n0 + n1) * d / (1 + n0.n1), n = inward unit normals of its edges
    const int a = (i + 6) % 7, b = (i + 1) % 7;
    float ux = P[2 * i] - P[2 * a], uy = P[2 * i + 1] - P[2 * a + 1], vx = P[2 * b] - P[2 * i], vy = P[2 * b + 1] - P[2 * i + 1];
    const float lu = std::sqrt(ux * ux + uy * uy), lv = std::sqrt(vx * vx + vy * vy);
    ux /= lu; uy /= lu; vx /= lv; vy /= lv;
    const float n0x = uy, n0y = -ux, n1x = vy, n1y = -vx, k = 2.4f / (1 + n0x * n1x + n0y * n1y);   // clockwise: inward = right
    q[2 * i] = p[2 * i] + (n0x + n1x) * k; q[2 * i + 1] = p[2 * i + 1] + (n0y + n1y) * k;
  }
  g::poly(p, 7, WHT);
  g::poly(q, 7, BLK);
  const float cr[6] = {cx - 57, cy - 26, cx, cy - 13.5f, cx + 57, cy - 26};
  g::polyline(cr, 3, WHT, 1.8f); g::line(cx, cy - 2, cx, cy - 13.5f, WHT, 1.8f);
  for (int sd = -1; sd <= 1; sd += 2) {
    const float x0 = cx + sd * AHW, x1 = cx + sd * (AHW - 11);
    g::rect(std::fmin(x0, x1), cy - 11, 11, 9, BLK);
    const float m[8] = {x0, cy - 2, x1, cy - 2, x1, cy - 11, x0, cy - 11}; g::polyline(m, 4, WHT, 2.2f);
  }
}
static void attitude(int s, bool att_fail) {
  const float cx = ACX, cy = ACY;
  // radio altitude shown = valid below 2500 ft or on the ground. Test output L:DH8D_PFDn_RANOTCH: 0 closed arc, 1 notch
  static int lv_rn[2] = {-1, -1};
  if (lv_rn[0] < 0) { lv_rn[0] = lv("DH8D_PFD1_RANOTCH"); lv_rn[1] = lv("DH8D_PFD2_RANOTCH"); }
  const bool ra_fail = pfd_msg_bits(s) & disp::PM_RA_FAIL;
  s_ra_notch = !att_fail && (D.on_ground || D.ra < 2500 || ra_fail);
  lvs(lv_rn[s & 1], s_ra_notch ? 1 : 0);
  if (att_fail) {   // red ATT FAIL inside the white outline of the sphere; roll scale, sphere and aircraft symbol out of view
    g::rect(cx - AHW, cy - ABOT - FOOT_D, 2 * AHW, ATOP + ABOT + FOOT_D, BG);
    { NVGcontext *vg = g::vg(); nvgBeginPath(vg); adi_outline_path(vg, cx, cy); nvgStrokeWidth(vg, 2.8f); nvgStrokeColor(vg, nvgRGBAf(WHT.r, WHT.g, WHT.b, 1)); nvgStroke(vg); }
    T(cx, 705, "ATT", 38, RED, g::CENTER); T(cx, 667, "FAIL", 38, RED, g::CENTER); mark("ATT FAIL", cx, 700, RED);
  } else {
    pfd_sphere(D.pitch, D.bank);
    // bank scale (fixed) + pointer / slip (rolling); the 60 deg marks come into view beyond 30 deg of bank
    g::save(); g::translate(cx, cy);
    const float R = ATOP + 2;   // roll scale centred on the aircraft symbol, just above the top arc
    for (int b : {-60, -45, -30, -20, -10, 10, 20, 30, 45, 60}) {
      const float a = rad(90 + (float)b), r1 = R + (std::abs(b) % 30 == 0 ? 22 : 13);
      if (std::abs(b) == 60 && std::fabs(D.bank) <= 30) continue;
      if (std::abs(b) == 45) { g::tri(std::cos(a) * (R + 14), std::sin(a) * (R + 14), std::cos(a + 0.035f) * R, std::sin(a + 0.035f) * R, std::cos(a - 0.035f) * R, std::sin(a - 0.035f) * R, WHT); continue; }
      g::line(std::cos(a) * R, std::sin(a) * R, std::cos(a) * r1, std::sin(a) * r1, WHT, 3);
      if (b == 60) mark("ROLL 60", cx, cy, WHT);
    }
    float tp[6] = {0, R, -13, R + 22, 13, R + 22};
    g::polyline(tp, 3, WHT, 2.5f, true);
    g::rotate((float)-D.bank);
    float pp[6] = {0, R - 3, -11.5f, R - 22, 11.5f, R - 22};
    g::polyline(pp, 3, WHT, 2.5f, true);
    if (std::fabs(D.bank) <= 60) {   // side slip, out of view beyond 60 deg of bank
      const float sl = (float)clamp(D.slip, -1, 1) * 26;
      float sp[8] = {sl - 12.5f, R - 26, sl + 12.5f, R - 26, sl + 17, R - 39, sl - 17, R - 39};
      g::poly(sp, 4, WHT);
    }
    g::restore();
  }
  // AHRS alignment, shown with a valid and with an invalid attitude
  if (flash5(s, FL_ALIGN, align_left(s) > 0)) T(cx, 525, "ALIGNING", 30, YEL, g::CENTER);
  // 0 = dual cue (default): magenta cross pointers + the split-bar aircraft symbol. 1 = single cue: one magenta V-bar
  // command cue + a delta aircraft symbol (fly the delta into the V). Test outputs per side: L:DH8D_PFDn_FDCUE = aircraft symbol drawn
  // (0 none: attitude failed, 1 dual-cue bars, 2 delta), L:DH8D_PFDn_FDCMD = command cue drawn (0 none, 1 cross pointers, 2 V-bar),
  // L:DH8D_PFDn_FDVR = V-bar roll drawn (deg, + = right wing down = roll right), L:DH8D_PFDn_FDVY = V-bar offset from the aircraft symbol
  // (u, + = up).
  static int lv_sc = -2, lv_fdt[2][4];
  if (lv_sc == -2) {
    lv_sc = lv("DH8D_FD_SINGLE_CUE");
    static const char *const kT[2][4] = {{"DH8D_PFD1_FDCUE", "DH8D_PFD1_FDCMD", "DH8D_PFD1_FDVR", "DH8D_PFD1_FDVY"},
                                         {"DH8D_PFD2_FDCUE", "DH8D_PFD2_FDCMD", "DH8D_PFD2_FDVR", "DH8D_PFD2_FDVY"}};
    for (int i = 0; i < 2; i++) for (int k = 0; k < 4; k++) lv_fdt[i][k] = lv(kT[i][k]);
  }
  const int *fdt = lv_fdt[s & 1];
  if (att_fail) { lvs(fdt[0], 0); lvs(fdt[1], 0); lvs(fdt[2], 0); lvs(fdt[3], 0); }
  const bool single = lvg(lv_sc) > 0.5;
  if (!att_fail) {
  int fd_cmd = 0; float vbar_r = 0, vbar_y = 0;
  const Col FDC = {1.0f, 0.50f, 0.92f, 1};   // pink-magenta
  if (FMA.fd) {   // either guidance module supplies both sides
    if (!single) {   // dual cue: magenta cross pointers
      const float fy = (float)clamp((S.ap.fd_pitch - D.pitch) * PPD, -ABOT * 0.8, ATOP * 0.8);
      const float fx = (float)clamp(wrap180(S.ap.fd_bank - D.bank) * 3.2, -AHW * 0.8, AHW * 0.8);
      g::line(cx - 116, cy + fy, cx + 116, cy + fy, FDC, 2.5f);
      g::line(cx + fx, cy - 122, cx + fx, cy + 122, FDC, 2.5f);
      fd_cmd = 1;
    } else {   // single cue: V-bar up / down with the pitch command, banked by the roll command (both relative to the aircraft)
      vbar_r = (float)clamp(wrap180(S.ap.fd_bank - D.bank), -40, 40);
      float lo, hi;
      vbar_range(vbar_r, lo, hi);
      vbar_y = (float)clamp((S.ap.fd_pitch - D.pitch) * PPD, lo, hi);
      fd_vbar(cx, cy + vbar_y, vbar_r, FDC);
      fd_cmd = 2;
    }
  }
  if (single) delta_symbol(cx, cy);
  else {
    // aircraft symbol: two L-shaped wings + centre square, black with a white outline.
    auto wing = [&](float sx) {
      // rim path: bar +-4.5 from 31 to 89 out, short inner leg 6 wide down to 13 below the centre
      float p[12] = {cx + sx * 31, cy + 4.5f, cx + sx * 89, cy + 4.5f, cx + sx * 89, cy - 4.5f, cx + sx * 37, cy - 4.5f, cx + sx * 37, cy - 13, cx + sx * 31, cy - 13};
      g::poly(p, 6, BLK); g::polyline(p, 6, WHT, 5, true);
    };
    wing(-1); wing(1);
    g::rect(cx - 4.5f, cy - 4.5f, 9, 9, BLK); box(cx - 4.5f, cy - 4.5f, 9, 9, WHT, 4.5f);
  }
  lvs(fdt[0], single ? 2 : 1); lvs(fdt[1], fd_cmd);
  lvs(fdt[2], fd_cmd == 2 ? std::round(vbar_r * 10) / 10 : 0); lvs(fdt[3], fd_cmd == 2 ? std::round(vbar_y) : 0);
  const int mb = pfd_msg_bits(s);
  if (flash5(s, FL_PITCH, mb & disp::PM_PITCH_MIS)) T(cx - 105, cy + 12, "PITCH", 26, YEL, g::CENTER);
  if (flash5(s, FL_ROLL, mb & disp::PM_ROLL_MIS)) T(cx + 112, cy + 12, "ROLL", 26, YEL, g::CENTER);
  }
  if (att_one()) TF(163, 794, 24, YEL, g::CENTER, "ATT%d", att_of(s) + 1);
  // radio altitude in the notch at the foot of the sphere, DH / MDA, marker
  const double ra = D.on_ground ? 0 : D.ra;
  const double dh = dh_ft(s);
  if (ra_fail) { g::rect(cx - 30, 476 - 17, 60, 34, BLK); T(cx, 476 - 11, "RA", 31, RED, g::CENTER); }
  else if (ra < 2500) {
    const int rv = ra < 2.5 ? 0 : ra < 7.5 ? 5 : (int)std::fmax(1, std::round(ra / 10)) * 10;
    char b[12]; std::snprintf(b, sizeof b, "%d", rv);
    T(cx, cy - ABOT - 10, b, 28, WHT, g::CENTER);   // in the notch, centred on the foot line
  }
  if (flash5(s, FL_RA, ra_mismatch() && !ra_fail && ra < 2500)) T(cx, cy - ABOT + 23, "RA", 24, YEL, g::CENTER);   // above the notch
  const bool alt_ok = !(pfd_msg_bits(s) & disp::PM_ALT_FAIL);
  if (iop_dash(s)) { T(194, 425, "---", 27, WHT, g::RIGHT); T(202, 425, "DH", 26, WHT); T(474, 425, "-----", 27, WHT, g::RIGHT); T(482, 425, "MDA", 26, WHT); }
  if (dh > 0) { if (ra_fail) T(194, 425, "---", 27, WHT, g::RIGHT); else TF(194, 425, 27, CYN, g::RIGHT, "%.0f", dh); T(202, 425, "DH", 26, WHT); }
  if (mda_ft(s) > 0 && alt_ok) { TF(476, 425, 27, CYN, g::RIGHT, "%.0f", mda_ft(s)); T(482, 425, "MDA", 26, WHT); }
  // yellow DH / MDA on black with a white frame inside the sphere, flashing for 3 s, then steady
  for (int i = 0; i < 2; i++) if (g_min[s & 1][i] && min_lit(s)) {
    const float mx = cx + (i ? 111 : -93), my = cy + 80, w = i ? 62 : 48;
    g::rect(mx - w / 2, my - 15.5f, w, 31, BLK); box(mx - w / 2, my - 15.5f, w, 31, WHT, 2.5f); T(mx, my - 10.5f, i ? "MDA" : "DH", 29, YEL, g::CENTER);
  }
  // markers: black O / M / I on cyan, yellow, white; the test shows all three beside each other
  { const int mk = NAUX.mkr_test_t > 0 ? 7 : 1 << (NAUX.marker ? NAUX.marker : D.marker) >> 1;
    static const char *const MK[3] = {"O", "M", "I"}; const Col MC[3] = {CYN, YEL, WHT};
    int n = 0;
    for (int i = 0; i < 3; i++) if (mk >> i & 1) { const float x = 476 + 36 * n++; g::rect(x - 17, 455, 34, 34, MC[i]); T(x, 462, MK[i], 29, BLK, g::CENTER); mark(MK[i], x, 472, MC[i]); } }
  const NavSrc &n = NS[s & 1];
  // Test output L:DH8D_PFDn_XDEV.
  // excessive deviation between 50 and 500 ft: scale and pointer flash yellow
  const bool xra = !ra_fail && D.ra >= 50 && D.ra <= 500;
  const int xdev = xra ? FMA.excess_dev : 0; int xdrawn = 0;
  const bool xon = blink(1.0, 0.5);
  Col dcol; (void)nav_src_name(s, dcol);
  int devcol = 0;
  // The localizer scale is 6 times as sensitive as the HSI one (its outer marks = the CAT II window). The pointers run past the outer
  // mark (glideslope 2.33, localizer 1.39 marks) and park there as the outer half of the diamond, a triangle with its tip outwards.
  // The glideslope signal ends at the outer mark: the last piece is run at 1 mark per second. Test output L:DH8D_PFDn_DEVFILL: bit 1
  // LOC diamond, bit 2 GS diamond, bit 3 (4) LOC triangle, bit 4 (8) GS triangle.
  int devfill = 0;
  static float dpos[2][2] = {{99, 99}, {99, 99}}; static double dpt[2] = {-1, -1};
  const float dts = dpt[s & 1] < 0 ? 0 : (float)clamp(scr::now() - dpt[s & 1], 0, 0.5); dpt[s & 1] = scr::now();
  auto track = [&](int k, double dev, float full, float lim) {   // position in scale marks
    float &p = dpos[s & 1][k];
    if (full > lim) return p = (float)clamp(dev * full, -lim, lim);
    const bool sat = std::fabs(dev) >= 0.995; const float want = sat ? (dev > 0 ? lim : -lim) : (float)dev * full;
    if (p > 90 || (!sat && std::fabs(p) <= full)) p = want; else p += (float)clamp(want - p, -dts, dts);
    return p; };
  auto pointer = [&](float x, float y, bool vert, float p, float lim, int bit, Col c) {   // x, y = place of the pointer
    const float L = 17.5f, W = 12.5f, sg = p > 0 ? 1.f : -1.f; const bool half = std::fabs(p) >= lim - 0.01f;
    float q[8];
    if (vert) { const float v[8] = {x, y + sg * L, x + W, y, x, y - sg * L, x - W, y}; std::memcpy(q, v, sizeof q); }
    else { const float v[8] = {x + sg * L, y, x, y + W, x - sg * L, y, x, y - W}; std::memcpy(q, v, sizeof q); }
    if (half) { q[4] = q[6]; q[5] = q[7]; }
    g::poly(q, half ? 3 : 4, c); g::polyline(q, half ? 3 : 4, c, 1.5f, true); devfill |= half ? bit << 2 : bit;
  };
  if (n.rx < 2 && nav_src_ils(n)) {
    const float ly = cy - 205;
    const bool ex = xdev & 1; const Col sc = ex ? YEL : WHT;
    if (!ex || xon) { for (int i : {-1, 1}) g::circle(cx + i * 60, ly, 5, false, sc, 2.5f); g::line(cx, ly - 11, cx, ly + 11, sc, 3); }
    if (n.valid && n.kind == NK_LOC) {
      const float p = track(0, n.dev, 6, 1.39f);
      if (!ex) pointer(cx + p * 60, ly, false, p, 1.39f, 1, dcol);
      else { xdrawn |= 1; if (xon) pointer(cx + p * 60, ly, false, p, 1.39f, 1, YEL); }
      devcol = nav_src_col(n);
    } else { g::line(cx - 79, ly - 12, cx + 79, ly + 12, RED, 3); g::line(cx - 79, ly + 12, cx + 79, ly - 12, RED, 3); mark("LOC FLAG", cx, ly, RED); }
  }
  const FmsView &FV = FMSVN[n.rx >= 3 ? 1 : 0];
  const bool vnav = n.rx >= 2 && FV.on && FV.vnav_valid;
  if ((n.rx < 2 && nav_src_ils(n)) || vnav) {
    const float gx = cx + 197;
    // the glideslope keeps its circles and diamond
    const bool ex = !vnav && (xdev & 2); const Col sc = ex ? YEL : WHT;
    if (vnav) for (int i = -2; i <= 2; i++) g::rect(gx - 8, cy + i * 46 - 1.7f, 16, 3.4f, WHT);
    else if (!ex || xon) { for (int i = -2; i <= 2; i++) if (i) g::circle(gx, cy + i * 46, 5, false, sc, 2.5f); g::line(gx - 11, cy, gx + 11, cy, sc, 3); }
    const bool gmis = !vnav && (s_ils_mis & 2), glit = flash5(s, FL_GS, gmis);
    if (!gmis || glit) T(gx, cy + 135, vnav ? "V" : "G", 28, gmis ? YEL : WHT, g::CENTER);
    if (vnav || n.gs_valid) {
      const double dev = vnav ? clamp(-FV.vdev_ft / 500.0, -1.0, 1.0) : clamp(n.gs_dev, -1.1, 1.1);   // VNAV full scale 500 ft (estimate)
      const float dy = cy + (float)dev * 92;
      const float p = vnav ? 0 : track(1, n.gs_dev, 2, 2.33f);
      if (vnav) g::rect(gx - 17, dy - 8.4f, 34, 16.8f, MAG);
      else if (!ex) pointer(gx, cy + p * 46, true, p, 2.33f, 2, dcol);
      else { xdrawn |= 2; if (xon) pointer(gx, cy + p * 46, true, p, 2.33f, 2, YEL); }
      if (vnav) devcol = 3; else if (!devcol) devcol = nav_src_col(n);
    } else { g::line(gx - 12, cy - 100, gx + 12, cy + 100, RED, 3); g::line(gx + 12, cy - 100, gx - 12, cy + 100, RED, 3); mark("GS FLAG", gx, cy, RED); }
  }
  { static int l_x[2] = {-2, -2}; if (l_x[0] == -2) { l_x[0] = lv("DH8D_PFD1_XDEV"); l_x[1] = lv("DH8D_PFD2_XDEV"); } lvs(l_x[s & 1], xdrawn); }
  { static int l_d[2] = {-2, -2}; if (l_d[0] == -2) { l_d[0] = lv("DH8D_PFD1_DEVCOL"); l_d[1] = lv("DH8D_PFD2_DEVCOL"); } lvs(l_d[s & 1], devcol); }
  { static int l_f[2] = {-2, -2}; if (l_f[0] == -2) { l_f[0] = lv("DH8D_PFD1_DEVFILL"); l_f[1] = lv("DH8D_PFD2_DEVFILL"); } lvs(l_f[s & 1], devfill); }
}

// ================================================================== HSI (bottom zone)
static void hsi(int s, bool hdg_fail) {
  const float cx = HCX, cy = HCY, R = HR;
  const double hdg = D.hdg;
  const NavSrc &n = NS[s & 1];
  Col col; const char *nm = nav_src_name(s, col);
  auto fixed_marks = [&]() {
    for (int k : {45, 135, 225, 315}) {
      const float a = rad(90 - (float)k), r = R;   // tip on the ring: a slim radial wedge 18 long, 12 wide outside
      const float tx = cx + std::cos(a) * r, ty = cy + std::sin(a) * r, nx = std::cos(a), ny = std::sin(a);
      g::tri(tx, ty, tx + nx * 18 - ny * 6, ty + ny * 18 + nx * 6, tx + nx * 18 + ny * 6, ty + ny * 18 - nx * 6, WHT);
    }
    for (int k : {90, 180, 270}) {
      const float a = rad(90 - (float)k);
      g::line(cx + std::cos(a) * (R + 4), cy + std::sin(a) * (R + 4), cx + std::cos(a) * (R + 18), cy + std::sin(a) * (R + 18), WHT, 3);
    }
  };
  const bool ex = (FMA.excess_dev & 1) && n.rx < 2 && D.ra >= 50 && D.ra <= 500, exl = !ex || blink(1.0, 0.5);
  const float dd = R * 0.257f, hw = R * 0.047f;
  const Col pc = ex ? YEL : col;
  auto bar = [&](float x, float tail, float tip) {
    float p[12] = {x, tip, x - hw, tip - R * 0.055f, x - hw, tail, x, tail + R * 0.07f, x + hw, tail, x + hw, tip - R * 0.055f};
    g::polyline(p, 6, pc, 2.5f, true); };
  auto deviation = [&]() {
    if (exl) for (int i = -2; i <= 2; i++) if (i) g::circle(i * dd, 0, R * 0.034f, false, ex ? YEL : WHT, 2.5f);
    if (!n.valid) return;
    static float hp[2] = {99, 99}; static double ht[2] = {-1, -1};
    float &p = hp[s & 1]; const float e = ht[s & 1] < 0 ? 0 : (float)clamp(scr::now() - ht[s & 1], 0, 0.5); ht[s & 1] = scr::now();
    const bool sat = std::fabs(n.dev) >= 0.995; const float want = sat ? (n.dev > 0 ? 2.4f : -2.4f) : (float)n.dev * 2;
    if (p > 90 || (!sat && std::fabs(p) <= 2)) p = want; else p += (float)clamp(want - p, -e, e);
    if (exl) bar(p * dd, -R * 0.31f, R * 0.315f);
    mark("DEV BAR", cx + p * dd, cy, pc); };
  auto tofrom = [&]() {   // a localizer has no TO / FROM triangle
    if (!n.valid || n.kind == NK_LOC || (n.tofrom != 1 && n.tofrom != 2)) return;
    const float k = n.tofrom == 1 ? 1.f : -1.f, h = R * 0.04f;
    float tr[6] = {0, k * (R * 0.155f + h), -h, k * (R * 0.155f - h), h, k * (R * 0.155f - h)};
    g::polyline(tr, 3, pc, 2.5f, true); };
  if (hdg_fail) {   // red HDG FAIL in a white circle; the fixed marks and the relative bearings stay, VOR / FMS pointers go
    g::circle(cx, cy, R, false, WHT, 2.8f); fixed_marks();
    pfd_ptr_bits[s & 1] = hsi_bearing_ptrs(s, cx, cy, R, false);
    T(cx, cy + 92, "HDG", 38, RED, g::CENTER); T(cx, cy + 50, "FAIL", 38, RED, g::CENTER); mark("HDG FAIL", cx, cy + 80, RED);
    T(45, 280, "HDG", 25, WHT); T(95, 279, "---", 29, WHT);
    // a localizer deviation stays, across the screen and without the course pointer; so does TO / FROM
    g::save(); g::translate(cx, cy); if (nav_src_ils(n)) deviation(); tofrom(); g::restore();
  } else {
    hsi_rose(cx, cy, R, hdg, false, 180, WHT);
    // the heading bug lies over it, the lubber over both
    if (D.gs > 30) { g::save(); g::translate(cx, cy); g::rotate((float)wrap180(D.trk - hdg)); g::tri(0, R - 16, -8, R + 4, 8, R + 4, MAG); g::restore(); }
    { g::save(); g::translate(cx, cy); g::rotate((float)(S.ap.hdg_bug - hdg));
      float hb[14] = {-15, R - 1, -15, R + 12, -6, R + 12, 0, R + 4, 6, R + 12, 15, R + 12, 15, R - 1};
      g::poly(hb, 7, CYN); g::restore(); }
    g::tri(cx, cy + R - 9, cx - 10, cy + R + 23, cx + 10, cy + R + 23, WHT);   // tall lubber, tip reaching into the tick ring
    fixed_marks();
    pfd_ptr_bits[s & 1] = hsi_bearing_ptrs(s, cx, cy, R, true);
    // course pointer + deviation bar + TO/FROM
    const double crs = n.crs;
    g::save(); g::translate(cx, cy); g::rotate((float)(crs - hdg));
    if (!n.valid) { const float xl = R * 0.63f, xh = R * 0.12f; g::line(-xl, -xh, xl, xh, RED, 4.5f); g::line(-xl, xh, xl, -xh, RED, 4.5f); mark("COURSE FLAG", cx, cy, RED); }
    if (exl && !nav_no_data(n)) {
      bar(0, R * 0.335f, R * 0.77f); g::line(0, R * 0.77f, 0, R * 0.922f, pc, 2.5f);
      bar(0, -R * 0.77f, -R * 0.31f); g::line(0, -R * 0.70f, 0, -R * 0.922f, pc, 2.5f);
      mark("COURSE", cx, cy, pc);
    }
    deviation(); tofrom();
    g::restore();
    if (flash5(s, FL_LOC, n.rx < 2 && (s_ils_mis & 1))) flag_box(cx, cy - 60, "LOC", YEL, 26);   // the two localizer receivers differ
    g::line(cx, cy - R * 0.155f, cx, cy + R * 0.10f, WHT, 3); g::line(cx - R * 0.144f, cy, cx + R * 0.144f, cy, WHT, 3);
    g::line(cx - R * 0.058f, cy - R * 0.15f, cx + R * 0.058f, cy - R * 0.15f, WHT, 3);
    T(45, 280, "HDG", 25, WHT); { char b[8]; std::snprintf(b, sizeof b, "%03.0f", wrap360(std::round(S.ap.hdg_bug))); T(95, 279, b, 29, CYN); T(95 + tw(b, 29), 279, "\xc2\xb0", 29, WHT); }   // the degree sign is white
  }
  navsrc_probe(0, s, hdg_fail ? 0 : n.rx + 1, n.crs, hdg_fail || !n.valid ? -9 : clamp(n.dev, -1.2, 1.2), !hdg_fail);
  if (flash5(s, FL_HDG, !hdg_fail && (pfd_msg_bits(s) & disp::PM_HDG_MIS))) flag_box(cx, cy + 101, "HDG", YEL, 28);
  if (att_one()) TF(170, 344, 24, YEL, g::CENTER, AH[att_of(s) & 1].dg ? "DG%d" : "HDG%d", att_of(s) + 1); else if (AH[att_of(s) & 1].dg) T(170, 344, "DG", 24, WHT, g::CENTER);
  const double crs = n.crs; const bool dead = nav_no_data(n);
  TF(551, 288, 31, dead ? WHT : col, g::LEFT, "%s", dead ? "----" : nm);
  { char b[8]; std::snprintf(b, sizeof b, "%03.0f", wrap360(std::round(crs))); const float x = 551 + tw(nm, 31) + 12; T(x, 288, dead ? "---" : b, 31, dead ? WHT : col); T(x + tw(b, 31), 288, "\xc2\xb0", 31, WHT); }
  if (n.rx >= 2) {
    const FmsView &SV = FMSVN[n.rx >= 3 ? 1 : 0];
    if (SV.to_id[0]) T(551, 256, SV.to_id, 25, MAG);
    if (SV.lnav_valid) { TF(SV.dist_nm >= 99.95 ? 609 : 621, 224, 27, col, g::RIGHT, SV.dist_nm >= 99.95 ? "%.0f" : "%.1f", SV.dist_nm); T(633, 224, "NM", 26, WHT); }
    else { T(609, 224, "---", 27, WHT, g::RIGHT); T(633, 224, "NM", 26, WHT); }
    const disp::FmsSource fs = disp::fms_source();
    disp::FmsExtra fx{}; const bool have = fs && fs(&fx);
    if (have && fx.rnp && *fx.rnp) T(551, 195, fx.rnp, 26, GRN);

    if (SV.wpt_alert) T(150, 412, "WPT ALRT", 28, MAG);
    if (dh8::avx::fms::vnav_alert_flags(n.rx - 1) & 1) T(368, 372, "VERT ALRT", 28, MAG);
  } else {
    if (dead) T(549, 252, "---.--", 29, WHT); else TF(549, 252, 29, col, g::LEFT, "%.2f", n.freq_mhz > 100 ? n.freq_mhz : D.nav[n.rx].freq);
    if (n.dme_valid) { TF(n.dme_nm >= 99.95 ? 609 : 621, 224, 27, col, g::RIGHT, n.dme_nm >= 99.95 ? "%.0f" : "%.1f", n.dme_nm); T(633, 224, "NM", 26, WHT); }
    else { T(609, 224, "---", 27, WHT, g::RIGHT); T(633, 224, "NM", 26, WHT); }
    if (n.dme_hold && !(s == 1 && n.rx == 0)) T(546, 224, "H", 26, YEL);   // left of the held distance; HOLD of DME 1 not on the right side
  }
  if (adc_one()) TF(505, 794, 24, YEL, g::CENTER, "ADC%d", adc_of(s) + 1);
  brg_legends(0, s, 61, 31, PFD_XR, 24);
  // DME 1 / 2
  for (int i = 0; i < 2; i++) {
    const float bx = i ? 518 : 31;
    TF(bx, 14, 24, WHT, g::LEFT, "DME%d", i + 1);
    const NavSrc &r = RX[i];
    if (r.dme_hold && !(s == 1 && i == 0)) T(bx + 53, 14, "H", 24, YEL);
    if (r.dme_valid) TF(bx + 124, 14, 25, WHT, g::RIGHT, r.dme_nm >= 99.95 ? "%.0f" : "%.1f", r.dme_nm); else T(bx + 124, 14, "---", 25, WHT, g::RIGHT);
    T(bx + 136, 14, "NM", 24, WHT);
  }
  // slaving error of the side's AHRS (ahrs.cpp NAUX.ahrs_slave): green pointer between a white + and -, 4 deg at the outer end of the
  // signs. Out of view with the heading failed and in the DG mode. Test output L:DH8D_PFDn_SLAVE = +1 / -1 / 0 (shown).
  { static int l_sl[2] = {-2, -2}; if (l_sl[0] == -2) { l_sl[0] = lv("DH8D_PFD1_SLAVE"); l_sl[1] = lv("DH8D_PFD2_SLAVE"); }
    int sg = 0;
    if (!hdg_fail && !AH[att_of(s) & 1].dg) {
      const double e = NAUX.ahrs_slave[att_of(s) & 1];
      sg = std::fabs(e) < 0.25 ? (blink(2.0, 0.5) ? 1 : -1) : e > 0 ? 1 : -1;
      const float x = HCX + 120, y = HCY - 166, bx = x - 20.f * (float)clamp(e / 4.0, -1, 1);
      mark("SLAVE", bx, y, GRN);
      g::line(x - 20, y, x - 7, y, WHT, 3); g::line(x - 13.5f, y - 6.5f, x - 13.5f, y + 6.5f, WHT, 3);
      g::line(x + 7, y, x + 21, y, WHT, 3); g::line(bx, y - 11, bx, y + 11, GRN, 3.2f);
    }
    lvs(l_sl[s & 1], sg); }
}

// ================================================================== PFD messages from L:DH8D_PFD1/2_MSG bits
static int lv_msg[2] = {-2, -2};
int pfd_msg_bits(int s) {
  if (lv_msg[0] == -2) { lv_msg[0] = lv("DH8D_PFD1_MSG"); lv_msg[1] = lv("DH8D_PFD2_MSG"); }
  int b = (int)lvg(lv_msg[s & 1]);
  // attitude, altitude, heading and vertical speed come 20 s after the start of an AHRS alignment; no vertical speed without the AHRS
  if (align_left(s) > (S.on_ground ? 40 : 70)) b |= disp::PM_ATT_FAIL | disp::PM_ALT_FAIL | disp::PM_HDG_FAIL;
  if (b & (disp::PM_ATT_FAIL | disp::PM_ALT_FAIL)) b |= disp::PM_IVSI_FAIL;
  return b;
}
// text of the middle column of the annunciators: one comparator or failure message, the first of the list
static const char *mid_message(int s, int bits) {
  static char b[20];
  if (bits & disp::PM_AFCS_FAIL) return "AFCS FAIL";
  if (bits & disp::PM_AP_TRIM_FAIL) return "AP PITCH TRIM FAIL";
  if (bits & disp::PM_AUTO_TRIM_FAIL) return "AUTO TRIM FAIL";
  if (bits & disp::PM_YD_NOT_CTR) return "YD NOT CENTERED";
  if (bits & disp::PM_FD_FAIL) return s ? "R FD FAIL" : "L FD FAIL";
  if (bits & disp::PM_AFCS_CTRL) return "AFCS CONTROLLER INOP";
  if (bits & disp::PM_CHECK_PFD) { std::snprintf(b, sizeof b, "CHECK PFD %d", s + 1); return b; }
  if (bits & disp::PM_PITCH_MIS) return "PITCH MISMATCH";
  if (bits & disp::PM_ROLL_MIS) return "ROLL MISMATCH";
  if (bits & disp::PM_HDG_MIS) return "HDG MISMATCH";
  if (bits & disp::PM_IAS_MIS) return "IAS MISMATCH";
  if (bits & disp::PM_ALT_MIS) return "ALT MISMATCH";
  if (ra_mismatch()) return "RAD ALT MISMATCH";
  return nullptr;
}

void pfd(int s) {
  const int bits = pfd_msg_bits(s);
  s_ils_mis = ils_mismatch();
  // Test output L:DH8D_PFDn_ADCT.
  static int l_adct = -2, l_tp[2] = {-2, -2};
  if (l_adct == -2) { l_adct = lv("DH8D_ADC_TEST_ON"); l_tp[0] = lv("DH8D_PFD1_ADCT"); l_tp[1] = lv("DH8D_PFD2_ADCT"); }
  const int tst = (int)std::lround(lvg(l_adct)), ad = adc_of(s);
  const bool tside = tst > 0 && ad == tst - 1;
  const double sv_ias = D.ias, sv_alt = D.alt[ad];
  D.ias = D.iasn[ad];   // the airspeed of this side's air data computer (iced probe, ice.cpp)
  const SideAhrs own_ahrs(att_of(s));
  if (tside) { D.ias = 285; D.alt[ad] = 14360; g_vmo_test = 284; g_baro_test = 990; }
  lvs(l_tp[s & 1], tside ? tst : 0);
  fma(s, mid_message(s, bits));
  min_update(s);
  attitude(s, bits & disp::PM_ATT_FAIL);
  speed_tape(s, (bits & disp::PM_IAS_FAIL) && !tside);
  { static int l_vb[2] = {-2, -2};
    if (l_vb[0] == -2) { l_vb[0] = lv("DH8D_PFD1_VBUGS"); l_vb[1] = lv("DH8D_PFD2_VBUGS"); }
    lvs(l_vb[s & 1], vb_bits[s & 1]);
    static int l_vt[2][3] = {{-2}};
    if (l_vt[0][0] == -2) for (int k = 0; k < 2; k++) {
      char n[32]; std::snprintf(n, sizeof n, "DH8D_PFD%d_VBCLR", k + 1); l_vt[k][0] = lv(n);
      std::snprintf(n, sizeof n, "DH8D_PFD%d_VBGAP", k + 1); l_vt[k][1] = lv(n); std::snprintf(n, sizeof n, "DH8D_PFD%d_VBOFF", k + 1); l_vt[k][2] = lv(n); }
    lvs(l_vt[s & 1][0], vb_clr[s & 1]); lvs(l_vt[s & 1][1], vb_gap[s & 1]); lvs(l_vt[s & 1][2], vb_off[s & 1]); }
  alt_tape(s, (bits & disp::PM_ALT_FAIL) && !tside);
  if (tside) {
    if (bits & disp::PM_IAS_FAIL) flag_box((SX0 + SX1) / 2, ACY + TAPE_H - 24, "IAS", RED, 24);
    if (bits & disp::PM_ALT_FAIL) flag_box((AX0 + AX1) / 2, ACY + TAPE_H - 24, "ALT", RED, 24);
    D.alt[ad] = sv_alt; g_vmo_test = g_baro_test = 0;
  }
  D.ias = sv_ias;
  ivsi(s, bits & disp::PM_IVSI_FAIL);
  pfd_ptr_bits[s & 1] = 0;
  hsi(s, bits & disp::PM_HDG_FAIL);
  { static int l_bv[2] = {-2, -2};
    if (l_bv[0] == -2) { l_bv[0] = lv("DH8D_PFD1_BRGV"); l_bv[1] = lv("DH8D_PFD2_BRGV"); }
    lvs(l_bv[s & 1], pfd_ptr_bits[s & 1]); }
  // TCAS status under the IVSI
  int mode; bool ta, ra;
  disp::TcasState ts{}; disp::TcasTgt tg[1];
  disp::TcasSource src = disp::tcas_source();
  if (src) { src(tg, 0, &ts); mode = ts.mode; ta = ts.ta; ra = ts.ra; }
  else { mode = W2.tcas_test ? 3 : W2.tcas_mode; ta = W2.tcas_ta; ra = W2.tcas_ra; }
  if (W2.tcas_fail || (bits & disp::PM_TCAS_FAIL)) { T(PFD_XR, 396, "TCAS", 29, RED, g::RIGHT); T(PFD_XR, 368, "FAIL", 29, RED, g::RIGHT); }
  else {
    if (mode == 0) { T(PFD_XR, 396, "TCAS", 29, WHT, g::RIGHT); T(PFD_XR, 368, "STBY", 29, WHT, g::RIGHT); }
    else if (mode == 3) { T(PFD_XR, 396, "TCAS", 29, YEL, g::RIGHT); T(PFD_XR, 368, "TEST", 29, YEL, g::RIGHT); }
    else if (mode == 1) { T(PFD_XR, 396, "TA", 29, WHT, g::RIGHT); T(PFD_XR, 368, "ONLY", 29, WHT, g::RIGHT); }
    else T(PFD_XR, 396, "TA/RA", 29, WHT, g::RIGHT);
  }
  // TRAFFIC / RA stand on the ND, an RA's green / red bands on the IVSI
  (void)ta; (void)ra;
}

// ---- state slots (keep.h)
DH8D_KEEP(pfd) { if (k.here()) { KEEP(g_min); KEEP_T(g_min_t); } }
// ---- end of state slots

}  // namespace gfx
}  // namespace dh8d
