// dh8d-fs Engine Display, 760 x 960, y up: rating block per engine, TRQ / PROP / ITT dials in two columns, NH dials outboard, FF / NL digital,
// OIL temperature + pressure dual dials, FUEL quantity / temperature, SAT, status and advisory messages.
// Dials: coloured scale arc (white under / over range, green normal, yellow caution), red radial at the limit, white pointer; pointer and
// readout turn yellow / red with the states of the FADEC (fadec.cpp). Without data: white arc, no pointer, dashes.
#include <initializer_list>
#include "dh8d_disp.h"
#include "disp_api.h"
#include "../pwr.h"
#include "../units.h"

namespace dh8d {
namespace gfx {
using namespace dh8;

// test builds: every text of the last draw as "text|x|y|rrggbb|reverse" lines (dh8d_ed_text)
#ifdef DH8D_EFB_SMOKE
static char g_edt[8192]; static int g_edn = 0;
static void rec(float x, float y, const char *s, Col c, bool inv) {
  if (g_edn < (int)sizeof g_edt - 96) g_edn += std::snprintf(g_edt + g_edn, sizeof g_edt - g_edn, "%.60s|%.0f|%.0f|%02x%02x%02x|%d\n", s, x, y, (int)std::lround(c.r * 255), (int)std::lround(c.g * 255), (int)std::lround(c.b * 255), inv ? 1 : 0);
}
static void r_T(float x, float y, const char *s, float sz, Col c, int al = g::LEFT) { rec(x, y, s, c, false); T(x, y, s, sz, c, al); }
static void r_TF(float x, float y, float sz, Col c, int al, const char *fmt, ...) __attribute__((format(printf, 6, 7)));
static void r_TF(float x, float y, float sz, Col c, int al, const char *fmt, ...) {
  char b[96]; va_list ap; va_start(ap, fmt); std::vsnprintf(b, sizeof b, fmt, ap); va_end(ap); no_neg_zero(b, std::strstr(fmt, "%+") != nullptr); r_T(x, y, b, sz, c, al);
}
static void r_box(float x, float y, const char *s, float sz, Col c, bool inv) { rec(x, y, s, c, inv); title_box(x, y, s, sz, c, inv); }
#define T r_T
#define TF r_TF
#define title_box r_box
#endif

// dial arc: scale zero at 200 deg, limit radial at +5 deg; past the radial the arc goes on in white to an end angle that differs per dial
// (TRQ -21, NH -18, PROP -10, ITT -37), the pointer parks there
static const float A0 = 200, SW = -195;   // start (deg, math) and sweep to the limit radial (clockwise)

struct Dial { double vmin, vmax, g1, y1, w1 = 0; };   // scale vmin..vmax (red radial at vmax), white to w1, green w1..g1, yellow g1..y1
static float dang(const Dial &d, double v, float a_end = -90) { return std::fmax(a_end, A0 + (float)((std::fmax(v, d.vmin) - d.vmin) / (d.vmax - d.vmin)) * SW); }
static void arc_seg(float cx, float cy, float r, float a, float b, Col c, float lw) { if (std::fabs(b - a) > 0.1f) g::arc_line(cx, cy, r, a, b - a, c, lw); }
static void red_radial(float cx, float cy, float r, float a_deg, float out = 14) {
  const float a = rad(a_deg);
  g::line(cx + std::cos(a) * (r - 6), cy + std::sin(a) * (r - 6), cx + std::cos(a) * (r + out), cy + std::sin(a) * (r + out), RED, 5);
}
static void pointer_bar(float cx, float cy, float r, float a_deg, Col c, float w) {
  const float a = rad(a_deg), ux = std::cos(a), uy = std::sin(a), px = -uy, py = ux;
  // a bar of full width from the dial centre to 0.6 of the radius, then a point on the arc
  const float rm = r * 0.6f, r1 = r - 1, wt = 2.4f;
  float p[12] = {cx + px * w / 2, cy + py * w / 2, cx + ux * rm + px * w / 2, cy + uy * rm + py * w / 2, cx + ux * r1 + px * wt / 2, cy + uy * r1 + py * wt / 2,
                 cx + ux * r1 - px * wt / 2, cy + uy * r1 - py * wt / 2, cx + ux * rm - px * w / 2, cy + uy * rm - py * w / 2, cx - px * w / 2, cy - py * w / 2};
  g::poly(p, 6, c);
}
// value text with a smaller tenths digit ("64.4"), right-aligned at x
static void val_txt(float x, float y, double v, bool tenths, float sz, Col c) {
  if (!tenths) { TF(x, y, sz, c, g::RIGHT, "%.0f", v); return; }
  char b[16]; std::snprintf(b, sizeof b, "%.1f", v);
  char *dot = std::strchr(b, '.'); const char *tail = dot + 1; *dot = 0;
  const float ws = tw(tail, sz * 0.72f);
  T(x - ws - 7, y, b, sz, c, g::RIGHT);
  g::circle(x - ws - 4, y + 3, 2.6f, true, c);
  T(x, y, tail, sz * 0.72f, c, g::RIGHT);
}
static Col st_col(int st) { return st >= 2 ? RED : st == 1 ? ARC_Y : PURE_W; }

// one engine dial. valid false: white arc without radial, bug and pointer, nd dashes; st = colour state; a_end = end of the white arc past the
// limit radial; (vdx, vdy) = readout right edge / baseline from the dial centre; tri = mark outside the arc (ITT start limit)
static void dial(float cx, float cy, float r, const Dial &d, double v, bool valid, bool tenths, float vsz, float a_end, float vdx, float vdy,
                 int st, double bug = -1, bool by10 = false, const char *nd = "---", double tri = -1, double vlo = 0, double vhi = 1990) {
  const float lw = r > 80 ? 4.5f : 4.f, vx = cx + vdx, vy = cy + vdy;
  if (!valid) { arc_seg(cx, cy, r, A0, a_end, PURE_W, lw); T(vx, vy, nd, vsz, PURE_W, g::RIGHT); return; }
  const float ag = dang(d, d.g1), ay = dang(d, d.y1), aw = d.w1 > d.vmin ? dang(d, d.w1) : A0;
  if (d.w1 > d.vmin) arc_seg(cx, cy, r, A0, aw, PURE_W, lw);
  arc_seg(cx, cy, r, aw, ag, ARC_G, lw);
  if (d.y1 > d.g1) arc_seg(cx, cy, r, ag, ay, ARC_Y, lw);
  arc_seg(cx, cy, r, dang(d, d.vmax), a_end, PURE_W, lw);
  red_radial(cx, cy, r, dang(d, d.vmax));
  auto wedge = [&](double val, Col c) {
    const float a = rad(dang(d, val, a_end)), nx = std::cos(a), ny = std::sin(a), tx = cx + nx * (r + 6), ty = cy + ny * (r + 6);
    g::tri(tx, ty, tx + nx * 16 - ny * 9, ty + ny * 16 + nx * 9, tx + nx * 16 + ny * 9, ty + ny * 16 - nx * 9, c);
  };
  if (bug >= 0) wedge(bug, CYN);
  if (tri >= 0) wedge(tri, RED);
  const Col c = st_col(st);
  pointer_bar(cx, cy, r, dang(d, v, a_end), c, r > 70 ? 11.5f : 8.5f);
  const double shown = clamp(by10 ? np_readout(v) : v, vlo, vhi);
  val_txt(vx, vy, shown, tenths, vsz, c);
}

// oil dual dial: piecewise angle maps (temperature on the left half, pressure on the right half)
struct Pw { double v; float a; };
static float pw_ang(const Pw *t, int n, double v) {
  if (v <= t[0].v) return t[0].a;
  for (int i = 1; i < n; i++) if (v <= t[i].v) return t[i - 1].a + (float)((v - t[i - 1].v) / (t[i].v - t[i - 1].v)) * (t[i].a - t[i - 1].a);
  return t[n - 1].a;
}
// temperature scale linear (0.71 deg / C) with white ends past both limits; pressure scale with three factors: below 40, 40..80 (expanded), above 80 psi
static const Pw OT[2] = {{-62, 261}, {163, 102}};
static const Pw OP[4] = {{0, 284}, {40, 298}, {80, 418}, {100, 442}};

// units: LBS / PPH or KG / KG/H = the aircraft weight unit (L:DH8D_UNITS_LB, dh8d-fs/units.h)
static int lv_edmsg = -2;
static char g_ed_probe[128];   // smoke probe (smoke_units.js): unit labels + fuel figures of the last draw

static void lbl2(float x, float y, const char *a, const char *b, int al) { T(x, y, a, 28, WHT, al); T(x, y - 22, b, 20, UBL, al); }

static void msg(float y, const char *s, float sz, Col c, bool inv) { if (inv) title_box(383, y, s, sz, c, true); else T(383, y, s, sz, c, g::CENTER); }
// seconds since a condition came on, -1 while it is off
struct Since { double t0 = -1; double get(bool v) { if (!v) return t0 = -1; if (t0 < 0) t0 = scr::now(); return scr::now() - t0; } };

void ed(bool on_mfd) {
  if (lv_edmsg == -2) lv_edmsg = lv("DH8D_ED_MSG");
  const bool kg = !units_lb();
  const double mk = kg ? 1 : KG_TO_LB;
  const Eng &e = S.en;
  const bool bus = S.el.v_l_ess > 18 || S.el.v_r_ess > 18;
  // engine data come from the FADEC: supplied by the essential buses, above 20 % NH by its own alternator
  const bool ecu_ok[2] = {(bus || e.nh[0] > 20) && !PW.fadec_fail[0], (bus || e.nh[1] > 20) && !PW.fadec_fail[1]};
#ifdef DH8D_EFB_SMOKE
  g_edn = 0; g_edt[0] = 0;
#endif
  { static int l_t = -1, l_np, l_ff; if (l_t < 0) { l_t = lv("DH8D_TEST_READOUT"); l_np = lv("DH8D_TEST_READOUT_NP"); l_ff = lv("DH8D_TEST_READOUT_FF"); }
    const double t = lvg(l_t); if (t > 0) { lvs(l_np, np_readout(t)); lvs(l_ff, ff_readout(t)); } }   // test probe: readout rounding
  // a start on external or APU power: the pressure signal of engine 2 jumps to full scale for a moment
  static double t_glitch = -9; static bool st_prev = false;
  { const bool st = PW.start_t[0] > 0 || PW.start_t[1] > 0; if (st && !st_prev && (S.el.dc_ext || S.el.apu_gen_on)) t_glitch = scr::now(); st_prev = st; }
  static const float TX[2] = {263, 497}, NX[2] = {116, 644}, PX[2] = {262.5f, 497.5f};
  for (int i = 0; i < 2; i++) {
    // ---- rating block: rating (green), bug torque (cyan), BLEED (white at MIN, yellow at NORM / MAX; none with MCP)
    static const char *RN[6] = {"", "MCR", "MCL", "NTOP", "RDC TOP", "MTOP"};
    static int l_mcp[2] = {-1, -1};
    if (l_mcp[0] < 0) { l_mcp[0] = lv("DH8D_ENG_RATING_MCP1"); l_mcp[1] = lv("DH8D_ENG_RATING_MCP2"); }
    const int rt = (int)clamp(PW.rating[i], 0, 5);
    const bool rv = rt > 0 && ecu_ok[i];
    const float rx = i ? 652 : 110;
    if (rv) {
      const bool mcp = lvg(l_mcp[i]) > 0.5;
      T(rx, 902, mcp ? "MCP" : RN[rt], 38, GRN, g::CENTER);
      TF(rx + 14, 856, 36, CYN, g::RIGHT, "%.0f", clamp(PW.trq_bug[i], 0, 199)); T(rx + 17, 856, "%", 27, CYN);
      const int bl = mcp ? 0 : bleed_legend(i);
      if (bl) T(rx, 814, "BLEED", 28, bl == 2 ? YEL : WHT, g::CENTER);
    } else {   // no rating: four long dashes over three long dashes + %
      for (int k = 0; k < 4; k++) g::line(rx - 44 + k * 22 + 2, 904, rx - 44 + k * 22 + 20, 904, WHT, 3);
      for (int k = 0; k < 3; k++) g::line(rx - 61 + k * 22 + 2, 865, rx - 61 + k * 22 + 20, 865, WHT, 3);
      T(rx + 13, 857, "%", 22, UBL);
    }
    // ---- TRQ: green 0..100, yellow 100..106, red radial 106; the bug goes with the condition lever at START & FEATHER or FUEL OFF
    const Dial dtrq = {0, 106, 100, 106};
    const bool bug_on = rv && (e.cl[i] > 1.5 || PW.af_test == 1);
    dial(TX[i], 775.5f, 88, dtrq, e.trq[i], ecu_ok[i], false, 40, -21, 23, -50, PW.trq_state[i], bug_on ? PW.trq_bug[i] : -1, false, "---", -1, 0, 199);
    // ---- NH: white to 64.2, green to the red radial of the rating
    const double nh_red = PW.nh_red[i] > 50 ? PW.nh_red[i] : 100;
    const Dial dnh = {0, nh_red, nh_red, nh_red, 64.2};
    dial(NX[i], 650.5f, 55.5f, dnh, e.nh[i], ecu_ok[i], true, 33, -18, 33, -44, PW.nh_state[i], -1, false, "---", -1, 0, 199.9);
    // ---- PROP RPM: white to 660, green to 1020, yellow to the red radial 1071; readout in steps of 10
    const Dial dnp = {0, 1071, 1020, 1071, 660};
    dial(PX[i], 531.5f, 76.5f, dnp, e.np[i], ecu_ok[i], false, 40, -10, 50, -55, PW.np_state[i], -1, true, "----");
    // ---- ITT: white to 250, green to the red radial of the rating; red triangle at 920 C during a start and 30 s after it
    const double itt_red = PW.itt_red[i] > 500 ? PW.itt_red[i] : 880;
    const Dial ditt = {0, itt_red, itt_red, itt_red, 250};
    static double t_st[2] = {-99, -99};
    if (PW.itt_start[i]) t_st[i] = scr::now();
    dial(PX[i], 348.5f, 76.5f, ditt, e.itt[i], ecu_ok[i], false, 40, -37, 34, -59, PW.itt_state[i], -1, false, "----", scr::now() - t_st[i] < 30 ? 920 : -1, -99, 1999);
    // ---- labels + FF / NL digital (outboard)
    const int al = i ? g::RIGHT : g::LEFT;
    const float lx = i ? 702 : 58, vff = i ? 721 : 127, vnl = i ? 705 : 108;
    lbl2(lx, 745, "NH", "%RPM", al);
    lbl2(lx, 487, "FF", kg ? "KG/H" : "PPH", al);
    if (ecu_ok[i]) TF(vff, 430, 36, PURE_W, g::RIGHT, "%.0f", ff_readout(e.ff[i] * mk)); else T(vff, 430, "----", 36, PURE_W, g::RIGHT);
    lbl2(lx, 332, "NL", "%RPM", al);
    const double nl_red = PW.nl_red[i] > 50 ? PW.nl_red[i] : 100;
    if (ecu_ok[i]) TF(vnl, 275, 36, e.nl[i] > nl_red + 0.05 ? RED : PURE_W, g::RIGHT, "%.0f", clamp(e.nl[i], 0, 199)); else T(vnl, 275, "---", 36, PURE_W, g::RIGHT);
    // ---- OIL dual dial
    const float lcx = i ? 637 : 150;                                   // labels + digits
    const float cx = i ? 626 : 145.5f, cy = 143.5f, r = 51.3f;
    const double ot_red = PW.oilt_max[i] > 100 ? PW.oilt_max[i] : 107, glo = clamp(PW.oilt_grn[i], 0, 65);
    auto ta = [&](double v) { return pw_ang(OT, 2, v); };
    auto pa = [&](double v) { return pw_ang(OP, 4, v); };
    const bool io = iop_lost(i) > 1.2 || !oilp_ind(i);   // oil pressure and fuel temperature of this side come through its I/O processor; or only the pressure reading is lost
    const double ot = e.oil_t[i], op = i && scr::now() - t_glitch < 0.6 ? 299 : e.oil_p[i];
    const Col tc = st_col(PW.oilt_state[i]), pcol = st_col(PW.oilp_state[i]);
    if (ecu_ok[i]) {   // temperature: yellow / green change at 0 C (55 / 65 C with the propeller heat), yellow 107..125 while 125 C is allowed
      arc_seg(cx, cy, r, ta(-40), ta(glo), ARC_Y, 4); arc_seg(cx, cy, r, ta(glo), ta(107), ARC_G, 4);
      if (ot_red > 110) arc_seg(cx, cy, r, ta(107), ta(125), ARC_Y, 4);
      arc_seg(cx, cy, r, ta(ot_red), ta(163), WHT, 3.5f); arc_seg(cx, cy, r, ta(-62), ta(-40), WHT, 3.5f);
      red_radial(cx, cy, r, ta(-40), 10); red_radial(cx, cy, r, ta(ot_red), 10);
    } else arc_seg(cx, cy, r, ta(-62), ta(163), WHT, 3.5f);
    if (!ecu_ok[i] || io) arc_seg(cx, cy, r, pa(0), pa(100), WHT, 3.5f);
    else {   // the scale stays in view as long as the reading is valid, engine stopped too
      arc_seg(cx, cy, r, pa(0), pa(44), WHT, 3.5f); arc_seg(cx, cy, r, pa(44), pa(61), ARC_Y, 4);
      arc_seg(cx, cy, r, pa(61), pa(72), ARC_G, 4); arc_seg(cx, cy, r, pa(72), pa(100), ARC_Y, 4); red_radial(cx, cy, r, pa(44), 10);
    }
    for (int k = 0; k < (io ? 1 : 2) && ecu_ok[i]; k++) {   // needles from the hub, widest at mid length
      const float a = rad(k ? pa(op) : ta(ot)), ux = std::cos(a), uy = std::sin(a), rm = r * 0.45f, rt = r - 5.5f;
      float p[14] = {cx - uy * 4, cy + ux * 4, cx + ux * rm - uy * 5.2f, cy + uy * rm + ux * 5.2f, cx + ux * rt - uy, cy + uy * rt + ux,
                     cx + ux * rt + uy, cy + uy * rt - ux, cx + ux * rm + uy * 5.2f, cy + uy * rm - ux * 5.2f, cx + uy * 4, cy - ux * 4, cx, cy};
      g::poly(p, 6, k ? pcol : tc);
    }
    g::circle(cx, cy, 7, true, BG); g::circle(cx, cy, 7, false, PURE_W, 2.5f);
    T(lcx - 88, 215, "\xc2\xb0" "C", 21, UBL, g::LEFT);
    T(lcx + 3, 215, "OIL", 28, WHT, g::CENTER);
    T(lcx + 45, 215, "PSI", 21, UBL, g::LEFT);
    if (ecu_ok[i]) TF(lcx - 95, 187, 30, tc, g::LEFT, "%.0f", clamp(ot, -99, 199)); else T(lcx - 95, 187, "---", 30, PURE_W, g::LEFT);
    if (ecu_ok[i] && !io) TF(lcx + 90, 187, 30, pcol, g::RIGHT, "%.0f", clamp(op, 0, 299)); else T(lcx + 90, 187, "---", 30, PURE_W, g::RIGHT);
  }
  T(383, 860, "TRQ", 30, WHT, g::CENTER); T(383, 838, "%", 21, UBL, g::CENTER);
  T(383, 600, "PROP", 30, WHT, g::CENTER); T(383, 577, "RPM", 21, UBL, g::CENTER);
  T(383, 415, "ITT", 30, WHT, g::CENTER); T(383, 393, "\xc2\xb0" "C", 21, UBL, g::CENTER);
  const int em = (int)lvg(lv_edmsg);
  const double tn = scr::now();
  static Since s_up, s_arm, s_chk;
  const bool up_c = (ecu_ok[0] && PW.uptrim[0]) || (ecu_ok[1] && PW.uptrim[1]) || PW.af_test_up;
  if (const double t = s_up.get(up_c); up_c) msg(897, "UPTRIM", 24, PURE_W, t < 5);
  const bool chk = em & disp::EM_CHECK_ED;
  if (const double t = s_chk.get(chk); chk && (t >= 5 || blink(1.0, 0.5))) T(383, 700, "[CHECK ED]", 26, YEL, g::CENTER);
  const double t_arm = s_arm.get(PW.af_arm);
  if (PW.af_arm) msg(668, "A/F ARM", 26, PURE_W, t_arm < 2);
  else if (PW.af_select) msg(668, "A/F SELECT", 26, PURE_W, false);
  if (PW.rdc_np_msg) T(383, 935, "REDUCED NP LANDING", 26, PURE_W, g::CENTER);   // top line, above the TRQ dials
  // ---- overspeed governor / autofeather test, per side below the NH dial: IN PROG (white), PASSED (green), ABORT / FAILED (yellow)
  { const int osg = (em & disp::EM_OSG_TEST) ? 1 : (em >> 29) & 3 ? ((em >> 29) & 3) + 1 : 0, st = PW.af_test > 0 && PW.af_test < 5 ? PW.af_test : osg;
    static const char *RES[5] = {"", "IN PROG", "PASSED", "ABORT", "FAILED"};
    for (int i = 0; i < 2 && st > 0; i++) {
      if (!ecu_ok[i]) continue;
      T(NX[i], 575, PW.af_test > 0 ? "A/F TEST" : "OSG TEST", 22, PURE_W, g::CENTER);
      T(NX[i], 550, RES[st], 22, st == 1 ? PURE_W : st == 2 ? GRN : YEL, g::CENTER);
    } }
  // ---- fuel quantity / temperature, SAT. Imbalance: [BALANCE] and the digits yellow, flashing; a dead indication reads dashes
  const double q0 = S.fu.tank_kg[0] * mk, q1 = S.fu.tank_kg[1] * mk;
  const bool imbal = FI.balance, fl = imbal && !blink(1.0, 0.5);
  T(383, 228, "FUEL", 30, WHT, g::CENTER);
  const double qs = kg ? 5 : 10;   // digit steps: 10 LBS or 5 KG
  auto qr = [&](double q) { return clamp(std::round(q / qs) * qs, 0, 9990); };
  if (FI.qty_valid[0]) TF(360, 185, 32, imbal ? YEL : PURE_W, g::RIGHT, "%.0f", qr(q0)); else T(360, 185, "----", 32, PURE_W, g::RIGHT);
  if (FI.qty_valid[1]) TF(430, 185, 32, imbal ? YEL : PURE_W, g::LEFT, "%.0f", qr(q1)); else T(430, 185, "----", 32, PURE_W, g::LEFT);
  if (imbal && !fl) T(383, 256, "[BALANCE]", 24, YEL, g::CENTER);
  T(395, 187, kg ? "KG" : "LBS", 21, UBL, g::CENTER);
  { char a[2][16], f[2][16];
    for (int i = 0; i < 2; i++) {
      if (FI.qty_valid[i]) std::snprintf(a[i], 16, "%.0f", qr(i ? q1 : q0)); else std::snprintf(a[i], 16, "----");
      if (ecu_ok[i]) std::snprintf(f[i], 16, "%.0f", ff_readout(e.ff[i] * mk)); else std::snprintf(f[i], 16, "--");
    }
    std::snprintf(g_ed_probe, sizeof g_ed_probe, "qty=%s ff=%s q1=%s q2=%s ff1=%s ff2=%s", kg ? "KG" : "LBS", kg ? "KG/H" : "PPH", a[0], a[1], f[0], f[1]); }
  auto ftc = [](double t) { return t > 71 ? RED : t < 0 ? ARC_Y : PURE_W; };   // fuel inlet temperature: red above 71, yellow below 0
  if (FI.temp_valid[0] && iop_lost(0) <= 1.2) TF(360, 152, 32, ftc(FI.htr_t[0]), g::RIGHT, "%+.0f", FI.htr_t[0]); else T(360, 152, "---", 32, PURE_W, g::RIGHT);
  T(395, 154, "\xc2\xb0" "C", 21, UBL, g::CENTER);
  if (FI.temp_valid[1] && iop_lost(1) <= 1.2) TF(430, 152, 32, ftc(FI.htr_t[1]), g::LEFT, "%+.0f", FI.htr_t[1]); else T(430, 152, "---", 32, PURE_W, g::LEFT);
  static int l_adct = -1; if (l_adct < 0) l_adct = lv("DH8D_ADC_TEST_ON");   // the SAT comes from ADC 1: its test value is -15 C
  const double sat = std::lround(lvg(l_adct)) == 1 ? -15.0 : D.sat;
  T(362, 103, "SAT", 28, WHT, g::RIGHT); { char sb[12]; std::snprintf(sb, sizeof sb, "%+.0f", sat); T(372, 103, sb, 32, PURE_W, g::LEFT); T(372 + tw(sb, 32) + 5, 105, "\xc2\xb0" "C", 21, UBL); }
  static Since s_ice;
  const bool incr = on(REF_SPD);
  const double t_ice = s_ice.get(S.ic.ice_det && incr);
  if (S.ic.ice_det && incr) msg(70, "ICE DETECTED", 26, PURE_W, t_ice < 5);
  else if (S.ic.ice_det && blink(1.0, 0.5)) T(383, 70, "ICE DETECTED", 26, AMB, g::CENTER);
  if (incr) T(383, 42, "[INCR REF SPEED]", 24, PURE_W, g::CENTER);
  // ---- bottom line (white), one message each, the first of the list that applies: left = flight data processing, centre = powerplant, right = displays
  struct M { int bits; bool all; const char *t; };   // all: only with every bit of the group
  using namespace disp;
  static const M IFC[] = {{EM_IOP1_FAIL | EM_IOP2_FAIL, true, "IOPS FAIL"}, {EM_IOP1_FAIL, false, "IOP1 FAIL"}, {EM_IOP2_FAIL, false, "IOP2 FAIL"}, {EM_IOP_BAD_CONF, false, "IOP BAD CONF"},
    {EM_IOM1_FAIL | EM_IOM2_FAIL, true, "IOMS FAIL"}, {EM_IOM1_FAIL, false, "IOM1 FAIL"}, {EM_IOM2_FAIL, false, "IOM2 FAIL"},
    {EM_WTG1_FAIL | EM_WTG2_FAIL, true, "WTGS FAIL"}, {EM_WTG1_FAIL, false, "WTG1 FAIL"}, {EM_WTG2_FAIL, false, "WTG2 FAIL"},
    {EM_WOW_IOP1 | EM_WOW_IOP2, true, "WOW / IOPS FAIL"}, {EM_WOW_IOP1, false, "WOW / IOP1 FAIL"}, {EM_WOW_IOP2, false, "WOW / IOP2 FAIL"}, {EM_GPWS_IF_FAIL, false, "GPWS I/F FAIL"},
    {EM_RA1_FAIL | EM_RA2_FAIL, true, "RAS FAIL"}, {EM_RA1_FAIL, false, "RA1 FAIL"}, {EM_RA2_FAIL, false, "RA2 FAIL"}};
  static const M DSP[] = {{EM_DU_BAD_CONF, false, "DU BAD CONF"}, {EM_FANS_FAIL, false, "FANS FAIL"}, {EM_ED_MON_FAIL, false, "ED MON FAIL"},
    {EM_PFD1_MON_FAIL | EM_PFD2_MON_FAIL, true, "PFDS MON FAIL"}, {EM_PFD1_MON_FAIL, false, "PFD1 MON FAIL"}, {EM_PFD2_MON_FAIL, false, "PFD2 MON FAIL"}, {EM_HOT_DISPLAYS, false, "HOT DISPLAYS"},
    {EM_HOT_PFD1, false, "HOT PFD 1"}, {EM_HOT_MFD1, false, "HOT MFD 1"}, {EM_HOT_ED, false, "HOT ED"}, {EM_HOT_MFD2, false, "HOT MFD 2"}, {EM_HOT_PFD2, false, "HOT PFD 2"},
    {EM_PFD1_LINK, false, "PFD 1 LINK FAIL"}, {EM_MFD1_LINK, false, "MFD 1 LINK FAIL"}, {EM_MFD2_LINK, false, "MFD 2 LINK FAIL"}, {EM_PFD2_LINK, false, "PFD 2 LINK FAIL"}};
  auto pick = [&](const M *m, int n) -> const char * { for (int k = 0; k < n; k++) if (m[k].all ? (em & m[k].bits) == m[k].bits : (em & m[k].bits) != 0) return m[k].t; return nullptr; };
  auto low = [&](const char *t, float x, int al) { const float w = tw(t, 28); T(x, 13, t, w > 236 ? 28 * 236 / w : 28, PURE_W, al); };
  const char *t_ifc = pick(IFC, (int)(sizeof IFC / sizeof *IFC)), *t_dsp = pick(DSP, (int)(sizeof DSP / sizeof *DSP));
  if (t_ifc) low(t_ifc, 27, g::LEFT);
  if (t_dsp) low(t_dsp, 733, g::RIGHT);
  static double du_t[2] = {-1, -1};   // FADEC x/DU: a channel of the FADEC lost for more than 10 s
  bool du[2];
  for (int i = 0; i < 2; i++) { const bool f = bus && (PW.c_fadec[i] || PW.fadec_fail[i]); if (!f) du_t[i] = -1; else if (du_t[i] < 0) du_t[i] = tn; du[i] = f && tn - du_t[i] > 10; }
  if (PW.pwrplant_adv[0] || PW.pwrplant_adv[1]) T(383, 13, "POWERPLANT", 28, PURE_W, g::CENTER);
  else if (du[0] || du[1]) T(383, 13, du[0] && du[1] ? "FADECS/DU" : du[0] ? "FADEC 1/DU" : "FADEC 2/DU", 28, PURE_W, g::CENTER);
  { static int l_n = -1; if (l_n < 0) l_n = lv("DH8D_ED_ADV_N"); lvs(l_n, (t_ifc != nullptr) + (t_dsp != nullptr) + (PW.pwrplant_adv[0] || PW.pwrplant_adv[1] || du[0] || du[1]) + PW.rdc_np_msg); }   // test output: messages shown
  (void)on_mfd;
}

}  // namespace gfx
}  // namespace dh8d

extern "C" __attribute__((export_name("dh8d_ed_probe"))) const char *dh8d_ed_probe() { return dh8d::gfx::g_ed_probe; }
#ifdef DH8D_EFB_SMOKE
extern "C" __attribute__((export_name("dh8d_ed_text"))) const char *dh8d_ed_text() { return dh8d::gfx::g_edt; }
#endif
