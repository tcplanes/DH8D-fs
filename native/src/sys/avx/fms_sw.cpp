#include "fms_pg.h"

namespace dh8 {
namespace avx {
namespace fms {

double FMC_BUS_DELAY = 5.5;
const char *sw_ver() { return "3000"; }
const char *sw_acft() { return "M"; }
const char *acft_type() { return "DHC-8-400"; }

// MAINT > STATIC TEST: CDU test patterns cycling every STEST_T s until BACK (ground only)
static const double STEST_T = 2.5; static const int STEST_N = 7;
void sw_static_test() {
  if (!POS.on_ground) { flash("ON GROUND ONLY"); return; }
  CTX.stest = true; CTX.stest_t = 0;
  UI.dim_inset = false;
  dlog(1, "CDU static test started");
}
static void (*config_build_old)(View &, int) = nullptr;
static void config_build_new(View &v, int sub) {
  if (config_build_old) config_build_old(v, sub);
  for (int c = 18; c <= 24; c++) v.cells[3][c] = Cell();
  TR(v, 3, sw_ver(), C_G);
}

// CONFIRM OFF: the next start is a cold start (INIT page), not a STANDBY RESUME
static void sw_off_tick() { if (PWR.hard_off && !PWR.on) { PWR.off_z = NIL; PWR.accepted = false; PWR.hard_off = false; } }
void sw_tick(double dt) {
  sw_off_tick();
  if (CTX.stest) { CTX.stest_t += dt; if (!PWR.on) CTX.stest = false; }
}

bool sw_press_filter(const char *key) {
  if (CTX.video) { CTX.video = false; return true; }
  if (CTX.stest) {
    if (streq(key, "back")) { CTX.stest = false; dlog(1, "CDU static test ended"); }
    return true;
  }
  if (streq(key, "pwr_dim") && !UI.dim_inset) CTX.dimw = 0;
  return false;
}


// ---------------------------------------------------------------- screens drawn instead of a page
static const char CHARSET[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-+/.,:()#*<>=?!\x1b\x1a\x18\x19\x1f";
static void sw_test_pattern(View &v) {
  int k = (int)std::floor(CTX.stest_t / STEST_T) % STEST_N + 1;
  if (k == 1 || k == 2) {
    int i = 1, nc = (int)sizeof CHARSET - 1;
    for (int r = 1; r <= 11; r++) {
      char line[25];
      for (int c = 0; c < 24; c++) { line[c] = CHARSET[(i - 1) % nc]; i++; }
      line[24] = 0;
      V_put(v, r, 1, line, C_G, k == 2);
    }
  } else if (k == 3 || k == 6) {
    v.special = VS_SW_FILL; v.sp[0] = k;
  } else if (k == 4) {
    for (int r = 1; r <= 11; r++) for (int c = 1; c <= 24; c++) if ((r + c) % 2 == 0) V_put(v, r, c, " ", C_W, false, true);
  } else if (k == 5) {
    for (int c = 0; c <= 24; c += 2) V_line(v, c, 0.05, c, 11.95, C_G, 1);
    for (int r = 0; r <= 12; r++) V_line(v, 0, r, 24, r, C_G, 1);
    static const int LR[5] = {3, 5, 7, 9, 11};
    char al[2] = {ARR_L, 0}, ar[2] = {ARR_R, 0};
    for (int r : LR) { V_put(v, r, 1, al, C_W); V_put(v, r, 24, ar, C_W); }
    V_put(v, 6, 7, "STATIC TEST", C_W);
  } else {
    static const char *N[7] = {"GREEN", "WHITE", "CYAN", "MAGENTA", "AMBER", "YELLOW", "RED"};
    static const int CC[7] = {C_G, C_W, C_C, C_M, C_A, C_Y, C_R};
    char arr[14]; std::memset(arr, ARR_R, 13); arr[13] = 0;
    for (int i = 0; i < 7; i++) V_put(v, 2 + i, 2, F("%s %s", N[i], arr), CC[i]);
  }
  if (k != 3 && k != 6 && k != 4) { const char *cap = F(" STATIC TEST %d/%d  BACK ", k, STEST_N); V_put(v, 11, (24 - slen(cap)) / 2 + 1, cap, C_W, true, true); }
}
bool sw_draw_screen(View &v) {
  if (PWR.boot_t < 0) { v.special = VS_BUS_FAIL; return true; }   // FMC not (yet) on the CDU data bus
  if (CTX.video) { V_put(v, 6, 5, "NO VIDEO SOURCE", C_W, true); return true; }
  if (CTX.stest) { sw_test_pattern(v); return true; }
  if (PWR.boot_t < 3) {
    V_put(v, 1, 11, "FMS", C_G);
    V_put(v, 3, 1, acft_type(), C_G);
    static const char *items[6] = {"CPU", "RAM", "DATABASE", "CONFIG MODULE", "AUXILIARY", "PAS/ARINC"};
    for (int i = 1; i <= 6; i++) {
      V_put(v, 4 + i, 3, items[i - 1], C_G);
      if (PWR.boot_t > 0.4 * i) V_put(v, 4 + i, 17, "PASS", C_G);
    }
    return true;
  }
  return false;
}

static void sw_roles(View &v) {
  for (int r = 1; r <= 11; r++) for (int c = 1; c <= 24; c++) {
    Cell &e = v.cells[r][c];
    if (!e.ch) continue;
    if (e.col == C_LA) {
      // a small label directly in front of its value ("ACT121.600") stays small, it would run into the value
      int k = c; while (k < 24 && v.cells[r][k + 1].ch && v.cells[r][k + 1].col == C_LA) k++;
      const char last = v.cells[r][k].ch, next = k < 24 ? v.cells[r][k + 1].ch : 0;
      if (!(last >= 'A' && last <= 'Z' && next > ' ')) e.small = false;
    }
  }
  for (int i = 0; i < v.ngfx && i < 48; i++) if (v.gfx[i].col == C_BR || v.gfx[i].col == C_O) v.gfx[i].w = 2.2f;
}
void sw_post_build(View &v, const Page *p) {
  // small white texts of the common pages are their labels
  if (!page_is_3000(p)) for (int r = 1; r <= 11; r++) for (int c = 1; c <= 24; c++) { Cell &e = v.cells[r][c]; if (e.ch && e.small && e.col == C_W && !e.inv) e.col = C_LA; }
  if (!page_is_3000(p) && v.title_col == C_C) v.title_col = C_G;
  sw_roles(v);
}
void sw_title(View &v, const Page *p, bool msgs, bool flashing) {
  if (!v.tgap && !page_is_3000(p)) v.tgap = UI.page == "FUEL" ? 3 : UI.page == "FPL" ? 3 : UI.page == "NAV" ? 4 : 0;
  if (SETTINGS.mono) { for (int r = 1; r <= 11; r++) for (int c = 1; c <= 24; c++) if (v.cells[r][c].ch) v.cells[r][c].col = C_G; v.title_col = C_G; }
  if (!v.notitle) {
    int sub = v.sub_override ? v.sub_override : UI.sub;
    char pg[16] = "";
    if (v.n >= 1 && !v.nopage) std::snprintf(pg, sizeof pg, !v.pgfmt.empty() ? v.pgfmt.c() : "%d/%d", sub, v.n);
    char full[48];
    if (pg[0]) { int g = v.tgap ? v.tgap : 1; std::snprintf(full, sizeof full, "%s%*s%s", v.title.c(), g, "", pg); }
    else std::snprintf(full, sizeof full, "%s", v.title.c());
    int cc = (24 - slen(full)) / 2 + 1; int c0 = v.tcol ? v.tcol : (cc < 1 ? 1 : cc);
    V_put(v, 1, c0, full, v.title_col ? v.title_col : C_G);
  }
  if (!v.tleft.empty()) V_put(v, 1, 2, v.tleft.c(), v.tleft_col ? v.tleft_col : C_W);
  if (fms_indep_mark()) V_put(v, 1, 1, "I", C_W, false, true);   // dual FMS, not synchronised
  if (p->menu || p->menu_fn) {
    const double c = 20; const int mc = C_G;
    V_put(v, 1, 20, "M", mc, true);
    V_line(v, c - 0.92, 0.12, c - 0.08, 0.12, mc, 1.8); V_line(v, c - 0.08, 0.12, c - 0.08, 0.92, mc, 1.8);
    V_line(v, c - 0.08, 0.92, c - 0.92, 0.92, mc, 1.8); V_line(v, c - 0.92, 0.92, c - 0.92, 0.12, mc, 1.8);
  }
  if (msgs) V_put(v, 1, 21, "MSG", flashing ? C_DIMW : C_W);   // off phase dim (msg_blink_on)
}

// registered after all base pages
void sw_register() {
  static Page config;
  if (const Page *p = page_find_base("CONFIG")) if (p->build != config_build_new) { config = *p; config_build_old = p->build; config.build = config_build_new; pages_register(&config); }
}

}  // namespace fms
}  // namespace avx
}  // namespace dh8
