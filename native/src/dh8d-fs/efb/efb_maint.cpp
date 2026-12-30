#include <cmath>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "../rec.h"
#include "../sys.h"
#include "../pwr.h"

namespace dh8d {
namespace efb {
using namespace ui;

static int g_page = 0;
static const char *const kMon[13] = {"", "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};

static const char *hm(double s) {   // "12:34" hours:minutes of a duration
  static char b[4][24]; static int r = 0; char *o = b[r = (r + 1) & 3];
  const long m = std::lround(std::fmax(0, s) / 60);
  std::snprintf(o, 24, "%ld:%02ld", m / 60, m % 60);
  return o;
}
static const char *tod(double s) {  // UTC time of day "14:03Z", "--:--" unknown
  static char b[8][16]; static int r = 0; char *o = b[r = (r + 1) & 7];
  if (s < 0) { std::snprintf(o, 16, "--:--"); return o; }
  const long m = (long)(std::fmod(s, 86400) / 60);
  std::snprintf(o, 16, "%02ld:%02ldZ", m / 60, m % 60);
  return o;
}
static const char *dmy(int y, int mo, int d) {
  static char b[4][24]; static int r = 0; char *o = b[r = (r + 1) & 3];
  if (y <= 0 || mo < 1 || mo > 12) std::snprintf(o, 24, "--"); else std::snprintf(o, 24, "%d %s %d", d, kMon[mo], y);
  return o;
}
static void val(char *o, int n, int kind, double v) {
  if (kind == EX_OVW_LDG) std::snprintf(o, n, "%s", wfmt(v));
  else if (kind == EX_G_POS || kind == EX_G_NEG) std::snprintf(o, n, "%+.2f g", v);
  else std::snprintf(o, n, "%.0f %s", v, exc_unit(kind));
}

void maint_update() {
  static bool told = false;
  if (told || !TLOG.loaded) return;
  told = true;
  const int open = exc_open();
  if (open) toast(T_WARN, "Tech log %s: %d open item%s - Failures & Maintenance > Maintenance", TLOG.reg, open, open > 1 ? "s" : "");
}

static void pager(float y, int pages) {
  const Pal &p = P();
  if (g_page >= pages) g_page = pages - 1;
  if (g_page < 0) g_page = 0;
  if (pages <= 1) return;
  if (button_t(1250, y, 56, 52, "<", "mt:prev", B_NORMAL, g_page > 0, 28)) g_page--;
  textf(1368, y + 36, 24, p.text, C, "%d / %d", g_page + 1, pages);
  if (button_t(1430, y, 56, 52, ">", "mt:next", B_NORMAL, g_page < pages - 1, 28)) g_page++;
}

static void top_cards() {   // both sections: airframe totals + open items
  const Pal &p = P();
  char b[200], c[64];
  std::snprintf(b, sizeof b, "Airframe %s", TLOG.loaded ? TLOG.reg : "...");
  card(40, 84, 720, 330, b);
  float y = 170;
  kv(64, y, 672, "Flight hours", hm(TLOG.air_s), p.text, 26); y += 40;
  kv(64, y, 672, "Block hours", hm(TLOG.block_s), p.text, 26); y += 40;
  std::snprintf(b, sizeof b, "%d / %d", TLOG.cycles, TLOG.landings);
  kv(64, y, 672, "Cycles / landings", b, p.text, 26); y += 40;
  for (int i = 0; i < 2; i++) {
    std::snprintf(c, sizeof c, "Engine %d hours / starts", i + 1); std::snprintf(b, sizeof b, "%s / %d", hm(TLOG.eng_s[i]), TLOG.eng_starts[i]);
    kv(64, y, 672, c, b, p.text, 26); y += 40;
  }
  std::snprintf(b, sizeof b, "%s / %d", hm(TLOG.apu_s), TLOG.apu_starts);
  kv(64, y, 672, "APU hours / starts", b, p.text, 26);

  card(780, 84, 716, 330, "Open items");
  const int open = exc_open(), act = fail_active();
  std::snprintf(b, sizeof b, "%d open tech log entr%s", open, open == 1 ? "y" : "ies");
  text(804, 170, b, 28, open ? p.bad : p.sub, L, open > 0);
  std::snprintf(b, sizeof b, "%d active failure%s", act, act == 1 ? "" : "s");
  text(804, 212, b, 28, act ? p.bad : p.sub, L, act > 0);
  if (button_t(804, 244, 214, 76, "Sign off", "mt:signoff", B_ACCENT, open > 0, 24)) { exc_signoff_all(); toast(T_OK, "Tech log: inspection signed off"); }
  if (button_t(1031, 244, 214, 76, "Repair failures", "mt:repair", B_NORMAL, act > 0 || lock_count() > 0, 24)) fail_repair_all();
  const bool used = SF.bottle_used[0] || SF.bottle_used[1] || SF.apu_bottle_used || SF.bagg_low[0] || SF.bagg_low[1];
  if (button_t(1258, 244, 214, 76, "Fire bottles", "mt:bottles", B_NORMAL, used, 24)) {
    if (S.on_ground && !S.en.running[0] && !S.en.running[1] && !S.en.apu_run) { static int l_bs = -1; if (l_bs < 0) l_bs = lv("DH8D_FIRE_BTL_SERVICE"); lvs(l_bs, 1); toast(T_OK, "Fire bottles recharged"); }
    else toast(T_WARN, "Fire bottles: on the ground, engines and APU stopped");
  }
  text(804, 360, "Sign off: the inspection after an exceedance is done; the", 21, p.sub);
  text(804, 388, used ? "entries stay in the log as closed. A fire bottle is discharged." : "entries stay in the log as closed.", 21, used ? p.warn : p.sub);
}
static const int kPer = 6;
static void draw_techlog() {
  const Pal &p = P();
  char b[200], c[64];
  top_cards();
  card(40, 434, 1456, 526);
  text(64, 486, "Tech log: exceedances, newest first", 26, p.text, L, true);
  const int per = kPer;
  {
    const int n = TLOG.nexc, pages = n ? (n + per - 1) / per : 1;
    pager(446, pages);
    if (!n) { text(768, 690, "No exceedance recorded on this airframe.", 28, p.sub, C); return; }
    for (int r = 0; r < per; r++) {
      const int i = n - 1 - (g_page * per + r);
      if (i < 0) break;
      const TlEntry &e = TLOG.exc[i];
      const float ry = 520 + r * 72;
      if (r) rect(64, ry - 6, 1408, 1, p.line);
      char v[48], lim[48];
      val(v, sizeof v, e.kind, e.peak); val(lim, sizeof lim, e.kind, e.limit);
      if (e.eng) std::snprintf(c, sizeof c, "ENG %d %s", e.eng, exc_name(e.kind)); else std::snprintf(c, sizeof c, "%s", exc_name(e.kind));
      std::snprintf(b, sizeof b, "%s  %s  %s", dmy(e.y, e.mo, e.d), tod(e.utc), c);
      text(64, ry + 26, b, 25, e.open ? p.bad : p.text, L, true);
      char d2[32] = "";
      if (e.dur > 0) std::snprintf(d2, sizeof d2, ", %.0f s", e.dur);
      if (!exc_unit(e.kind)[0]) std::snprintf(b, sizeof b, "recorded, at %.0f ft / %.0f KIAS", e.alt, e.ias);   // a record without a value
      else std::snprintf(b, sizeof b, "%s (limit %s)%s, at %.0f ft / %.0f KIAS", v, lim, d2, e.alt, e.ias);
      text(64, ry + 54, b, 21, p.sub);
      text(1472, ry + 26, e.open ? "OPEN" : "closed", 22, e.open ? p.bad : p.sub, R, e.open);
    }
  }
}
static void draw_logbook() {
  const Pal &p = P();
  char b[200];
  top_cards();
  card(40, 434, 1456, 526);
  text(64, 486, "Logbook: flights, newest first", 26, p.text, L, true);
  const int per = kPer;
  {
    const int n = TLOG.nflt, pages = n ? (n + per - 1) / per : 1;
    pager(446, pages);
    if (!n) { text(768, 690, "No flight logged on this airframe yet.", 28, p.sub, C); return; }
    for (int r = 0; r < per; r++) {
      const int i = n - 1 - (g_page * per + r);
      if (i < 0) break;
      const FlightRec &f = TLOG.flt[i];
      const float ry = 520 + r * 72;
      if (r) rect(64, ry - 6, 1408, 1, p.line);
      std::snprintf(b, sizeof b, "%s  %s - %s   block %s   flight %s", dmy(f.y, f.mo, f.d), f.from, f.to, hm(f.block_s), hm(f.flight_s));
      text(64, ry + 26, b, 25, p.text, L, true);
      std::snprintf(b, sizeof b, "out %s  off %s  on %s  in %s   landing %.0f fpm, %.2f g", tod(f.out), tod(f.off), tod(f.on), tod(f.in), f.rate_fpm, f.ldg_g);
      text(64, ry + 54, b, 21, f.rate_fpm >= 600 ? p.bad : p.sub);
    }
  }
}

// ---- sections of the Maintenance tab: a list (join point) ---------------------------------------------------------------------
// The switch sits at the right end of the app's tab strip (drawn before below_tabs(), so every section keeps the whole
// 1536 x 960 frame below the tabs). Another maintenance page joins by adding a row {name, draw}; its widgets are hit-tagged
// "mt:sec:<name>" on the switch. Circuit breakers: {"Circuit breakers", draw_cb_maint}.
struct MaintSec { const char *name; void (*draw)(); };
void draw_cb_maint();   // efb_cb.cpp: circuit breakers
static const MaintSec kMaintSec[] = {
  {"Tech log", draw_techlog},
  {"Logbook", draw_logbook},
  {"Circuit breakers", draw_cb_maint},
};
static const int kMaintSecN = (int)(sizeof kMaintSec / sizeof kMaintSec[0]);
static int g_sec = 0;
void maint_sections(float strip_w) {   // in the tab strip frame (tu_begin), right-aligned, 40 px high
  if (kMaintSecN < 2) return;
  float w[16], tot = 0;
  for (int k = 0; k < kMaintSecN && k < 16; k++) { w[k] = text_wb(kMaintSec[k].name, 20) + 36; tot += w[k] + 8; }
  float x = strip_w - 16 - tot + 8;
  for (int k = 0; k < kMaintSecN && k < 16; k++) {
    char tag[48]; std::snprintf(tag, sizeof tag, "mt:sec:%s", kMaintSec[k].name);
    if (button_t(x, 8, w[k], 40, kMaintSec[k].name, tag, k == g_sec ? B_ON : B_NORMAL, true, 20) && g_sec != k) { g_sec = k; g_page = 0; }
    x += w[k] + 8;
  }
}
void draw_maint() { kMaintSec[g_sec >= 0 && g_sec < kMaintSecN ? g_sec : 0].draw(); }

}  // namespace efb
}  // namespace dh8d
