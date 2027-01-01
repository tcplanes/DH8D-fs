#include "efb.h"
#include "../../sys/avx/fms_ctx.h"
#include "../../sys/avx/navdb.h"
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#ifndef DH8_MSFS2020
#include <MSFS/MSFS.h>
#include <MSFS/MSFS_Charts.h>
#include <MSFS/MSFS_Render.h>
#include <MSFS/Render/nanovg.h>
#endif

namespace dh8d {
namespace efb {
const dh8::avx::fms::PlanRoute &route_plan();
namespace {

#ifdef DH8_MSFS2020

// MSFS 2020 has no Charts API. The stub keeps the 2020 module free of those imports.

#else

constexpr const char *kProvider = "LIDO";

enum { ST_IDLE, ST_INDEX, ST_LIST, ST_PAGES, ST_IMAGE, ST_VIEW };
enum { CAP_CATS = 64, CAP_CHARTS = 256, CAP_PAGES = 32, CAP_URLS = 16, CAP_AREAS = 32, CAP_IMG = 16384 };

static int g_st = ST_IDLE;
static char g_apt[8] = "";
static char g_loaded[8] = "";
static char g_status[160] = "Enter an airport ICAO.";
static char g_chart_name[96] = "";
static bool g_edit = false;

static FsChartIndex *g_index = nullptr;
static FsChartPages *g_pages = nullptr;
static int g_img = -1;
static int g_img_w = 0, g_img_h = 0;
static int g_img_draw_logged = 0;
static int g_image_retry = 0;
static bool g_full = false;
static int g_page = 0;
static int g_url = 0;
static int g_cat = -1;          // -1 = every category
static int g_scroll = 0;
static int g_sb_drag = 0;
static float g_sb_y0 = 0;
static int g_sb_s0 = 0;
static bool g_ldrag = false;
static bool g_lmoved = false;
static float g_ldy = 0;
static int g_ls0 = 0;
static int g_lpress = -1;
static unsigned g_seq = 1;
static unsigned g_index_seq = 0, g_pages_seq = 0, g_image_seq = 0, g_context_seq = 0;
static bool g_index_busy = false, g_pages_busy = false, g_image_busy = false;
static bool g_want_index = false, g_want_pages = false, g_want_image = false;
static char g_index_apt[8] = "";
static char g_want_guid[80] = "";
static char g_want_name[96] = "";
static char g_image_url[1024] = "";
static int g_night = 0;
static int g_view_tries = 0;
static int g_dead[64];
static int g_ndead = 0;
static int g_gone[64];
static int g_ngone = 0;
static int g_dead_logged = 0;

static float g_zoom = 1;
static float g_panx = 0, g_pany = 0;
static bool g_drag = false;
static float g_dragx = 0, g_dragy = 0;

static void *seq_ptr(unsigned seq) { return (void *)(uintptr_t)seq; }
static unsigned seq_of(void *user) { return (unsigned)(uintptr_t)user; }

static const char *err_text(FsChartError e) {
  switch (e) {
    case FsChartError_None: return "";
    case FsChartError_NotFound: return "No LIDO charts for that airport.";
    case FsChartError_UnknownProvider: return "LIDO is not available in this simulator.";
    case FsChartError_NetworkError: return "Chart request failed. Try again.";
    case FsChartError_InternalError: return "The simulator could not return that chart.";
    default: return "Chart request failed.";
  }
}

static void set_status(const char *s) { std::snprintf(g_status, sizeof g_status, "%s", s ? s : ""); }

static bool sane_count(int n, int cap) { return n >= 0 && n <= cap; }

static NVGcontext *g_tablet = nullptr;   // the tablet's own context: answers of the simulator arrive outside its draw call, when another display was drawn last
static NVGcontext *vg() { return g_tablet; }

static FsContext gauge_ctx() {
  NVGcontext *v = vg();
  if (!v) return 0;
  NVGparams *p = nvgInternalParams(v);
  return p ? (FsContext)p->userPtr : 0;
}

static bool gone_image(int id) {
  for (int i = 0; i < g_ngone; i++) if (g_gone[i] == id) return true;
  return false;
}

static void remember_gone(int id) {
  if (id <= 0 || gone_image(id)) return;
  if (g_ngone < (int)(sizeof g_gone / sizeof g_gone[0])) g_gone[g_ngone++] = id;
  else {
    for (int i = 1; i < g_ngone; i++) g_gone[i - 1] = g_gone[i];
    g_gone[g_ngone - 1] = id;
  }
}

static void forget_gone(int id) {
  for (int i = 0; i < g_ngone;) {
    if (g_gone[i] == id) g_gone[i] = g_gone[--g_ngone];
    else i++;
  }
}

static void undead_image(int id) {
  for (int i = 0; i < g_ndead;) {
    if (g_dead[i] == id) g_dead[i] = g_dead[--g_ndead];
    else i++;
  }
}

static void retire_image(int id) {
  // Delete only at the start of the next Charts redraw. The EFB draw cache can
  // replay the previous frame, and NanoVG still needs the texture until then.
  if (id <= 0 || id == g_img || gone_image(id)) return;
  for (int i = 0; i < g_ndead; i++) if (g_dead[i] == id) return;
  if (g_ndead < (int)(sizeof g_dead / sizeof g_dead[0])) g_dead[g_ndead++] = id;
  else if (!g_dead_logged) {
    g_dead_logged = 1;
    dh8::log("efb charts: guard retired-image list full, keeping extra image ids");
  }
}

static bool image_size_ok(int w, int h) {
  return w >= 1 && h >= 1 && w <= CAP_IMG && h <= CAP_IMG;
}

static bool query_image_size(int id, int *iw, int *ih) {
  if (iw) *iw = 0;
  if (ih) *ih = 0;
  if (id <= 0 || gone_image(id)) return false;
  NVGcontext *v = vg();
  if (!v) return false;
  int w = 0, h = 0;
  nvgImageSize(v, id, &w, &h);
  if (iw) *iw = w;
  if (ih) *ih = h;
  return image_size_ok(w, h);
}

static bool image_live(int id, int *iw, int *ih) {
  // Draw only when this tablet frame can measure the image. A full chart can
  // measure in the reply and then return 0 or garbage here. Drawing that id
  // leaves the Day pane blank and can crash the gauge.
  return query_image_size(id, iw, ih);
}

static void safe_delete_image(int id) {
  NVGcontext *v = vg();
  if (!v || id <= 0 || gone_image(id)) return;
  int w = 0, h = 0;
  if (!query_image_size(id, &w, &h)) {
    remember_gone(id);
    dh8::log("efb charts: guard skip delete id=%d size=%dx%d", id, w, h);
    return;
  }
  nvgDeleteImage(v, id);
  remember_gone(id);
}

static void flush_images() {
  if (!vg()) return;
  for (int i = 0; i < g_ndead; i++) {
    const int id = g_dead[i];
    if (id > 0 && id != g_img) safe_delete_image(id);
  }
  g_ndead = 0;
}

static void drop_image();

static void charts_fail(const char *msg) {
  dh8::log("efb charts: guard %s", msg ? msg : "chart failure");
  drop_image();
  if (g_st == ST_IMAGE || g_st == ST_VIEW) g_st = g_pages ? ST_VIEW : (g_index ? ST_LIST : ST_IDLE);
  set_status(msg && msg[0] ? msg : "Charts could not show that chart.");
}

static void drop_image() {
  if (g_img > 0) {
    const int id = g_img;
    g_img = -1;
    g_img_w = 0;
    g_img_h = 0;
    g_img_draw_logged = 0;
    retire_image(id);
  }
  g_img = -1;
  g_img_w = 0;
  g_img_h = 0;
  g_img_draw_logged = 0;
}

static void free_pages_ptr(FsChartPages *pages) {
  if (pages && pages != g_pages) fsChartsFreeChartPages(pages);
}

static void free_index_ptr(FsChartIndex *index) {
  if (index && index != g_index) fsChartsFreeChartIndex(index);
}

static void drop_pages() {
  drop_image();
  if (g_pages) { fsChartsFreeChartPages(g_pages); g_pages = nullptr; }
  g_page = 0;
  g_url = 0;
  g_chart_name[0] = 0;
}

static void drop_index() {
  drop_pages();
  if (g_index) { fsChartsFreeChartIndex(g_index); g_index = nullptr; }
  g_cat = -1;
  g_scroll = 0;
  g_sb_drag = 0;
  g_ldrag = false;
  g_lpress = -1;
  g_loaded[0] = 0;
}

static void cancel_chart_load() {
  g_pages_seq = ++g_seq;
  g_image_seq = ++g_seq;
  g_want_pages = false;
  g_want_image = false;
  drop_pages();
}

static void reset_view() { g_zoom = 1; g_panx = g_pany = 0; g_drag = false; }
static void request_image();

static int has_word(const char *s, const char *w) {
  if (!s || !w || !w[0]) return 0;
  for (const char *p = s; *p; p++) {
    const char *a = p, *b = w;
    while (*a && *b) {
      char ca = *a, cb = *b;
      if (ca >= 'A' && ca <= 'Z') ca = (char)(ca + 32);
      if (cb >= 'A' && cb <= 'Z') cb = (char)(cb + 32);
      if (ca != cb) break;
      a++;
      b++;
    }
    if (!*b) return 1;
  }
  return 0;
}

static int url_kind(const FsChartPageUrl &u) {
  const char *n = u.name ? u.name : "";
  const char *r = u.url ? u.url : "";
  if (has_word(n, "night") || has_word(n, "dark") || has_word(r, "night") || has_word(r, "dark")) return 1;
  if (has_word(n, "day") || has_word(n, "light") || has_word(r, "day") || has_word(r, "light")) return 0;
  return -1;
}

static int page_url_count(const FsChartPage &pg) {
  if (!pg.urls || !sane_count(pg.numUrls, CAP_URLS)) return 0;
  return pg.numUrls;
}

static const FsChartPage *current_page() {
  if (!g_pages || !g_pages->pages || !sane_count(g_pages->numPages, CAP_PAGES)) return nullptr;
  if (g_page < 0 || g_page >= g_pages->numPages) return nullptr;
  return &g_pages->pages[g_page];
}

static int page_has_mode(const FsChartPage &pg, int night) {
  const int n = page_url_count(pg);
  for (int i = 0; i < n; i++) {
    if (pg.urls[i].url && url_kind(pg.urls[i]) == night) return 1;
  }
  return 0;
}

static int url_in_mode(const FsChartPage &pg, int i) {
  const int n = page_url_count(pg);
  if (i < 0 || i >= n || !pg.urls[i].url || !pg.urls[i].url[0]) return 0;
  if (!page_has_mode(pg, g_night)) return 1;
  const int k = url_kind(pg.urls[i]);
  return k < 0 || k == g_night;
}

static int mode_view_count() {
  const FsChartPage *pg = current_page();
  if (!pg) return 0;
  int n = 0;
  const int urls = page_url_count(*pg);
  for (int i = 0; i < urls; i++) if (url_in_mode(*pg, i)) n++;
  return n;
}

static int first_mode_url() {
  const FsChartPage *pg = current_page();
  if (!pg) return -1;
  const int urls = page_url_count(*pg);
  for (int i = 0; i < urls; i++) if (url_in_mode(*pg, i)) return i;
  return -1;
}

static int next_mode_url(int cur) {
  const FsChartPage *pg = current_page();
  if (!pg) return -1;
  const int urls = page_url_count(*pg);
  if (urls <= 0) return -1;
  for (int step = 1; step <= urls; step++) {
    const int i = (cur + step) % urls;
    if (url_in_mode(*pg, i)) return i;
  }
  return -1;
}

static void log_page_urls() {
  const FsChartPage *pg = current_page();
  if (!pg) return;
  const int urls = page_url_count(*pg);
  const int areas = pg->areas && sane_count(pg->numAreas, CAP_AREAS) ? pg->numAreas : 0;
  dh8::log("efb charts: pages=%d page=%d urls=%d size=%ux%u areas=%d mode=%s", g_pages->numPages, g_page, urls,
           pg->width, pg->height, areas, g_night ? "night" : "day");
  if (pg->areas) {
    for (int i = 0; i < areas && i < 6; i++) {
      const FsChartRectangle &r = pg->areas[i].chartRectangle;
      dh8::log("efb charts: area %d %.24s geo=%d ul=%.1f,%.1f lr=%.1f,%.1f ori=%.1f", i,
               pg->areas[i].layer ? pg->areas[i].layer : "-", pg->areas[i].geoReferenced ? 1 : 0,
               r.upperLeft[0], r.upperLeft[1], r.lowerRight[0], r.lowerRight[1], r.orientation);
    }
  }
  if (!pg->urls) return;
  for (int i = 0; i < urls && i < 8; i++) {
    const char *nm = pg->urls[i].name ? pg->urls[i].name : "-";
    dh8::log("efb charts: url %d name %.40s kind=%d", i, nm, url_kind(pg->urls[i]));
  }
}

static void select_mode_view() {
  g_night = SET.charts_night ? 1 : 0;
  g_view_tries = 0;
  g_image_retry = 0;
  const int u = first_mode_url();
  g_url = u >= 0 ? u : 0;
}

static int advance_failed_view() {
  const int n = mode_view_count();
  if (n <= 1 || g_view_tries + 1 >= n) return 0;
  const int next = next_mode_url(g_url);
  if (next < 0 || next == g_url) return 0;
  g_view_tries++;
  g_url = next;
  request_image();
  return 1;
}

static void norm_apt(char *s) {
  int n = 0;
  for (const char *p = s; *p && n < 7; p++) {
    unsigned char c = (unsigned char)*p;
    if (c == ' ' || c == '\t') continue;
    s[n++] = (char)std::toupper(c);
  }
  s[n] = 0;
}

static void fill_region(FsIcao &icao, const char *id) {
  icao.region[0] = 0;
  if (dh8::avx::navdb::xplm_ready()) {
    const int ref = dh8::avx::navdb::find(nullptr, id, nullptr, nullptr, nullptr, dh8::avx::navdb::T_AIRPORT);
    const dh8::avx::navdb::Rec *r = dh8::avx::navdb::rec(ref);
    if (r && r->region[0]) {
      std::snprintf(icao.region, sizeof icao.region, "%s", r->region);
      return;
    }
  }
  if (id[0] && id[1]) {
    icao.region[0] = id[0];
    icao.region[1] = id[1];
    icao.region[2] = 0;
  }
}

static FsIcao airport_icao(const char *id) {
  FsIcao icao{};
  icao.type = 'A';
  fill_region(icao, id);
  // airport is the related airport ident, and only when the facility is not itself an airport.
  icao.airport[0] = 0;
  std::snprintf(icao.ident, sizeof icao.ident, "%s", id);
  return icao;
}

static void on_index(FsChartError error, FsChartIndex *index, void *user);
static void on_pages(FsChartError error, FsChartPages *pages, void *user);
static void on_image(FsChartError error, int pageImageId, void *user);
static void pump_index();
static void pump_pages();
static void pump_image();
static void request_image();

static void pump_image() {
  if (!g_want_image || g_image_busy) return;
  if (!g_image_url[0]) { g_want_image = false; return; }
  FsContext ctx = gauge_ctx();
  if (!ctx) {
    g_want_image = false;
    g_st = ST_LIST;
    set_status("The tablet display is not ready.");
    return;
  }
  g_want_image = false;
  g_image_busy = true;
  g_st = ST_IMAGE;
  set_status("Loading chart...");
  dh8::log("efb charts: image request seq=%u page=%d url=%d mode=%s", g_image_seq, g_page, g_url, g_night ? "night" : "day");
  if (!fsChartsGetPageImage(ctx, g_image_url, on_image, seq_ptr(g_image_seq))) {
    g_image_busy = false;
    g_st = g_pages ? ST_VIEW : ST_LIST;
    set_status("The simulator did not accept the chart image request.");
  }
}

static void request_image() {
  drop_image();
  reset_view();
  g_image_retry = 0;
  g_image_seq = ++g_seq;
  g_want_image = false;
  g_image_url[0] = 0;
  const FsChartPage *page = current_page();
  if (!page) {
    g_st = ST_LIST; set_status("That chart has no pages."); return;
  }
  const FsChartPage &pg = *page;
  if (!url_in_mode(pg, g_url)) {
    const int u = first_mode_url();
    if (u < 0) { g_st = ST_LIST; set_status("That chart page has no image."); return; }
    g_url = u;
  }
  const int urls = page_url_count(pg);
  if (!pg.urls || urls <= 0 || g_url < 0 || g_url >= urls || !pg.urls[g_url].url) {
    g_st = ST_LIST; set_status("That chart page has no image."); return;
  }
  std::snprintf(g_image_url, sizeof g_image_url, "%s", pg.urls[g_url].url);
  g_want_image = true;
  g_st = ST_IMAGE;
  set_status("Loading chart...");
  pump_image();
}

static void retry_image() {
  const FsChartPage *page = current_page();
  if (!page || g_image_retry >= 3) {
    charts_fail("The chart image could not be drawn.");
    return;
  }
  const int urls = page_url_count(*page);
  if (!page->urls || g_url < 0 || g_url >= urls || !page->urls[g_url].url || !page->urls[g_url].url[0]) {
    charts_fail("That chart page has no image.");
    return;
  }
  g_image_retry++;
  dh8::log("efb charts: retry image %d url=%d mode=%s", g_image_retry, g_url, g_night ? "night" : "day");
  drop_image();
  g_image_seq = ++g_seq;
  std::snprintf(g_image_url, sizeof g_image_url, "%s", page->urls[g_url].url);
  g_want_image = true;
  g_st = ST_IMAGE;
  set_status("Loading chart...");
  pump_image();
}

static void recover_undrawable(int id, int qw, int qh) {
  if (!g_img_draw_logged) {
    g_img_draw_logged = 1;
    dh8::log("efb charts: draw size query failed id=%d query=%dx%d keep=%dx%d", id, qw, qh, g_img_w, g_img_h);
  }
  drop_image();
  retry_image();
}

static void pump_pages() {
  if (!g_want_pages || g_pages_busy) return;
  if (!g_want_guid[0]) { g_want_pages = false; return; }
  g_want_pages = false;
  std::snprintf(g_chart_name, sizeof g_chart_name, "%s", g_want_name);
  g_pages_busy = true;
  g_st = ST_PAGES;
  set_status("Loading chart pages...");
  dh8::log("efb charts: pages request seq=%u", g_pages_seq);
  if (!fsChartsGetPages(g_want_guid, on_pages, seq_ptr(g_pages_seq))) {
    g_pages_busy = false;
    g_st = g_index ? ST_LIST : ST_IDLE;
    set_status("The simulator did not accept the chart page request.");
  }
}

static void request_pages(const char *guid, const char *name) {
  if (!guid || !guid[0]) { set_status("That chart has no identifier."); return; }
  std::snprintf(g_want_guid, sizeof g_want_guid, "%s", guid);
  std::snprintf(g_want_name, sizeof g_want_name, "%s", name ? name : "");
  g_want_pages = true;
  g_pages_seq = ++g_seq;
  g_image_seq = ++g_seq;
  g_want_image = false;
  g_image_url[0] = 0;
  drop_pages();
  std::snprintf(g_chart_name, sizeof g_chart_name, "%s", g_want_name);
  g_st = ST_PAGES;
  set_status("Loading chart pages...");
  pump_pages();
}

static void pump_index() {
  if (!g_want_index || g_index_busy) return;
  if (!g_index_apt[0]) { g_want_index = false; return; }
  g_want_index = false;
  g_index_busy = true;
  g_st = ST_INDEX;
  char b[80];
  std::snprintf(b, sizeof b, "Loading LIDO charts for %s...", g_index_apt);
  set_status(b);
  const FsIcao icao = airport_icao(g_index_apt);
  dh8::log("efb charts: index %s type %c region %s airport %s ident %s provider %s", g_index_apt, icao.type, icao.region,
           icao.airport[0] ? icao.airport : "-", icao.ident, kProvider);
  if (!fsChartsGetIndex(icao, kProvider, on_index, seq_ptr(g_index_seq))) {
    g_index_busy = false;
    g_st = ST_IDLE;
    set_status("The simulator did not accept the LIDO chart request.");
    dh8::log("efb charts: fsChartsGetIndex returned false for %s", g_index_apt);
  }
}

static void request_index() {
  norm_apt(g_apt);
  if (!g_apt[0]) { set_status("Enter an airport ICAO."); return; }
  std::snprintf(g_index_apt, sizeof g_index_apt, "%s", g_apt);
  g_want_index = true;
  g_index_seq = ++g_seq;
  g_pages_seq = ++g_seq;
  g_image_seq = ++g_seq;
  g_want_pages = false;
  g_want_image = false;
  g_want_guid[0] = 0;
  g_image_url[0] = 0;
  drop_index();
  g_full = false;
  g_st = ST_INDEX;
  pump_index();
}

static void on_index(FsChartError error, FsChartIndex *index, void *user) {
  const unsigned seq = seq_of(user);
  g_index_busy = false;
  if (seq != g_index_seq) {
    free_index_ptr(index);
    dh8::log("efb charts: stale index callback seq=%u", seq);
    pump_index();
    return;
  }
  if (error != FsChartError_None || !index) {
    free_index_ptr(index);
    g_st = ST_IDLE;
    set_status(error != FsChartError_None ? err_text(error) : "No LIDO charts for that airport.");
    dh8::log("efb charts: index failed err=%d index=%d", (int)error, index ? 1 : 0);
    pump_index();
    return;
  }
  if (!sane_count(index->numChartCategories, CAP_CATS) || (index->numChartCategories > 0 && !index->chartCategories)) {
    free_index_ptr(index);
    g_st = ST_IDLE;
    set_status("The simulator returned an unreadable chart list.");
    dh8::log("efb charts: guard bad index cats=%d catptr=%d", index->numChartCategories, index->chartCategories ? 1 : 0);
    pump_index();
    return;
  }
  for (int i = 0; i < index->numChartCategories; i++) {
    const FsChartIndexCategory &c = index->chartCategories[i];
    if (!sane_count(c.numCharts, CAP_CHARTS) || (c.numCharts > 0 && !c.charts)) {
      free_index_ptr(index);
      g_st = ST_IDLE;
      set_status("The simulator returned an unreadable chart list.");
      dh8::log("efb charts: guard bad category %d charts=%d ptr=%d", i, c.numCharts, c.charts ? 1 : 0);
      pump_index();
      return;
    }
  }
  if (g_index && g_index != index) { fsChartsFreeChartIndex(g_index); g_index = nullptr; }
  g_index = index;
  std::snprintf(g_loaded, sizeof g_loaded, "%s", g_index_apt);
  g_st = ST_LIST;
  int n = 0;
  for (int i = 0; i < index->numChartCategories; i++) n += index->chartCategories[i].numCharts;
  if (n <= 0) set_status("No LIDO charts for that airport.");
  else {
    char b[80];
    std::snprintf(b, sizeof b, "%s  %d LIDO charts", g_loaded, n);
    set_status(b);
  }
  dh8::log("efb charts: index %s reply type %c region %s airport %s ident %s cats=%d charts=%d catptr=%d", g_loaded,
           index->airportIcao.type, index->airportIcao.region, index->airportIcao.airport[0] ? index->airportIcao.airport : "-",
           index->airportIcao.ident, index->numChartCategories, n, index->chartCategories ? 1 : 0);
  for (int i = 0; i < index->numChartCategories; i++) {
    const char *nm = index->chartCategories[i].name ? index->chartCategories[i].name : "-";
    dh8::log("efb charts: %s cat %d %.40s charts=%d", g_loaded, i, nm, index->chartCategories[i].numCharts);
  }
  pump_index();
}

static void on_pages(FsChartError error, FsChartPages *pages, void *user) {
  const unsigned seq = seq_of(user);
  g_pages_busy = false;
  if (seq != g_pages_seq) {
    free_pages_ptr(pages);
    dh8::log("efb charts: stale pages callback seq=%u", seq);
    pump_pages();
    return;
  }
  if (error != FsChartError_None || !pages) {
    free_pages_ptr(pages);
    g_st = g_index ? ST_LIST : ST_IDLE;
    set_status(error != FsChartError_None ? err_text(error) : "That chart has no pages.");
    pump_pages();
    return;
  }
  if (!sane_count(pages->numPages, CAP_PAGES) || (pages->numPages > 0 && !pages->pages)) {
    free_pages_ptr(pages);
    g_st = g_index ? ST_LIST : ST_IDLE;
    set_status("The simulator returned unreadable chart pages.");
    dh8::log("efb charts: guard bad pages n=%d ptr=%d", pages->numPages, pages->pages ? 1 : 0);
    pump_pages();
    return;
  }
  for (int i = 0; i < pages->numPages; i++) {
    const FsChartPage &pg = pages->pages[i];
    if (!sane_count(pg.numUrls, CAP_URLS) || (pg.numUrls > 0 && !pg.urls) ||
        !sane_count(pg.numAreas, CAP_AREAS) || (pg.numAreas > 0 && !pg.areas)) {
      free_pages_ptr(pages);
      g_st = g_index ? ST_LIST : ST_IDLE;
      set_status("The simulator returned unreadable chart pages.");
      dh8::log("efb charts: guard bad page %d urls=%d areas=%d", i, pg.numUrls, pg.numAreas);
      pump_pages();
      return;
    }
  }
  if (g_pages && g_pages != pages) { fsChartsFreeChartPages(g_pages); g_pages = nullptr; }
  g_pages = pages;
  g_page = 0;
  if (pages->numPages <= 0 || !pages->pages) {
    drop_pages();
    g_st = ST_LIST;
    set_status("That chart has no pages.");
    pump_pages();
    return;
  }
  select_mode_view();
  log_page_urls();
  request_image();
  pump_pages();
}

static void on_image(FsChartError error, int pageImageId, void *user) {
  const unsigned seq = seq_of(user);
  if (seq <= g_context_seq) return;   // asked for by a context that is gone: its picture went with it
  g_image_busy = false;
  if (seq != g_image_seq) {
    if (pageImageId > 0 && pageImageId != g_img && !gone_image(pageImageId)) retire_image(pageImageId);
    dh8::log("efb charts: stale image callback seq=%u", seq);
    pump_image();
    return;
  }
  if (error != FsChartError_None || pageImageId <= 0) {
    if (pageImageId > 0 && !gone_image(pageImageId)) retire_image(pageImageId);
    dh8::log("efb charts: image failed err=%d id=%d url=%d", (int)error, pageImageId, g_url);
    if (advance_failed_view()) { pump_image(); return; }
    g_st = g_pages ? ST_VIEW : ST_LIST;
    set_status(error != FsChartError_None ? err_text(error) : "The chart image did not load.");
    pump_image();
    return;
  }
  drop_image();
  forget_gone(pageImageId);
  undead_image(pageImageId);
  g_img = pageImageId;
  g_img_draw_logged = 0;
  int iw = 0, ih = 0;
  const bool measured = query_image_size(g_img, &iw, &ih);
  if (measured) { g_img_w = iw; g_img_h = ih; }
  dh8::log("efb charts: image ready id=%d size=%dx%d url=%d live=%d", g_img, iw, ih, g_url, measured ? 1 : 0);
  if (!measured) {
    retire_image(g_img);
    g_img = -1;
    g_img_w = 0;
    g_img_h = 0;
    g_img_draw_logged = 0;
    if (advance_failed_view()) { pump_image(); return; }
    charts_fail("The chart image did not load.");
    pump_image();
    return;
  }
  g_st = ST_VIEW;
  set_status(g_chart_name[0] ? g_chart_name : "Chart");
  pump_image();
}

static void local_of(float sx, float sy, float &lx, float &ly) {
  float ox, oy, s;
  ui::view_get(ox, oy, s);
  if (s <= 0) s = 1;
  lx = (sx - ox) / s;
  ly = (sy - oy) / s;
}

static bool in_rect(float x, float y, float rx, float ry, float rw, float rh) {
  return x >= rx && x < rx + rw && y >= ry && y < ry + rh;
}

static void chart_src_rect(int iw, int ih, float &tx, float &ty, float &tw, float &th) {
  tx = 0;
  ty = 0;
  tw = (float)iw;
  th = (float)ih;
  const FsChartPage *pg = current_page();
  if (!pg || !pg->areas || !sane_count(pg->numAreas, CAP_AREAS) || pg->numAreas <= 0 || iw < 1 || ih < 1) return;
  const float sx = pg->width > 0 ? (float)iw / (float)pg->width : 1.f;
  const float sy = pg->height > 0 ? (float)ih / (float)pg->height : 1.f;
  float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
  int n = 0;
  for (int i = 0; i < pg->numAreas; i++) {
    const FsChartRectangle &r = pg->areas[i].chartRectangle;
    float ax0 = (float)r.upperLeft[0] * sx, ay0 = (float)r.upperLeft[1] * sy;
    float ax1 = (float)r.lowerRight[0] * sx, ay1 = (float)r.lowerRight[1] * sy;
    if (ax1 < ax0) { const float t = ax0; ax0 = ax1; ax1 = t; }
    if (ay1 < ay0) { const float t = ay0; ay0 = ay1; ay1 = t; }
    if (ax1 - ax0 < 8 || ay1 - ay0 < 8) continue;
    if (ax0 < x0) x0 = ax0;
    if (ay0 < y0) y0 = ay0;
    if (ax1 > x1) x1 = ax1;
    if (ay1 > y1) y1 = ay1;
    n++;
  }
  if (n <= 0) return;
  if (x0 < 0) x0 = 0;
  if (y0 < 0) y0 = 0;
  if (x1 > (float)iw) x1 = (float)iw;
  if (y1 > (float)ih) y1 = (float)ih;
  const float cw = x1 - x0, ch = y1 - y0;
  if (cw < 32 || ch < 32) return;
  if (cw * ch < 0.35f * (float)iw * (float)ih) return;
  if (x0 < 4 && y0 < 4 && x1 > (float)iw - 4 && y1 > (float)ih - 4) return;
  tx = x0;
  tw = cw;
  th = ch;
  ty = (float)ih - y0 - ch;   // blit source y is up from the bottom
}

static void draw_chart_image(float x, float y, float w, float h) {
  NVGcontext *v = vg();
  if (!v || g_img <= 0) return;
  int iw = 0, ih = 0;
  if (!image_live(g_img, &iw, &ih)) {
    recover_undrawable(g_img, iw, ih);
    return;
  }
  g_image_retry = 0;
  if (!(w > 1.f) || !(h > 1.f) || !std::isfinite(w) || !std::isfinite(h) || !std::isfinite(g_zoom) || g_zoom <= 0.f) {
    charts_fail("The chart view could not be drawn.");
    return;
  }
  float tx, ty, tw, th;
  chart_src_rect(iw, ih, tx, ty, tw, th);
  if (!(tw > 1.f) || !(th > 1.f) || !std::isfinite(tw) || !std::isfinite(th)) {
    charts_fail("The chart view could not be drawn.");
    return;
  }
  const float fit = (w / tw < h / th) ? w / tw : h / th;
  const float dw = tw * fit * g_zoom;
  const float dh = th * fit * g_zoom;
  if (!(dw > 1.f) || !(dh > 1.f) || !std::isfinite(dw) || !std::isfinite(dh)) {
    charts_fail("The chart view could not be drawn.");
    return;
  }
  const float ix = x + (w - dw) * 0.5f + g_panx;
  const float iy = y + (h - dh) * 0.5f + g_pany;
  float ox, oy, s;
  ui::view_get(ox, oy, s);
  if (!(s > 0.f) || !std::isfinite(s) || !std::isfinite(ox) || !std::isfinite(oy)) {
    charts_fail("The chart view could not be drawn.");
    return;
  }
  const float X = ox + ix * s, Y = oy + iy * s, W = dw * s, H = dh * s;
  const float CX = ox + x * s, CY = oy + y * s, CW = w * s, CH = h * s;
  const float rx = X, ry = SH - Y - H;
  const float kx = W / tw, ky = H / th;
  const float tyTop = (float)ih - ty - th;
  if (!std::isfinite(X) || !std::isfinite(Y) || !std::isfinite(W) || !std::isfinite(H) || !(W > 0.f) || !(H > 0.f) ||
      !std::isfinite(kx) || !std::isfinite(ky)) {
    charts_fail("The chart view could not be drawn.");
    return;
  }
  // Same texture path as the rest of the tablet: row 0 at the top of the pane.
  nvgSave(v);
  nvgIntersectScissor(v, CX, SH - CY - CH, CW, CH);
  nvgTranslate(v, rx, ry + H);
  nvgScale(v, 1, -1);
  nvgBeginPath(v);
  nvgRect(v, 0, 0, W, H);
  nvgFillPaint(v, nvgImagePattern(v, -tx * kx, -tyTop * ky, (float)iw * kx, (float)ih * ky, 0, g_img, 1));
  nvgFill(v);
  nvgRestore(v);
}

static int index_cat_count() {
  if (!g_index || !g_index->chartCategories || !sane_count(g_index->numChartCategories, CAP_CATS)) return 0;
  return g_index->numChartCategories;
}

static int chart_count() {
  const int cats = index_cat_count();
  int n = 0;
  for (int i = 0; i < cats; i++) {
    if (g_cat >= 0 && i != g_cat) continue;
    const FsChartIndexCategory &c = g_index->chartCategories[i];
    if (!c.charts || !sane_count(c.numCharts, CAP_CHARTS)) continue;
    n += c.numCharts;
  }
  return n;
}

static const FsChartMetadata *chart_at(int want, const char **cat_name) {
  const int cats = index_cat_count();
  if (want < 0) return nullptr;
  int n = 0;
  for (int i = 0; i < cats; i++) {
    if (g_cat >= 0 && i != g_cat) continue;
    const FsChartIndexCategory &c = g_index->chartCategories[i];
    if (!c.charts || !sane_count(c.numCharts, CAP_CHARTS)) continue;
    if (want < n + c.numCharts) {
      if (cat_name) *cat_name = c.name;
      return &c.charts[want - n];
    }
    n += c.numCharts;
  }
  return nullptr;
}

static const char *route_airport(bool dest) {
  if (plan_sim()) {
    if (!route_have()) return "";
    const dh8::avx::fms::PlanRoute &r = route_plan();
    return dest ? r.dest : r.orig;
  }
  if (!OFP_ok) return "";
  return dest ? OFP.dest : OFP.orig;
}

static void search_route_airport(bool dest) {
  const char *apt = route_airport(dest);
  if (!apt || !apt[0]) {
    set_status(dest ? "No destination in the loaded route." : "No origin in the loaded route.");
    return;
  }
  std::snprintf(g_apt, sizeof g_apt, "%s", apt);
  norm_apt(g_apt);
  request_index();
}

static void maybe_default_airport() {
  if (g_apt[0] || !OFP_ok) return;
  const char *pick = OFP.orig[0] ? OFP.orig : OFP.dest;
  if (!pick || !pick[0]) return;
  std::snprintf(g_apt, sizeof g_apt, "%s", pick);
  norm_apt(g_apt);
}

#endif  // !DH8_MSFS2020

}  // namespace

bool charts_available() {
#ifdef DH8_MSFS2020
  return false;
#else
  return true;
#endif
}

void charts_context(NVGcontext *vg) {
#ifndef DH8_MSFS2020
  if (vg == g_tablet) return;
  g_tablet = vg;
  g_img = -1; g_img_w = g_img_h = 0; g_ndead = g_ngone = 0;   // pictures live in the context they were made in
  g_context_seq = g_image_seq = ++g_seq;
  g_image_busy = g_want_image = false;
  if (vg && g_pages && (g_st == ST_VIEW || g_st == ST_IMAGE)) request_image();
#else
  (void)vg;
#endif
}

void draw_charts() {
#ifdef DH8_MSFS2020
  return;
#else
  using namespace ui;
  const Pal &p = P();

  flush_images();
  if (g_img > 0) {
    int iw = 0, ih = 0;
    if (!image_live(g_img, &iw, &ih)) recover_undrawable(g_img, iw, ih);
    else { g_img_w = iw; g_img_h = ih; g_image_retry = 0; }
  }
  if (g_index && index_cat_count() <= 0 && g_index->numChartCategories != 0) {
    drop_index();
    g_st = ST_IDLE;
    set_status("The simulator returned an unreadable chart list.");
  }
  g_night = SET.charts_night ? 1 : 0;

  if (!g_apt[0]) {
    maybe_default_airport();
    if (g_apt[0] && !g_loaded[0] && g_st == ST_IDLE) request_index();
  }

  if (g_edit && !keyboard_active()) {
    g_edit = false;
    if (g_apt[0]) request_index();
  }

  // toolbar
  text(40, 108, "Airport", 24, p.sub);
  rrect(160, 78, 220, 52, 8, p.card);
  rframe(160, 78, 220, 52, 8, p.line, 2);
  text(176, 114, g_apt[0] ? g_apt : "ICAO", 28, g_apt[0] ? p.text : p.sub, L, true);
  if (hit(160, 78, 220, 52, "charts:apt")) { keyboard_open(g_apt, (int)sizeof g_apt, "Airport ICAO"); g_edit = true; }
  const bool charts_busy = g_st == ST_INDEX || g_st == ST_PAGES || g_st == ST_IMAGE;
  if (button(396, 78, 140, 52, "Search", B_ACCENT, !charts_busy, 24)) request_index();
  if (button(552, 78, 168, 52, "Origin", B_NORMAL, !charts_busy, 22)) search_route_airport(false);
  if (button(732, 78, 196, 52, "Destination", B_NORMAL, !charts_busy, 22)) search_route_airport(true);
  if (button(1176, 78, 100, 52, "Day", g_night ? B_NORMAL : B_ON, true, 22)) {
    if (g_night) {
      SET.charts_night = 0;
      g_night = 0;
      save_settings();
      if (g_pages) { select_mode_view(); request_image(); }
    }
  }
  if (button(1284, 78, 110, 52, "Night", g_night ? B_ON : B_NORMAL, true, 22)) {
    if (!g_night) {
      SET.charts_night = 1;
      g_night = 1;
      save_settings();
      if (g_pages) { select_mode_view(); request_image(); }
    }
  }
  if (button(1056, 78, 108, 52, g_full ? "List" : "Full", g_full ? B_ON : B_NORMAL, g_full || g_img > 0, 22)) g_full = !g_full;

  const float lx = 40, ly = 144, lw = 500, lh = 836;
  const float vx = g_full ? 24.f : 560.f, vy = 144.f;
  const float vw = g_full ? 1488.f : 936.f, vh = 836.f;
  if (!g_full) card(lx, ly, lw, lh);
  card(vx, vy, vw, vh);

  if (!g_full) {
  // category chips: wrap so every category the simulator returned stays reachable
  float cx = lx + 16, cy = ly + 16;
  if (button(cx, cy, 88, 40, "All", g_cat < 0 ? B_ON : B_NORMAL, g_index != nullptr, 20)) { g_cat = -1; g_scroll = 0; }
  cx += 96;
  if (index_cat_count() > 0) {
    for (int i = 0; i < index_cat_count(); i++) {
      const char *nm = g_index->chartCategories[i].name ? g_index->chartCategories[i].name : "Charts";
      char lab[24];
      std::snprintf(lab, sizeof lab, "%.18s", nm);
      float bw = text_w(lab, 18) + 28;
      if (bw < 72) bw = 72;
      if (bw > lw - 32) bw = lw - 32;
      if (cx + bw > lx + lw - 16) { cx = lx + 16; cy += 48; }
      char tag[24];
      std::snprintf(tag, sizeof tag, "charts:cat%d", i);
      if (button_t(cx, cy, bw, 40, lab, tag, g_cat == i ? B_ON : B_NORMAL, true, 18)) { g_cat = i; g_scroll = 0; }
      cx += bw + 8;
    }
  }

  const float list_top = cy + 52;
  const float foot = 56;
  const float list_h = ly + lh - foot - list_top;
  const float step = 54;
  int rows = (int)(list_h / step);
  if (rows < 1) rows = 1;
  const int nch = chart_count();
  const int max_scroll = nch > rows ? nch - rows : 0;
  if (g_scroll > max_scroll) g_scroll = max_scroll;
  if (g_scroll < 0) g_scroll = 0;

  const int wh = wheel(lx, list_top, lw, list_h);
  if (wh) g_scroll -= wh;

  float mx, my;
  local_of(INP.held ? INP.hx : INP.tx, INP.held ? INP.hy : INP.ty, mx, my);
  const bool over_list = in_rect(mx, my, lx + 8, list_top, lw - 36, list_h);
  if (INP.tap && over_list) {
    g_ldrag = true;
    g_lmoved = false;
    g_ldy = my;
    g_ls0 = g_scroll;
    g_lpress = -1;
    for (int r = 0; r < rows; r++) {
      const float ry = list_top + 4 + r * step;
      if (in_rect(mx, my, lx + 16, ry, lw - 52, 48)) g_lpress = g_scroll + r;
    }
  }
  if (g_ldrag) {
    if (!INP.held) {
      if (!g_lmoved && g_lpress >= 0) {
        const FsChartMetadata *m = chart_at(g_lpress, nullptr);
        if (m) request_pages(m->guid, m->name);
      }
      g_ldrag = false;
      g_lpress = -1;
    } else if (std::fabs(my - g_ldy) > 8) {
      g_lmoved = true;
      g_scroll = g_ls0 - (int)std::lround((my - g_ldy) / step);
    }
  }

  if (g_sb_drag) {
    if (!INP.held) g_sb_drag = 0;
    else if (max_scroll > 0) {
      const float track = list_h - 8;
      const float thumb = fmaxf(48, track * rows / (float)nch);
      g_scroll = g_sb_s0 + (int)std::lround((my - g_sb_y0) * max_scroll / fmaxf(1, track - thumb));
    }
  }
  if (g_scroll > max_scroll) g_scroll = max_scroll;
  if (g_scroll < 0) g_scroll = 0;

  clip(lx + 8, list_top, lw - 36, list_h);
  for (int r = 0; r < rows; r++) {
    const int k = g_scroll + r;
    const FsChartMetadata *m = chart_at(k, nullptr);
    if (!m) break;
    const float ry = list_top + 4 + r * step;
    const char *nm = m->name ? m->name : (m->guid ? m->guid : "Chart");
    const bool on = g_ldrag && !g_lmoved && g_lpress == k;
    rrect(lx + 16, ry, lw - 52, 48, 6, on ? Col{p.line.r, p.line.g, p.line.b, 0.6f} : Col{0, 0, 0, 0});
    rframe(lx + 17, ry + 1, lw - 54, 46, 6, p.sub, 2);
    text(lx + 28, ry + 32, nm, 20, p.text, L);
  }
  unclip();
  if (nch <= 0 && g_status[0]) text(lx + lw / 2, list_top + 36, g_status, 20, p.sub, C);

  if (max_scroll > 0) {
    const float bx = lx + lw - 28, by = list_top + 4, bh = list_h - 8;
    const float thumb = fmaxf(48, bh * rows / (float)nch);
    const float ty = by + (bh - thumb) * (g_scroll / (float)max_scroll);
    rrect(bx, by, 16, bh, 8, Col{0.5f, 0.5f, 0.5f, 0.14f});
    rrect(bx + 2, ty, 12, thumb, 6, Col{0.5f, 0.5f, 0.5f, 0.70f});
    if (hit(bx - 6, by, 28, bh, "charts:scroll")) {
      if (my < ty) g_scroll = g_scroll > rows ? g_scroll - rows : 0;
      else if (my > ty + thumb) g_scroll = g_scroll + rows < max_scroll ? g_scroll + rows : max_scroll;
      else { g_sb_drag = 1; g_sb_y0 = my; g_sb_s0 = g_scroll; }
    }
  }

  if (button(lx + 16, ly + lh - 48, 88, 40, "Up", B_NORMAL, g_scroll > 0, 20)) g_scroll -= rows;
  if (button(lx + 112, ly + lh - 48, 100, 40, "Down", B_NORMAL, g_scroll < max_scroll, 20)) g_scroll += rows;
  if (nch > 0) {
    char b[32];
    const int last = g_scroll + rows < nch ? g_scroll + rows : nch;
    std::snprintf(b, sizeof b, "%d-%d / %d", g_scroll + 1, last, nch);
    text(lx + lw - 16, ly + lh - 20, b, 18, p.sub, R);
  }
  if (g_scroll > max_scroll) g_scroll = max_scroll;
  if (g_scroll < 0) g_scroll = 0;
  }

  // viewer
  const float ix = vx + (g_full ? 12.f : 16.f);
  const float iy = vy + (g_full ? 52.f : 64.f);
  const float iw = vw - (g_full ? 24.f : 32.f);
  const float ih = vh - (g_full ? 112.f : 128.f);
  rect(ix, iy, iw, ih, SET.dark ? rgb(0x1A1A1C) : rgb(0xF4F4F2));
  if (g_img > 0) draw_chart_image(ix, iy, iw, ih);
  else text(vx + vw / 2, vy + vh / 2, g_st == ST_INDEX || g_st == ST_PAGES || g_st == ST_IMAGE ? "Loading..." : (g_pages ? g_status : "Select a chart"), 28, p.sub, C);

  float mx, my;
  local_of(INP.held ? INP.hx : INP.tx, INP.held ? INP.hy : INP.ty, mx, my);
  const bool over = in_rect(mx, my, ix, iy, iw, ih);
  if (g_img > 0 && INP.held && ui::HELD_LAYER == ui::cur_layer() && (g_drag || over)) {
    if (!g_drag) { g_drag = true; g_dragx = mx; g_dragy = my; }
    else { g_panx += mx - g_dragx; g_pany += my - g_dragy; g_dragx = mx; g_dragy = my; }
  } else if (!INP.held) g_drag = false;

  const int zw = wheel(ix, iy, iw, ih);
  if (zw && g_img > 0) {
    g_zoom *= zw > 0 ? 1.15f : 1.f / 1.15f;
    if (g_zoom < 0.5f) g_zoom = 0.5f;
    if (g_zoom > 8.f) g_zoom = 8.f;
  }

  const int np = g_pages && sane_count(g_pages->numPages, CAP_PAGES) ? g_pages->numPages : 0;
  if (button(vx + 16, vy + 16, 120, 40, "Back", B_NORMAL, g_pages != nullptr || g_st == ST_PAGES || g_st == ST_IMAGE, 20)) {
    cancel_chart_load();
    g_full = false;
    g_st = g_index ? ST_LIST : ST_IDLE;
    set_status(g_loaded[0] ? g_loaded : "Enter an airport ICAO.");
  }
  if (button(vx + 148, vy + vh - 52, 70, 40, "-", B_NORMAL, g_img > 0, 24)) { g_zoom /= 1.2f; if (g_zoom < 0.5f) g_zoom = 0.5f; }
  if (button(vx + 226, vy + vh - 52, 70, 40, "+", B_NORMAL, g_img > 0, 24)) { g_zoom *= 1.2f; if (g_zoom > 8.f) g_zoom = 8.f; }
  if (button(vx + 304, vy + vh - 52, 90, 40, "Fit", B_NORMAL, g_img > 0, 20)) reset_view();
  if (button(vx + vw - 250, vy + vh - 52, 70, 40, "<", B_NORMAL, np > 0 && g_page > 0, 24)) { g_page--; select_mode_view(); request_image(); }
  if (button(vx + vw - 90, vy + vh - 52, 70, 40, ">", B_NORMAL, np > 0 && g_page + 1 < np, 24)) { g_page++; select_mode_view(); request_image(); }
  if (np > 0) {
    char b[32];
    std::snprintf(b, sizeof b, "%d / %d", g_page + 1, np);
    text(vx + vw - 160, vy + vh - 24, b, 20, p.text, C);
  }
  if (mode_view_count() > 1) {
    if (button(vx + 410, vy + vh - 52, 120, 40, "Next view", B_NORMAL, g_pages != nullptr, 18)) {
      const int next = next_mode_url(g_url);
      if (next >= 0) { g_view_tries = 0; g_url = next; request_image(); }
    }
  }
  if (g_chart_name[0]) {
    clip(vx + 150, vy + 16, vw - 170, 40);
    text(vx + 150, vy + 44, g_chart_name, 22, p.text, L, true);
    unclip();
  }
#endif
}

}  // namespace efb
}  // namespace dh8d
