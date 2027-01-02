#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <sys/stat.h>
#include "efb.h"
#include "../covers.h"
#include "../../sys/misc/work_file.h"

namespace dh8d {
namespace efb {
using namespace ui;

enum { kProvN = 8, kSecN = 24, kItemN = 64, kFileMax = 65536 };
enum Kind { K_ITEM, K_NOTE, K_REF };

struct Item { int kind; char a[96], b[72]; };
struct Sec { char name[48]; int n; Item it[kItemN]; };
struct Book {
  char provider[40], title[64], credit[48], source[180];
  int ns;
  Sec sec[kSecN];
};

static Book BUILTIN, LIVE[kProvN];
static int LIVE_N = 0;
static bool g_ready = false, g_scan = false;
static char g_liv[32] = "";
static int g_cur = 0, g_sec = 0;
static float g_scroll = 0;
static int g_focus = -1, g_focus_sec = -1;
static bool g_on_end = false;
static unsigned char g_on[kSecN][kItemN];
static char g_status[120] = "";

#include "efb_checklist_std.inc"

static void clip_str(char *d, int n, const char *s) {
  if (!s) { d[0] = 0; return; }
  int i = 0;
  while (s[i] && i < n - 1) { unsigned char c = (unsigned char)s[i]; d[i] = (c < 32 || c == ';' || c == '=') ? ' ' : (char)c; i++; }
  d[i] = 0;
  while (i > 0 && d[i - 1] == ' ') d[--i] = 0;
}

static const char *ws(const char *p) { while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++; return p; }

static const char *jstr(const char *p, std::string &o) {
  o.clear();
  for (; *p && *p != '"'; p++) {
    if (*p != '\\') { o += *p; continue; }
    if (!*++p) return nullptr;
    if (*p == 'u') {
      unsigned v = 0; if (std::strlen(p) < 5 || std::sscanf(p + 1, "%4x", &v) != 1) return nullptr;
      p += 4;
      if (v < 0x80) o += (char)v;
      else if (v < 0x800) { o += (char)(0xC0 | v >> 6); o += (char)(0x80 | (v & 63)); }
      else { o += (char)(0xE0 | v >> 12); o += (char)(0x80 | (v >> 6 & 63)); o += (char)(0x80 | (v & 63)); }
    } else o += *p == 'n' || *p == 't' ? ' ' : *p;
  }
  return *p ? p + 1 : nullptr;
}

static bool add_item(Book &b, int kind, const char *a, const char *c) {
  if (b.ns <= 0) return false;
  Sec &s = b.sec[b.ns - 1];
  if (s.n >= kItemN) return false;
  Item &it = s.it[s.n++];
  it.kind = kind;
  clip_str(it.a, sizeof it.a, a);
  clip_str(it.b, sizeof it.b, c);
  return it.a[0] != 0;
}

static bool add_sec(Book &b, const char *name) {
  if (b.ns >= kSecN) return false;
  Sec &s = b.sec[b.ns++];
  clip_str(s.name, sizeof s.name, name);
  s.n = 0;
  return s.name[0] != 0;
}

static void clear_book(Book &b) { std::memset(&b, 0, sizeof b); }

static bool parse_json(const char *t, int n, Book &b) {
  clear_book(b);
  const std::string j(t, n);
  const char *p = j.c_str();
  std::string key, val;
  auto take_str = [&](const char *q, std::string &o) -> const char * {
    q = ws(q); if (*q != '"') return nullptr; return jstr(q + 1, o);
  };
  p = ws(p); if (*p != '{') return false;
  // walk objects loosely: collect top-level strings, then sections
  const char *sec = std::strstr(j.c_str(), "\"sections\"");
  auto field = [&](const char *k, char *dst, int cap) {
    const char *f = j.c_str();
    std::string want = std::string("\"") + k + "\"";
    while ((f = std::strstr(f, want.c_str()))) {
      if (sec && f > sec) return;
      const char *q = ws(f + want.size());
      if (*q == ':') { std::string s; if (take_str(q + 1, s)) clip_str(dst, cap, s.c_str()); return; }
      f += want.size();
    }
  };
  field("provider", b.provider, sizeof b.provider);
  field("title", b.title, sizeof b.title);
  field("credit", b.credit, sizeof b.credit);
  field("source", b.source, sizeof b.source);
  if (!b.provider[0] || !sec) return false;
  p = std::strchr(sec, '['); if (!p) return false;
  p++;
  while (*p) {
    p = ws(p);
    if (*p == ']') break;
    if (*p == ',') { p++; continue; }
    if (*p != '{') return false;
    const char *end = p + 1; int depth = 1;
    bool in = false;
    for (; *end && depth; end++) {
      if (in) { if (*end == '\\' && end[1]) end++; else if (*end == '"') in = false; continue; }
      if (*end == '"') in = true;
      else if (*end == '{') depth++;
      else if (*end == '}') depth--;
    }
    if (depth) return false;
    std::string obj(p, end - p);
    std::string name;
    const char *nk = std::strstr(obj.c_str(), "\"name\"");
    if (nk) { const char *q = std::strchr(nk, ':'); if (q) take_str(q + 1, name); }
    if (!add_sec(b, name.c_str())) return false;
    const char *items = std::strstr(obj.c_str(), "\"items\"");
    if (items) {
      const char *q = std::strchr(items, '[');
      if (q) {
        q++;
        while (*q) {
          q = ws(q);
          if (*q == ']') break;
          if (*q == ',') { q++; continue; }
          if (*q != '{') return false;
          const char *ie = q + 1; int d = 1; bool inn = false;
          for (; *ie && d; ie++) {
            if (inn) { if (*ie == '\\' && ie[1]) ie++; else if (*ie == '"') inn = false; continue; }
            if (*ie == '"') inn = true; else if (*ie == '{') d++; else if (*ie == '}') d--;
          }
          std::string io(q, ie - q);
          std::string ch, rs, nt, rf;
          auto grab = [&](const char *k, std::string &o) {
            const char *f = std::strstr(io.c_str(), (std::string("\"") + k + "\"").c_str());
            if (!f) return; const char *c = std::strchr(f, ':'); if (c) take_str(c + 1, o);
          };
          grab("challenge", ch); grab("response", rs); grab("note", nt); grab("ref", rf);
          if (!nt.empty()) add_item(b, K_NOTE, nt.c_str(), "");
          else if (!rf.empty()) add_item(b, K_REF, rf.c_str(), "");
          else if (!ch.empty()) add_item(b, K_ITEM, ch.c_str(), rs.c_str());
          q = ie;
        }
      }
    }
    p = end;
  }
  if (!b.credit[0]) clip_str(b.credit, sizeof b.credit, b.provider);
  return b.ns > 0;
}

static bool csv_cell(const char *&p, std::string &o) {
  o.clear();
  p = ws(p);
  if (*p == '"') {
    p++;
    while (*p) {
      if (*p == '"') { if (p[1] == '"') { o += '"'; p += 2; } else { p++; break; } }
      else o += *p++;
    }
  } else {
    while (*p && *p != ',' && *p != '\n' && *p != '\r') o += *p++;
    while (!o.empty() && (o.back() == ' ' || o.back() == '\t')) o.pop_back();
  }
  p = ws(p);
  if (*p == ',') { p++; return true; }
  return *p == 0 || *p == '\n' || *p == '\r';
}

static bool parse_csv(const char *t, int n, Book &b) {
  clear_book(b);
  std::string line;
  for (int i = 0; i <= n; i++) {
    const char c = i < n ? t[i] : '\n';
    if (c != '\n') { if (c != '\r') line += c; continue; }
    const char *p = line.c_str();
    p = ws(p);
    if (*p && *p != '#') {
      std::string k, a, c2;
      csv_cell(p, k);
      csv_cell(p, a);
      csv_cell(p, c2);
      for (char &ch : k) if (ch >= 'A' && ch <= 'Z') ch = (char)(ch + 32);
      if (k == "provider") clip_str(b.provider, sizeof b.provider, a.c_str());
      else if (k == "title") clip_str(b.title, sizeof b.title, a.c_str());
      else if (k == "credit") clip_str(b.credit, sizeof b.credit, a.c_str());
      else if (k == "source") clip_str(b.source, sizeof b.source, a.c_str());
      else if (k == "section") { if (!add_sec(b, a.c_str())) return false; }
      else if (k == "item") add_item(b, K_ITEM, a.c_str(), c2.c_str());
      else if (k == "note") add_item(b, K_NOTE, a.c_str(), "");
      else if (k == "ref") add_item(b, K_REF, a.c_str(), "");
    }
    line.clear();
  }
  if (!b.credit[0] && b.provider[0]) clip_str(b.credit, sizeof b.credit, b.provider);
  return b.provider[0] && b.ns > 0;
}

static bool parse_any(const char *name, const char *t, int n, Book &b) {
  const char *dot = std::strrchr(name, '.');
  if (dot && (!std::strcmp(dot, ".csv") || !std::strcmp(dot, ".CSV"))) return parse_csv(t, n, b);
  if (n > 0 && (t[0] == '{' || (unsigned char)t[0] == 0xEF)) return parse_json(t, n, b);
  return parse_csv(t, n, b) || parse_json(t, n, b);
}

static bool read_work(const char *rel, std::string &out) {
  out.clear();
  FILE *f = dh8::misc::open_work_file(rel, "rb");
  if (!f) return false;
  char buf[4096]; size_t n;
  while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) {
    if (out.size() + n > (size_t)kFileMax) { std::fclose(f); out.clear(); return false; }
    out.append(buf, n);
  }
  std::fclose(f);
  return !out.empty();
}

static bool safe_name(const char *s) {
  if (!s || !s[0] || std::strlen(s) > 60) return false;
  if (std::strstr(s, "..") || std::strchr(s, '/') || std::strchr(s, '\\')) return false;
  for (const unsigned char *p = (const unsigned char *)s; *p; p++)
    if (!std::isalnum(*p) && *p != '.' && *p != '_' && *p != '-' && *p != ' ') return false;
  return true;
}

static void take_book(const Book &b) {
  for (int i = 0; i < LIVE_N; i++) if (!std::strcmp(LIVE[i].provider, b.provider)) { LIVE[i] = b; return; }
  if (!std::strcmp(BUILTIN.provider, b.provider)) { BUILTIN = b; return; }
  if (LIVE_N < kProvN - 1) LIVE[LIVE_N++] = b;
}

static void load_named(const char *name) {
  if (!safe_name(name)) return;
  char rel[96]; std::snprintf(rel, sizeof rel, "checklists/%s", name);
  std::string t;
  if (!read_work(rel, t)) return;
  static Book b;
  if (parse_any(name, t.c_str(), (int)t.size(), b)) take_book(b);
}

static void ensure_dir() {
#ifdef _MSFS_WASM
  mkdir("\\work\\checklists", 0777);
  mkdir("work/checklists", 0777);
#else
  const char *d = std::getenv("DH8_WORK_DIR");
  if (d && d[0]) { char p[512]; std::snprintf(p, sizeof p, "%s/checklists", d); mkdir(p, 0777); }
#endif
}

static void scan_files() {
  ensure_dir();
  parse_json(kStdJson, (int)std::strlen(kStdJson), BUILTIN);
  LIVE_N = 0;
  std::string idx;
  if (read_work("checklists/index.txt", idx)) {
    std::string line;
    for (size_t i = 0; i <= idx.size(); i++) {
      const char c = i < idx.size() ? idx[i] : '\n';
      if (c != '\n') { if (c != '\r') line += c; continue; }
      while (!line.empty() && (line.back() == ' ' || line.back() == '\t')) line.pop_back();
      size_t a = 0; while (a < line.size() && (line[a] == ' ' || line[a] == '\t')) a++;
      if (a < line.size() && line[a] != '#') load_named(line.c_str() + a);
      line.clear();
    }
  } else {
    static const char *const kTry[] = {"checklist.json", "checklist.csv"};
    for (const char *n : kTry) load_named(n);
    for (int i = 1; i <= 16; i++) {
      char n[16];
      std::snprintf(n, sizeof n, "%02d.json", i); load_named(n);
      std::snprintf(n, sizeof n, "%02d.csv", i); load_named(n);
    }
  }
  std::snprintf(g_status, sizeof g_status, "%d provider%s loaded", 1 + LIVE_N, LIVE_N ? "s" : "");
}

static const Book &book_at(int i) { return i <= 0 ? BUILTIN : LIVE[i - 1]; }
int checklist_provider_n() { return 1 + LIVE_N; }
const char *checklist_provider_name(int i) { return i >= 0 && i < checklist_provider_n() ? book_at(i).provider : ""; }

static std::string liv_key() {
  std::string k = covers::livery_key();
  if (k.size() > 28) k.resize(28);
  for (char &c : k) if (c == ';' || c == '=' || (unsigned char)c < 32) c = '_';
  return k.empty() ? "none" : k;
}

static const char *saved_provider() {
  const std::string all = std::string(";") + SET.chk_prov, k = ";" + liv_key() + "=";
  const size_t i = all.find(k);
  if (i == std::string::npos) return "";
  static char name[40];
  size_t e = all.find(';', i + 1);
  std::string v = all.substr(i + k.size(), (e == std::string::npos ? all.size() : e) - (i + k.size()));
  clip_str(name, sizeof name, v.c_str());
  return name;
}

static void store_provider(const char *prov) {
  std::string all = std::string(";") + SET.chk_prov;
  const std::string k = ";" + liv_key() + "=";
  const size_t i = all.find(k);
  if (i != std::string::npos) {
    const size_t e = all.find(';', i + 1);
    all.erase(i, (e == std::string::npos ? all.size() : e) - i);
  }
  std::string add = k + prov;
  std::string s = all + add;
  while (!s.empty() && s[0] == ';') s.erase(0, 1);
  while (!s.empty() && s.back() == ';') s.pop_back();
  while (s.size() >= sizeof SET.chk_prov) {
    const size_t e = s.rfind(';');
    if (e == std::string::npos) { s.clear(); break; }
    s.resize(e);
  }
  std::snprintf(SET.chk_prov, sizeof SET.chk_prov, "%s", s.c_str());
  save_settings();
}

static int find_provider(const char *name) {
  if (!name || !name[0]) return 0;
  for (int i = 0; i < checklist_provider_n(); i++) if (!std::strcmp(checklist_provider_name(i), name)) return i;
  return -1;
}

static void apply_saved() {
  const char *want = saved_provider();
  int i = find_provider(want);
  if (i < 0) {
    i = 0;
    if (want[0]) std::snprintf(g_status, sizeof g_status, "Saved provider %s is not in the folder. Using the placeholder.", want);
  }
  if (i != g_cur) { g_cur = i; g_sec = 0; g_scroll = 0; g_focus = -1; g_focus_sec = -1; g_on_end = false; std::memset(g_on, 0, sizeof g_on); }
  else g_cur = i;
}

int checklist_provider_cur() { return g_cur; }
void checklist_provider_choose(int i) {
  if (i < 0 || i >= checklist_provider_n()) return;
  g_cur = i; g_sec = 0; g_scroll = 0; g_focus = -1; g_focus_sec = -1; g_on_end = false; std::memset(g_on, 0, sizeof g_on);
  store_provider(checklist_provider_name(i));
}

void checklist_reload() { g_scan = true; checklist_update(); }

void checklist_update() {
  if (!g_ready || g_scan) {
    scan_files();
    g_ready = true; g_scan = false;
    apply_saved();
  }
  const std::string k = liv_key();
  if (k != g_liv) { std::snprintf(g_liv, sizeof g_liv, "%s", k.c_str()); apply_saved(); }
}

static int tickable(const Sec &s, int i) { return s.it[i].kind == K_ITEM; }

static const char *fit_name(const char *s, float size, bool bold, float w) {
  static char o[64];
  std::snprintf(o, sizeof o, "%s", s ? s : "");
  auto width = [&](const char *t) { return bold ? text_wb(t, size) : text_w(t, size); };
  if (width(o) <= w) return o;
  int n = (int)std::strlen(o);
  while (n > 1) {
    n--;
    while (n > 0 && ((unsigned char)o[n] & 0xC0) == 0x80) n--;
    if (n + 3 >= (int)sizeof o) continue;
    std::snprintf(o + n, sizeof o - (size_t)n, "...");
    if (width(o) <= w) return o;
  }
  return o;
}
static void progress(const Book &b, int &done, int &all) {
  done = all = 0;
  for (int s = 0; s < b.ns; s++) for (int i = 0; i < b.sec[s].n; i++) if (tickable(b.sec[s], i)) { all++; if (g_on[s][i]) done++; }
}

static int first_focus(const Sec &s) {
  for (int i = 0; i < s.n; i++) if (tickable(s, i)) return i;
  return -1;
}
static int next_focus(const Sec &s, int from) {
  for (int i = from + 1; i < s.n; i++) if (tickable(s, i)) return i;
  return -1;
}
static int prev_focus(const Sec &s, int from) {
  for (int i = from - 1; i >= 0; i--) if (tickable(s, i)) return i;
  return -1;
}
static int last_focus(const Sec &s) {
  for (int i = s.n - 1; i >= 0; i--) if (tickable(s, i)) return i;
  return -1;
}
static void enter_section(int s) {
  g_sec = s; g_scroll = 0; g_on_end = false; g_focus_sec = s;
  g_focus = -1;
}
static void mark_section_complete(const Sec &s) {
  for (int i = 0; i < s.n; i++) if (tickable(s, i)) g_on[g_sec][i] = 1;
}
static bool name_eq(const char *a, const char *b) {
  while (*a && *b) {
    if (std::tolower((unsigned char)*a) != std::tolower((unsigned char)*b)) return false;
    a++; b++;
  }
  return !*a && !*b;
}
static bool abbreviations_page(const Sec &s) {
  return name_eq(s.name, "ABBREVIATIONS") || name_eq(s.name, "Abbreviations / Reset");
}
static const char *section_label(const Sec &s) {
  return abbreviations_page(s) ? "Abbreviations / Reset" : s.name;
}
static void reset_for_turnaround(const Book &b) {
  std::memset(g_on, 0, sizeof g_on);
  g_on_end = false;
  g_scroll = 0;
  if (!b.ns) { g_sec = 0; g_focus = -1; g_focus_sec = -1; return; }
  enter_section(0);
  g_focus = first_focus(b.sec[0]);
}
static void keep_focus_visible(int row, int vis, int maxs) {
  if (row < 0) return;
  if (row < (int)g_scroll) g_scroll = (float)row;
  if (row >= (int)g_scroll + vis) g_scroll = (float)(row - vis + 1);
  g_scroll = clamp(g_scroll, 0, (float)maxs);
}
static void advance_focus(const Sec &s, int vis, int rows) {
  const int maxs = rows > vis ? rows - vis : 0;
  if (g_on_end) return;
  const int left = g_focus;
  const int nf = next_focus(s, g_focus);
  if (nf < 0) {
    g_on_end = true;
    if (left >= (int)g_scroll + vis - 1) g_scroll = (float)left;
    g_scroll = clamp(g_scroll, 0, (float)maxs);
    keep_focus_visible(s.n, vis, maxs);
    return;
  }
  g_focus = nf;
  if (left >= (int)g_scroll + vis - 1) g_scroll = (float)left;
  g_scroll = clamp(g_scroll, 0, (float)maxs);
  keep_focus_visible(nf, vis, maxs);
}

void draw_checklist() {
  checklist_update();
  const Pal &p = P();
  const Book &b = book_at(g_cur);
  if (g_sec >= b.ns) g_sec = b.ns ? b.ns - 1 : 0;
  text(40, 96, b.title[0] ? b.title : "Checklist", 28, p.text, L, true);
  char msg[160];
  std::snprintf(msg, sizeof msg, "Provider  %s", b.provider);
  text(40, 128, msg, 20, p.sub);
  int done = 0, all = 0; progress(b, done, all);
  std::snprintf(msg, sizeof msg, "%d / %d", done, all);
  text(1496, 96, msg, 24, p.accent, R, true);

  const float lx = 40, ly = 160, lw = 340, lh = 748;
  card(lx, ly, lw, lh, "Sections");
  const float sec_btn_y = ly + lh - 52;
  for (int s = 0; s < b.ns; s++) {
    const float y = ly + 52 + s * 40;
    if (y + 36 > sec_btn_y - 8) break;
    const bool on = s == g_sec;
    if (on) rrect(lx + 10, y, lw - 20, 36, 6, p.card2);
    int sd = 0, sa = 0;
    for (int i = 0; i < b.sec[s].n; i++) if (tickable(b.sec[s], i)) { sa++; if (g_on[s][i]) sd++; }
    char c[16];
    c[0] = 0;
    float count_w = 0;
    if (sa) {
      std::snprintf(c, sizeof c, "%d/%d", sd, sa);
      count_w = text_wb(c, 17);
    }
    const float name_max = lw - 22 - 18 - (sa ? count_w + 14 : 10);
    clip(lx + 22, y, name_max > 8 ? name_max : 8, 36);
    text(lx + 22, y + 24, fit_name(section_label(b.sec[s]), 18, true, name_max), 18, on ? p.text : p.sub, L, true);
    unclip();
    if (sa) text(lx + lw - 18, y + 24, c, 17, sd == sa ? p.ok : p.sub, R, true);
    char tag[40]; std::snprintf(tag, sizeof tag, "clsec:%d", s);
    if (hit(lx + 10, y, lw - 20, 36, tag)) enter_section(s);
  }
  if (button_t(lx + 10, sec_btn_y, 148, 40, "Prev", "clprevsec", B_NORMAL, g_sec > 0, 20)) {
    enter_section(g_sec - 1); g_focus = first_focus(b.sec[g_sec]);
  }
  if (button_t(lx + 170, sec_btn_y, 148, 40, "Next", "clnextsec", B_NORMAL, g_sec + 1 < b.ns, 20)) {
    enter_section(g_sec + 1); g_focus = first_focus(b.sec[g_sec]);
  }

  const float ix = 400, iy = 160, iw = 1096, ih = 748;
  card(ix, iy, iw, ih, b.ns ? section_label(b.sec[g_sec]) : "Checklist");
  const Sec &sec = b.sec[g_sec];
  if (g_focus_sec != g_sec) enter_section(g_sec);
  if (!g_on_end && (g_focus < 0 || g_focus >= sec.n || !tickable(sec, g_focus))) g_focus = first_focus(sec);
  const bool abbr = abbreviations_page(sec);
  const float row_h = 52;
  const int vis = (int)((ih - 120) / row_h);
  const int rows = sec.n ? (abbr ? sec.n : sec.n + 1) : 0;
  const int maxs = rows > vis ? rows - vis : 0;
  const int wh = wheel(ix, iy, iw, ih);
  if (wh) g_scroll = clamp(g_scroll - wh, 0, (float)maxs);
  if (g_scroll > maxs) g_scroll = (float)maxs;
  const float bar_x = ix + iw - 28, bar_y = iy + 52, bar_h = ih - 128;
  clip(ix + 8, iy + 48, iw - 40, ih - 120);
  const int first = (int)g_scroll;
  for (int i = first; i < rows && i < first + vis + 1; i++) {
    const float y = iy + 56 + (i - first) * row_h;
    if (i == sec.n) {
      rrect(ix + 16, y, iw - 56, row_h - 6, 6, g_on_end ? p.card2 : p.card);
      rframe(ix + 16, y, iw - 56, row_h - 6, 6, g_on_end ? p.accent : p.line, 2);
      text(ix + 28, y + 28, "checklist complete - Advance to next checklist", 20, p.text, L, true);
      continue;
    }
    const Item &it = sec.it[i];
    const bool can = it.kind == K_ITEM;
    const bool on = can && g_on[g_sec][i];
    const bool focus = can && !g_on_end && i == g_focus;
    if (it.kind == K_NOTE) {
      rrect(ix + 16, y, iw - 56, row_h - 6, 6, p.accent);
      text(ix + 28, y + 28, it.a, 20, p.accent_txt, L, true);
    } else {
      if (on || focus) rrect(ix + 16, y, iw - 56, row_h - 6, 6, p.card2);
      if (focus) rframe(ix + 16, y, iw - 56, row_h - 6, 6, p.accent, 2);
      if (can) {
        rrect(ix + 28, y + 12, 24, 24, 4, on ? p.ok : p.card);
        rframe(ix + 28, y + 12, 24, 24, 4, on ? p.ok : p.line, 2);
        if (on) { line(ix + 33, y + 24, ix + 38, y + 30, p.accent_txt, 2); line(ix + 38, y + 30, ix + 48, y + 16, p.accent_txt, 2); }
      }
      const Col ink = it.kind == K_REF ? p.sub : p.text;
      text(ix + (can ? 66 : 28), y + 28, it.a, it.kind == K_ITEM ? 22 : 20, ink, L, true);
      if (it.b[0]) text(ix + iw - 64, y + 28, it.b, 22, on ? p.ok : p.accent, R, true);
      if (can) {
        char tag[40]; std::snprintf(tag, sizeof tag, "clitem:%d:%d", g_sec, i);
        if (hit(ix + 16, y, iw - 56, row_h - 6, tag)) { g_focus = i; g_on_end = false; g_on[g_sec][i] = on ? 0 : 1; }
      }
    }
  }
  unclip();
  if (sec.n && !abbr) {
    const int end_i = sec.n;
    if (end_i >= first && end_i < first + vis + 1) {
      const float y = iy + 56 + (end_i - first) * row_h;
      if (y + 40 < iy + ih - 68 && button_t(ix + iw - 236, y + 4, 160, 36, "Next", "clnextend", B_ACCENT, g_sec + 1 < b.ns, 18)) {
        mark_section_complete(sec);
        enter_section(g_sec + 1);
        g_focus = first_focus(b.sec[g_sec]);
      }
    }
  }

  if (maxs > 0) {
    rrect(bar_x, bar_y, 12, bar_h, 6, p.line);
    const float th = fmaxf(36, bar_h * (float)vis / (float)rows);
    const float ty = bar_y + (bar_h - th) * (g_scroll / (float)maxs);
    rrect(bar_x, ty, 12, th, 6, p.sub);
    static int drag = 0;
    static float drag_y = 0, drag_s = 0;
    float ox, oy, sc; view_get(ox, oy, sc);
    if (drag) {
      if (!INP.held) drag = 0;
      else {
        const float hy = (INP.hy - oy) / (sc > 0 ? sc : 1);
        g_scroll = clamp(drag_s + (hy - drag_y) * (float)maxs / fmaxf(1, bar_h - th), 0, (float)maxs);
      }
    }
    if (hit(bar_x - 8, bar_y, 28, bar_h, "clscroll")) {
      const float py = (INP.ty - oy) / (sc > 0 ? sc : 1);
      if (py < ty) g_scroll = clamp(g_scroll - vis, 0, (float)maxs);
      else if (py > ty + th) g_scroll = clamp(g_scroll + vis, 0, (float)maxs);
      else { drag = 1; drag_y = py; drag_s = g_scroll; }
    }
  }

  if (button_t(ix + 16, iy + ih - 60, 110, 44, "\xE2\x86\x91", "clfocusup", B_NORMAL, !abbr && (g_on_end || prev_focus(sec, g_focus) >= 0), 22)) {
    if (g_on_end) { g_on_end = false; g_focus = last_focus(sec); }
    else g_focus = prev_focus(sec, g_focus);
    keep_focus_visible(g_focus, vis, maxs);
  }
  if (button_t(ix + 134, iy + ih - 60, 110, 44, "\xE2\x86\x93", "clfocusdn", B_NORMAL, !abbr && !g_on_end && (next_focus(sec, g_focus) >= 0 || sec.n), 22))
    advance_focus(sec, vis, rows);
  if (button_t(ix + 252, iy + ih - 60, 110, 44, "Mark", "clnextitem", B_ACCENT, !abbr && (g_on_end ? g_sec + 1 < b.ns : g_focus >= 0), 22)) {
    if (g_on_end) { enter_section(g_sec + 1); g_focus = first_focus(b.sec[g_sec]); }
    else { g_on[g_sec][g_focus] = 1; advance_focus(sec, vis, rows); }
  }
  if (button(ix + 390, iy + ih - 60, 150, 44, "Clear All", B_GHOST, !abbr, 20))
    std::memset(g_on[g_sec], 0, sizeof g_on[g_sec]);
  if (abbr && button_t(ix + 564, iy + ih - 60, 260, 44, "Ready for Turnaround", "clturnaround", B_ACCENT, true, 20))
    reset_for_turnaround(b);
  if (sec.n) {
    char rng[48];
    const int last = first + vis < rows ? first + vis : rows;
    std::snprintf(rng, sizeof rng, "%d-%d / %d", first + 1, last, rows);
    text(ix + iw - 36, iy + ih - 32, rng, 16, p.sub, R);
  } else text(ix + iw - 36, iy + ih - 32, g_status, 15, p.sub, R);

  const char *cred = b.credit[0] ? b.credit : b.provider;
  std::snprintf(msg, sizeof msg, "Checklist by %s", cred);
  text(40, 932, msg, 16, p.sub);
  if (b.source[0]) text(40, 956, b.source, 15, p.sub);
  else text(40, 956, "Home flight simulation only. Not for real-world flying.", 15, p.sub);
}

}  // namespace efb
}  // namespace dh8d
