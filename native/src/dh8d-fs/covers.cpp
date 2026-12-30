#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "dh8d.h"
#include "covers.h"
#include "efb/efb.h"
#include "../core/core_int.h"
#include "../gfx/gfx.h"
#include "../gfx/screens.h"

namespace dh8d {
namespace covers {
namespace g = dh8::g;
constexpr int kSlots = 200;
static std::vector<Set> have, fresh;
static enum { WAIT, RUN, DONE } st = WAIT;
static int probe = 0, best = -1, liv = 10, act = 10, act_set = -1, act_opt = 0;
static bool busy = false, again = false; static double t_run = 0, t_done = -99;
static std::string l_name, l_dir, l_reg, l_line;                        // the livery, plain form
static int id_choice = -1, id_act = -1, id_show = -1;

// lower case, one blank between words, nothing else
static std::string plain(const std::string &s) {
  std::string o;
  for (unsigned char c : s) {
    if (c >= 'A' && c <= 'Z') c = (unsigned char)(c + 32);
    if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c >= 0x80) o += (char)c; else if (!o.empty() && o.back() != ' ') o += ' ';
  }
  if (!o.empty() && o.back() == ' ') o.pop_back();
  return o;
}
static std::string tight(std::string s) { s.erase(std::remove(s.begin(), s.end(), ' '), s.end()); return s; }

// ---- cover.json: flat file of our own tool; strings with \" \\ \/ \n \uXXXX
static const char *str(const char *p, std::string &o) {                 // p behind the opening quote -> behind the closing one, nullptr = broken
  o.clear();
  for (; *p && *p != '"'; p++) {
    if (*p != '\\') { o += *p; continue; }
    if (!*++p) return nullptr;
    if (*p == 'u') {
      unsigned v = 0; if (std::strlen(p) < 5 || std::sscanf(p + 1, "%4x", &v) != 1) return nullptr;
      p += 4;
      if (v < 0x80) o += (char)v; else if (v < 0x800) { o += (char)(0xC0 | v >> 6); o += (char)(0x80 | (v & 63)); }
      else { o += (char)(0xE0 | v >> 12); o += (char)(0x80 | (v >> 6 & 63)); o += (char)(0x80 | (v & 63)); }
    } else o += *p == 'n' || *p == 't' ? ' ' : *p;
  }
  return *p ? p + 1 : nullptr;
}
static std::vector<std::string> value(const char *j, const char *key) { // "key": "text" or "key": ["a", "b"]
  std::vector<std::string> v; std::string s; const char *p = j;
  auto ws = [](const char *q) { while (*q == ' ' || *q == '\t' || *q == '\r' || *q == '\n') q++; return q; };
  while ((p = std::strchr(p, '"'))) {
    if (!(p = str(p + 1, s))) return v;
    const char *q = ws(p); if (*q != ':' || s != key) continue;
    q = ws(q + 1);
    if (*q == '"') { if (str(q + 1, s)) v.push_back(s); return v; }
    if (*q != '[') return v;
    for (q = ws(q + 1); *q == '"';) { if (!(q = str(q + 1, s))) return v; v.push_back(s); q = ws(q); if (*q == ',') q = ws(q + 1); }
    return v;
  }
  return v;
}
static std::string label(std::string s, size_t n) {                     // names go into the settings file: one line, no '|'
  for (char &c : s) if ((unsigned char)c < 32 || c == '|') c = ' ';
  while (!s.empty() && s.back() == ' ') s.pop_back();
  if (s.size() > n) { s.resize(n); while (!s.empty() && ((unsigned char)s.back() & 0xC0) == 0x80) s.pop_back(); if (!s.empty() && (unsigned char)s.back() >= 0xC0) s.pop_back(); }
  return s;
}
static void got(const char *, const char *d, size_t len, void *ud) {
  busy = false;
  if (!d || !len || len > 16384) return;
  const std::string j(d, len); Set s; s.slot = (int)(intptr_t)ud;
  const auto n = value(j.c_str(), "name"), c = value(j.c_str(), "covers"), m = value(j.c_str(), "match");
  if (n.empty() || c.empty()) return;
  s.name = label(n[0], 47); int k = 0;
  for (size_t i = 0; i < c.size() && i < 3; i++) { s.cov[i] = label(c[i], 43); k += !s.cov[i].empty(); }
  for (const auto &x : m) { const std::string p = plain(x); if (!p.empty()) s.match += p + "\n"; }
  if (!s.name.empty() && k) fresh.push_back(s);
}

static std::string sim(const char *code) { const char *s = dh8::plat::calc_str(code); return !s || !std::strcmp(s, "0") ? "" : plain(s); }
static void livery() {
  static const struct { const char *name, *dir, *reg; int cover; } K[] = {   // the package liveries, plain form
    {"tcplanes", "tcplanes", "sptcq", 7}, {"mewa air sp mew", "mewa air", "spmew", 8}, {"bursztyn regional sp brs", "bursztyn", "spbrs", 9}};
  static const char *const kBase[] = {"dh8d fs", "dash 8 dh8d tcplanes"};   // the aircraft's own title; some liveries carry the second one
  std::string n = sim("(A:LIVERY NAME, string)"), d, r = tight(sim("(A:ATC ID, string)")), a = sim("(A:ATC AIRLINE, string)");
  if (n.empty()) {
    const char *s = dh8::plat::calc_str("(A:LIVERY FOLDER, string)"); std::string f(s && std::strcmp(s, "0") ? s : "");
    while (!f.empty() && (f.back() == '/' || f.back() == '\\')) f.pop_back();
    const size_t i = f.find_last_of("/\\"); d = plain(i == std::string::npos ? f : f.substr(i + 1));
  }
  if (n.empty() && d.empty()) { n = sim("(A:TITLE, string)"); for (const char *b : kBase) { const size_t l = std::strlen(b); if (!n.compare(0, l, b)) { n = n.size() > l + 1 ? n.substr(l + 1) : ""; break; } } }
  int c = 10;
  for (const auto &k : K) if (!n.empty() ? n == k.name : !d.empty() ? d == k.dir : r == k.reg) c = k.cover;
  if (c != liv || n != l_name || d != l_dir || r != l_reg) dh8::log("dh8d: livery '%s%s' %s: head rest cover %d", n.c_str(), d.c_str(), r.c_str(), c);
  liv = c; l_name = n; l_dir = d; l_reg = r; l_line = a;
}
static void match() {                                                       // the longest fitting entry wins, then the lower slot
  size_t top = 0; best = -1;
  const std::string hay = " " + l_name + " " + l_dir + " ";
  for (size_t i = 0; i < have.size(); i++)
    for (size_t a = 0, b; (b = have[i].match.find('\n', a)) != std::string::npos; a = b + 1) {
      const std::string p = have[i].match.substr(a, b - a), q = tight(p);
      if (q.size() > top && (q == l_reg || p == l_line || hay.find(" " + p + " ") != std::string::npos)) { top = q.size(); best = (int)i; }
    }
}
static int first(int s) { for (int i = 0; i < 3; i++) if (!have[(size_t)s].cov[i].empty()) return i; return 0; }

bool chosen(int &set, int &opt) {
  if (efb::SET.cab_cover != 10) return false;
  const std::string w = efb::SET.cab_pack;
  auto look = [&](int s) { for (int i = 0; i < 3; i++) if (!have[(size_t)s].cov[i].empty() && w == have[(size_t)s].name + "|" + have[(size_t)s].cov[i]) { set = s; opt = i; return true; } return false; };
  if (best >= 0 && look(best)) return true;                                 // two sets with one name: the livery's own first
  for (size_t s = 0; s < have.size(); s++) if (look((int)s)) return true;
  return false;
}
static void resolve() {
  int c = (int)std::lround(lvg(id_choice)), s = -1, o = 0;
  if (c < 0 || c > 10) c = 0;
  if (c == 10 && !chosen(s, o)) { s = -1; if (st == DONE) c = 0; }          // the package is gone: as "Match the livery"; while searching: grey cloth
  if (c == 0) { if (best >= 0) { s = best; o = first(best); c = 10; } else c = liv; }
  act_set = s < 0 ? -1 : have[(size_t)s].slot; act_opt = o;
  static int was = -1; act = c; if (c != was) lvs(id_act, was = c);
}

const std::vector<Set> &sets() { return have; }
int matched() { return best; }
int builtin() { return liv; }
std::string livery_key() { const std::string k = tight(!l_name.empty() ? l_name : !l_dir.empty() ? l_dir : l_reg); return k.empty() ? "none" : k; }
bool searching() { return st != DONE || again; }
void search() { if (st == DONE) again = true; }
void choose(int s, int o) {
  if (s < 0 || s >= (int)have.size() || o < 0 || o > 2) return;
  std::snprintf(efb::SET.cab_pack, sizeof efb::SET.cab_pack, "%s|%s", have[(size_t)s].name.c_str(), have[(size_t)s].cov[o].c_str());
  efb::SET.cab_cover = 10;
}

static void init() { id_choice = lv("DH8D_CAB_COVER"); id_act = lv("DH8D_CAB_COVER_ACT"); id_show = lv("DH8D_CAB_SHOW"); }
static void update() {
  static double next = 0; t_run += dt();
  bool m = false;
  if (t_run >= next) { next = t_run + (t_run < 20 ? 2 : 10); livery(); m = true; }
  if (again && st == DONE) { again = false; st = WAIT; }
  if (st == WAIT && t_run > 4) { st = RUN; probe = 0; fresh.clear(); }      // the loading of the aircraft first
  if (st == RUN && !busy) {
    if (probe < kSlots) { char f[32]; std::snprintf(f, sizeof f, "cov/%03d/cover.json", ++probe); busy = true; dh8::read_file(f, got, (void *)(intptr_t)probe); }
    else { have.swap(fresh); fresh.clear(); st = DONE; t_done = t_run; m = true; dh8::log("dh8d: %d head rest cover set(s) installed", (int)have.size()); }
  }
  if (m) match();
  resolve();
}

void draw(NVGcontext *vg, int w, int h) {
  static int was = -1, n = 0, tries = 0; static unsigned ctx = 0; static double t = -99;
  const int key = act < 2 || lvg(id_show) < 0.5 ? -1 : act < 10 ? 10000 + act : act_set < 0 ? 0 : act_set * 4 + act_opt;
  if (key < 0) { was = -1; return; }
  if (key != was || ctx != g::cache_ctx()) { was = key; ctx = g::cache_ctx(); n = tries = 0; }
#ifndef DH8_MSFS2020
  if (n >= 10 && std::fabs(t_run - t) < 5) { g::begin(vg, dh8::scr::COVER, w, h, dh8::scr::COVER_S, dh8::scr::COVER_S); g::end(); return; }   // an empty frame, as a screen without a change
#endif
  t = t_run;
  const float S = dh8::scr::COVER_S;
  g::begin(vg, dh8::scr::COVER, w, h, S, S);
  g::rect(0, 0, S, S, g::rgba(0.69f, 0.69f, 0.675f, 1));
  const int cloth = g::image("extra/covers/cloth.png", g::ASSETS); int pic = cloth, a, b;
  if (key >= 10000) { char f[40]; std::snprintf(f, sizeof f, "extra/covers/full_%d.png", act); pic = g::image(f, g::ASSETS); }
  else if (key) { char f[32]; std::snprintf(f, sizeof f, "%03d/cover%d.png", act_set, act_opt + 1); pic = g::image(f, g::COVERS); }
  const bool there = g::tex_size(pic, a, b);
  if (!there && pic != cloth) g::tex(cloth, 0, 0, S, S);
  g::tex(pic, 0, 0, S, S);
  g::end();
  if (there || ++tries > 300) n++;                                          // a missing file: the cloth stays
}
}  // namespace covers
}  // namespace dh8d

DH8D_SYSTEM(covers, ::dh8d::O_GEAR + 4, ::dh8d::covers::init, ::dh8d::covers::update)
