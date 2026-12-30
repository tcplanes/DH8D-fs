#include <cstdio>
#include <cstring>
#include "../dh8d.h"
#include "../../core/core_int.h"
#include "../../gfx/gfx.h"
#include "../../gfx/screens.h"
#include "../efb/efb.h"
#include "regplate_glyphs.gen.h"

namespace dh8d {
namespace regplate {
namespace g = dh8::g;

static const float MM = 15.0f, REG_X1 = 32, REG_X2 = 1056, REG_Y = 28;
struct Strip { float rx, w, h, cx, base, em, wide; };                       // px: origin; mm: size, text centre, base line, em, x scale
static const Strip kStrip[2] = {{REG_X1, 65.6f, 12.25f, 36.1f, 4.15f, 6.35f, 1.89f},
                                {REG_X2, 62.7f, 12.15f, 31.3f, 4.05f, 6.35f, 1.91f}};
static const float EDGE = 4.0f;                                             // clear paper at both ends, mm

static const float PW = 47.6f;                                              // engraved plate, mm (13.4 high)
static const float PEM = 8.72f, PBASE = 3.7f, PEDGE = 2.6f;                 // em (capitals 6 mm), base line, clear margin

static const Glyph *find(char c) { for (const auto &k : kGlyph) if (k.c == c) return &k; return nullptr; }
static const Glyph *findB(char c) { for (const auto &k : kGlyphB) if (k.c == c) return &k; return nullptr; }

static char reg[16] = "";
static double t_next = 0;

static void hyphen(char *b) {
  int n = 0;
  for (; b[n]; n++) if (b[n] < 'A' || b[n] > 'Z') return;
  if (n != 5) return;
  static const char *const two[] = {"SP", "LN", "OE", "SE", "OY", "OH", "PH", "EI", "EC", "CS", "HB", "OO", "LX", "ES", "YL", "LY", "OK", "OM", "HA", "YR",
                                    "LZ", "SX", "TC", "TF", "UR", "EW", "ER", "ZA", "JY", "SU", "OD", "VT", "VH", "ZK", "ZS", "PK", "HS", "RP", "ET", "PT", "PR", "CC", "LV"};
  int at = 0;
  for (const char *q : two) if (b[0] == q[0] && b[1] == q[1]) at = 2;
  if (!at && (b[0] == 'D' || b[0] == 'F' || b[0] == 'G' || b[0] == 'I' || (b[0] == 'C' && (b[1] == 'F' || b[1] == 'G' || b[1] == 'I')))) at = 1;
  if (!at) return;
  std::memmove(b + at + 1, b + at, (size_t)(n - at + 1));
  b[at] = '-';
}

static void poll() {
  const double t = dh8::scr::now();
  if (t < t_next && t > t_next - 5) return;
  t_next = t + 1.0;
  const char *s = dh8::plat::calc_str("(A:ATC ID, string)");
  char b[16], raw[16];
  std::snprintf(raw, sizeof raw, "%s", s ? s : "");
  int k = 0;
  for (; s && *s && k < 10; s++) {
    char c = *s;
    if (c >= 'a' && c <= 'z') c = (char)(c - 32);
    if (find(c) && !(c == ' ' && k == 0)) b[k++] = c;
  }
  while (k && b[k - 1] == ' ') k--;
  b[k] = 0;
  hyphen(b);
  if (!b[0]) std::strcpy(b, "DH8D");                                          // no registration set: the type, never an empty plate
  if (!std::strcmp(reg, b)) return;
  std::strcpy(reg, b);
  static int nl = 0;
  if (++nl <= 20) dh8::log("dh8d: registration placard text '%s' (A:ATC ID '%s')", reg, raw);
}

// engraved plate: SP-, LN- and N-registered aircraft; the label strip on OE-. Anything else: the label strip.
int style() {
  if (efb::SET.plate == 1 || efb::SET.plate == 2) return efb::SET.plate;
  const bool n = reg[0] == 'N' && reg[1] >= '0' && reg[1] <= '9';
  return n || !std::strncmp(reg, "SP-", 3) || !std::strncmp(reg, "LN-", 3) ? 2 : 1;
}

static void contour(const Con &c, float x, float y, float sx, float sy, g::Col col) {
  static float p[2 * 200];                                                 // longest contour 166 (mkregplate.py prints it)
  int n = 0;
  for (; n < c.n && n < 200; n++) { p[2 * n] = x + kPt[c.first + n][0] * sx; p[2 * n + 1] = y + kPt[c.first + n][1] * sy; }
  g::poly(p, n, col);
}

static const g::Col paper = g::rgba(0.871f, 0.800f, 0.675f, 1), face = g::rgba(0.196f, 0.204f, 0.212f, 1);
static void strip(const Strip &q) {
  const g::Col ink = g::rgba(0.647f, 0.335f, 0.255f, 1);
  g::save();
  g::translate(q.rx, REG_Y);
  float w = 0;                                                              // inked width, em / 1000
  for (const char *s = reg; *s; s++) w += find(*s)->adv;
  if (w > 0) {
    const float sy = q.em * MM / 1000.0f;
    float sx = sy * q.wide, room = (q.w - 2 * EDGE) * MM;
    if (w * sx > room) sx = room / w;                                       // long registrations: less stretch, same height
    float x = q.cx * MM - w * sx * 0.5f;
    if (x < EDGE * MM) x = EDGE * MM;                                       // ... unless it would leave the paper
    if (x + w * sx > (q.w - EDGE) * MM) x = (q.w - EDGE) * MM - w * sx;
    for (const char *s = reg; *s; s++) {
      const Glyph &k = *find(*s);
      for (int i = 0; i < k.outer + k.holes; i++) contour(kCon[k.con + i], x, q.base * MM, sx, sy, i < k.outer ? ink : paper);
      x += k.adv * sx;
    }
  }
  g::restore();
}

static void plate() {
  const g::Col core = g::rgba(0.925f, 0.920f, 0.900f, 1);
  g::save();
  g::translate(REG_X1, REG_Y);
  float w = 0, last = 0;
  for (const char *s = reg; *s; s++) { last = findB(*s)->adv; w += last; }
  if (w > 0) {
    w -= 178;                                                               // no spacing after the last character
    const float sy = PEM * MM / 1000.0f, room = (PW - 2 * PEDGE) * MM;
    const float sx = w * sy > room ? room / w : sy;
    float x = (PW * MM - w * sx) * 0.5f;
    for (const char *s = reg; *s; s++) {
      const Glyph &k = *findB(*s);
      for (int i = 0; i < k.outer + k.holes; i++) contour(kCon[k.con + i], x, PBASE * MM, sx, sy, i < k.outer ? core : face);
      x += k.adv * sx;
    }
  }
  g::restore();
}

static void init() {}
// with the main panel (always drawn): the text and which of the two meshes shows, L:DH8D_OPT_PLATE
static void choose() {
  poll();
  const int st = style();
  static int pub = -1;
  if (pub != st) { pub = st; efb::lset("DH8D_OPT_PLATE", st); }
}
static void draw() {
  poll();
  const bool eng = style() == 2;
  g::rect(0, 0, dh8::scr::REG_W, dh8::scr::REG_H, eng ? face : paper);
  if (eng) plate();
  else for (const auto &q : kStrip) strip(q);
}

DH8_SCREEN(dh8d_regplate, dh8::scr::PANEL, 95, init, choose)
DH8_SCREEN(dh8d_regplate_pic, dh8::scr::REG, 0, init, draw)

}  // namespace regplate
}  // namespace dh8d
