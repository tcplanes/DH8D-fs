#include <cmath>
#include <cstdio>
#include "efb.h"
#include "../sys.h"

namespace dh8d {
namespace efb {
using namespace ui;
namespace acmap {

static constexpr float K = 39, X0 = 160, CY = 279, ZN = 15.22f;   // px per metre, nose, centre line
static float X(float z) { return X0 + (ZN - z) * K; }
static float Y(float left) { return CY + left * K; }
static AV a_fq[2] = {{"FUEL TANK LEFT MAIN QUANTITY", "gallons", 0}, {"FUEL TANK RIGHT MAIN QUANTITY", "gallons", 0}};
static AV a_comb[2] = {{"GENERAL ENG COMBUSTION", "bool", 1}, {"GENERAL ENG COMBUSTION", "bool", 2}};
static const char *const kLab[N_DOOR_ROWS] = {"Airstair", "Aft passenger", "Aft baggage", "Fwd baggage", "Emergency exit", "Aft service", "Internal baggage"};
struct DoorPos { float z1, z0; int side; };                       // front edge, rear edge, +1 left / -1 right
static const DoorPos kDP[6] = {{10.65f, 9.85f, 1}, {-6.28f, -7.02f, 1}, {-7.78f, -9.17f, 1}, {11.75f, 10.85f, -1}, {10.54f, 9.83f, -1}, {-6.28f, -7.02f, -1}};

static Col al(Col c, float a) { return Col{c.r, c.g, c.b, a}; }
static Col door_col(int i) { const Pal &p = P(); return door_failed(i) ? p.bad : door_pos(i) > 0.02 ? p.warn : p.ok; }
static const char *door_txt(int i) {
  const double d = door_pos(i);
  return door_failed(i) ? "not locked" : d > 0.98 ? "open" : d < 0.02 ? "closed" : "moving";
}
static bool area(float x, float y, float w, float h, const char *tag) {
  if (pressing(x, y, w, h)) rrect(x, y, w, h, 8, al(P().sub, 0.25f));
  return hit(x, y, w, h, tag);
}
static void mirror(const float (*pt)[2], int n, float s, Col c) {   // (z, left) list -> polygon on side s
  float q[64];
  for (int i = 0; i < n; i++) { q[2 * i] = X(pt[i][0]); q[2 * i + 1] = Y(pt[i][1] * s); }
  poly(q, n, c);
}

static void airframe() {
  const Pal &p = P();
  const Col skin = p.card2, edge = p.sub;
  static const float WG[4][2] = {{1.62f, 1.3f}, {1.22f, 5.6f}, {-1.21f, 5.6f}, {-1.45f, 1.3f}};
  static const float NC[8][2] = {{3.74f, 3.97f}, {3.74f, 4.83f}, {-1.6f, 4.89f}, {-3.0f, 4.76f}, {-3.75f, 4.55f}, {-3.75f, 4.25f}, {-3.0f, 4.04f}, {-1.6f, 3.91f}};
  static const float SP[3][2] = {{4.83f, 4.40f}, {3.74f, 4.80f}, {3.74f, 4.00f}};
  static const float HS[5][2] = {{-14.64f, 0}, {-15.20f, 4.5f}, {-15.5f, 4.63f}, {-16.74f, 4.63f}, {-16.72f, 0}};
  for (int s = -1; s <= 1; s += 2) {
    mirror(WG, 4, (float)s, al(edge, 0.28f));
    mirror(HS, 5, (float)s, al(edge, 0.28f));
    mirror(NC, 8, (float)s, skin); mirror(SP, 3, (float)s, edge);
    batch_begin(edge, 2, skin);
    b_line(X(1.62f), Y(1.3f * s), X(1.22f), Y(5.6f * s)); b_line(X(-1.45f), Y(1.3f * s), X(-1.21f), Y(5.6f * s));
    for (int i = 0; i < 8; i++) { const int j = (i + 1) & 7; b_line(X(NC[i][0]), Y(NC[i][1] * s), X(NC[j][0]), Y(NC[j][1] * s)); }
    for (int i = 0; i < 4; i++) b_line(X(HS[i][0]), Y(HS[i][1] * s), X(HS[i + 1][0]), Y(HS[i + 1][1] * s));
    batch_end();
  }
  // fuselage: half widths by station (made convex: one fill)
  static const float F[19][2] = {{15.22f, 0.10f}, {14.9f, 0.42f}, {14.4f, 0.72f}, {13.8f, 0.95f}, {13.2f, 1.14f}, {12.6f, 1.27f}, {12.0f, 1.33f}, {10.0f, 1.34f}, {-5.0f, 1.34f},
                                 {-8.0f, 1.30f}, {-9.4f, 1.20f}, {-10.5f, 1.07f}, {-15.0f, 0.51f}, {-15.7f, 0.32f}, {-16.17f, 0.10f}};
  const int n = 15; float q[64];
  for (int i = 0; i < n; i++) { q[2 * i] = X(F[i][0]); q[2 * i + 1] = Y(F[i][1]); q[2 * (2 * n - 1 - i)] = X(F[i][0]); q[2 * (2 * n - 1 - i) + 1] = Y(-F[i][1]); }
  poly(q, 2 * n, skin);
  batch_begin(edge, 2.5f, skin);
  for (int i = 0; i < 2 * n; i++) { const int j = (i + 1) % (2 * n); b_line(q[2 * i], q[2 * i + 1], q[2 * j], q[2 * j + 1]); }
  batch_end();
  rrect(X(-11.56f), CY - 5, (17.55f - 11.56f) * K, 10, 5, edge);                                                  // fin and tail bullet
  static const float WS[4][2] = {{13.35f, 0.04f}, {13.30f, 0.80f}, {12.45f, 1.20f}, {12.75f, 0.04f}};
  mirror(WS, 4, 1, al(p.text, 0.55f)); mirror(WS, 4, -1, al(p.text, 0.55f));
}

static void load() {
  const Pal &p = P();
  // seats: 20 rows, taken ones filled zone by zone from the live payload stations
  int left[Z_N]; for (int k = 0; k < Z_N; k++) left[k] = lb_zone_live(k);
  float on[78][2], off[78][2]; int no = 0, nf = 0;
  for (int r = 0; r < 20; r++) {
    const int zone = r < 6 ? 0 : r < 14 ? 1 : 2;
    static const float LAT[4] = {0.42f, -0.42f, 0.88f, -0.88f};
    for (int c = r ? 0 : 2; c < 4; c++) {
      float *q = left[zone] > 0 ? on[no++] : off[nf++];
      left[zone]--;
      q[0] = X(8.6f - 0.735f * r); q[1] = Y(LAT[c]);
    }
  }
  batch_begin(p.text, 0, al(p.sub, 0.30f)); for (int i = 0; i < nf; i++) b_dot(off[i][0], off[i][1], 6); batch_end();
  batch_begin(p.text, 0, SET.dark ? p.accent : p.mid); for (int i = 0; i < no; i++) b_dot(on[i][0], on[i][1], 6); batch_end();
  // baggage: forward (right side, behind the flight deck) and aft
  const struct { float x, y, w, h; double f; } H[2] = {{X(11.75f), Y(-1.18f), 1.0f * K, 1.0f * K, lb_hold_live(0) / HOLD_FWD}, {X(-7.7f), Y(-1.05f), 1.6f * K, 2.1f * K, lb_hold_live(1) / HOLD_AFT}};
  for (const auto &h : H) {
    const float fh = h.h * (float)clamp(h.f, 0, 1);
    rrect(h.x, h.y, h.w, h.h, 4, al(p.sub, 0.22f));
    if (fh > 2) rrect(h.x, h.y + h.h - fh, h.w, fh, 4, al(SET.dark ? p.accent : p.mid, 0.75f));
  }
  // fuel per side
  for (int i = 0; i < 2; i++) {
    const double kg = a_fq[i].get() * 3.039; const float x = X(1.25f), y = i ? Y(-3.72f) : Y(1.62f), w = 2.36f * K, h = 2.1f * K, fh = h * (float)clamp(kg / (FUEL_MAX / 2), 0, 1);
    rrect(x, y, w, h, 6, p.card);
    if (fh > 3) rrect(x, y + h - fh, w, fh, 6, al(p.ok, refueling() ? 0.35f + 0.2f * (float)std::sin(now() * 5) : 0.35f));
    rframe(x, y, w, h, 6, p.sub, 1.5f);
    text(x + w / 2, y + 33, i ? "Fuel right" : "Fuel left", 17, p.sub, C);
    text(x + w / 2, y + 58, wfmt(kg), 20, p.text, C, true);
  }
}

static void doors() {
  const Pal &p = P();
  char tag[16];
  for (int i = 0; i < 6; i++) {
    const DoorPos &d = kDP[i];
    const float x = X(d.z1), w = (d.z1 - d.z0) * K, hw = 1.34f * K - (i == 2 ? 3 : 0), o = (float)clamp(door_pos(i), 0, 1);
    const Col c = door_col(i);
    auto out = [&](float from, float h) { return d.side > 0 ? CY + hw + from : CY - hw - from - h; };             // from = distance outside the skin
    rect(x, out(-6, 7), w, 7, o > 0.02f ? p.card : c);
    if (o > 0.02f) {
      if (i == 0) {                                                                                // the door is the stair
        const float len = 38 * o;
        rect(x, out(0, len), w, len, al(c, 0.35f)); batch_begin(c, 3, c);
        for (int k = 0; k < 5; k++) { const float yy = CY + hw + len * (k + 0.5f) / 5; b_line(x + 2, yy, x + w - 2, yy); }
        b_line(x, CY + hw, x, CY + hw + len); b_line(x + w, CY + hw, x + w, CY + hw + len); batch_end();
      } else if (i == 2) rrect(x, out(1, 15 * o), w, 15 * o + 1, 3, c);                                            // opens upward
      else rrect(x - (i == 1 || i == 5 ? w * o : 0), out(3 + 5 * o, 7), w, 7, 3, c);                              // swings forward / lifts out
    }
  }
  // people on the stair while the aircraft (or the ground-services add-on) boards or deboards
  const bool in = lb_boarding() == 1 || gsx_state(0) == 5, away = lb_boarding() == 2 || gsx_state(1) == 5;
  if ((in || away) && door_pos(0) > 0.9) {
    batch_begin(p.text, 0, p.text);
    for (int k = 0; k < 4; k++) { double f = std::fmod(now() * 0.35 + k * 0.25, 1); if (in) f = 1 - f; b_dot(X(10.25f), CY + 1.0f * K + (float)f * 62, 6); }
    batch_end();
  }
  // labels with their tap areas (areas never overlap: one tap, one door)
  struct Lb { int i; float tx, ty; int align; float ax, ay, aw, ah, bx, by, bw, bh; };
  static const Lb LB[6] = {{0, 354, 398, C, 296, 324, 116, 104, 0, 0, 0, 0},      {1, 1034, 376, R, 890, 354, 150, 54, 984, 300, 56, 52},
                           {2, 1062, 376, L, 1058, 354, 136, 54, 1058, 300, 60, 52}, {3, 318, 152, R, 192, 130, 142, 54, 296, 186, 38, 50},
                           {4, 342, 152, L, 338, 130, 146, 54, 338, 186, 40, 50},  {5, 1010, 176, C, 936, 154, 150, 84, 0, 0, 0, 0}};
  for (const Lb &b : LB) {
    std::snprintf(tag, sizeof tag, "map:%d", b.i);
    bool t = area(b.ax, b.ay, b.aw, b.ah, tag);
    if (b.bw > 0) t = area(b.bx, b.by, b.bw, b.bh, tag) || t;
    const Col c = door_col(b.i); const bool shut = door_pos(b.i) < 0.02 && !door_failed(b.i);
    text(b.tx, b.ty, kLab[b.i], 20, p.text, b.align, !shut); text(b.tx, b.ty + 22, door_txt(b.i), 18, shut ? p.sub : c, b.align, !shut);
    if (t) door_toggle(b.i);
  }
  // forward internal baggage door: the inner wall of the forward hold, named only while it is not closed
  { const Col c = door_col(6); const float x = X(11.75f), y = Y(-0.16f);
    rect(x, y - 2, 1.0f * K, 5, c);
    if (area(x, Y(-1.0f), 1.0f * K, 36, "map:6")) door_toggle(6);
    if (door_pos(6) > 0.02 || door_failed(6)) { text(496, 152, "Internal", 20, p.text, L, true); text(496, 174, door_txt(6), 18, c, L, true); } }
  // nose compartments
  static const char *const NL[4] = {"L up", "L low", "R up", "R low"};
  for (int k = 0; k < 4; k++) {
    const int i = N_DOOR_ROWS + k; const bool open = door_pos(i) > 0.02;
    const float x = 142.f + (k & 1) * 56, y = k < 2 ? 332.f : 188.f;
    line(x + 26, k < 2 ? y : y + 38, X(14.3f) + (k & 1 ? 10 : -6), Y(k < 2 ? 0.66f : -0.66f), open ? p.warn : p.line, 2);
    rrect(x, y, 52, 38, 6, open ? p.warn : p.card2); if (!open) rframe(x, y, 52, 38, 6, p.line, 1.5f);
    text(x + 26, y + 25, NL[k], 18, open ? Col{0, 0, 0, 1} : p.text, C, open);
    std::snprintf(tag, sizeof tag, "map:%d", i);
    if (area(x, y, 52, 38, tag)) door_toggle(i);
  }
}

static int equipment() {
  const Pal &p = P();
  int act = 0;
  // engines: number, the propeller disc in red while it can turn
  for (int i = 0; i < 2; i++) {
    const float s = i ? -1.f : 1.f; const bool run = a_comb[i].get() > 0.5 || S.en.np[i] > 60;
    line(X(4.12f), Y(2.35f * s), X(4.12f), Y(6.4f * s), run ? p.bad : p.sub, run ? 6 : 3);
    textf(X(2.9f), Y(4.4f * s) + 8, 22, run ? p.bad : p.sub, C, "%d", i + 1);
    // main wheels and chocks
    const float wx = X(-1.78f), wy = Y(4.4f * s);
    rrect(wx - 17, wy - 14, 34, 11, 4, p.text); rrect(wx - 17, wy + 3, 34, 11, 4, p.text);
    if (chocks_on()) { rrect(wx - 28, wy - 15, 8, 30, 2, p.warn); rrect(wx + 20, wy - 15, 8, 30, 2, p.warn); }
    if (area(wx - 40, i ? 90 : 432, 80, 38, "map:chocks")) chocks_set(!chocks_on());
  }
  // ground power carts
  for (int k = 0; k < 2; k++) {      // DC unit at the left forward fuselage, AC unit at the right nacelle
    const bool g = gpu_on(k); const float x = k ? 930.f : 64.f, y = k ? 90.f : 404.f, h = k ? 42.f : 50.f;
    if (g && !k) { line(204, 429, 262, 429, p.ok, 4); line(262, 429, 262, 331, p.ok, 4); }
    if (g && k) line(880, 109, 930, 109, p.ok, 4);
    rrect(x, y, 140, h, 8, g ? p.ok : p.card2); if (!g) rframe(x, y, 140, h, 8, p.line, 1.5f);
    text(x + 70, y + h / 2 + 7, k ? g ? "AC GPU on" : "AC GPU off" : g ? "DC GPU on" : "DC GPU off", 21, g ? Col{1, 1, 1, 1} : p.text, C, g);
    if (area(x, y - 4, 140, h + 8, k ? "map:gpu:ac" : "map:gpu")) gpu_set(k, !g);
  }
  // air unit at the right side of the tail: conditioned air behind the packs, held shut by the air of a pack
  {
    const bool g = GAIR.conn, shut = g && S.ai.packs, can = g || stopped_on_ground(); const float x = 1176, y = 90, w = 146, h = 42;
    if (g) line(X(-12.67f), y + h, X(-12.67f), Y(-0.78f), shut ? p.warn : p.ok, 5);
    rrect(x, y, w, h, 8, g ? p.ok : p.card2); if (!g) rframe(x, y, w, h, 8, p.line, 1.5f);
    text(x + w / 2, y + h / 2 + 7, g ? "Air unit on" : "Air unit off", 21, g ? Col{1, 1, 1, 1} : can ? p.text : p.sub, C, g);
    if (shut) text(X(-12.67f) - 12, y + h + 26, "PACKS off", 18, p.warn, R, true); else if (g) textf(X(-12.67f) - 12, y + h + 26, 18, p.sub, R, "%.0f C", GAIR.supply);
    if (area(x, y - 4, w, h + 8, "map:air")) {
      if (!can) toast(T_WARN, "Air unit: only with the aircraft stopped on the ground");
      else {
        GAIR.conn = !g; lset("DH8D_GND_AIR", g ? 0 : 1);
        if (g) toast(T_INFO, "Air unit removed"); else if (S.ai.packs) toast(T_WARN, "Air unit connected: select both PACKS off to let it in"); else toast(T_INFO, "Air unit connected");
      }
    }
  }
  // tug
  const bool own = TUG.state != 0, tug = own || gsx_pushing();
  if (tug) line(136, CY, X(ZN) + 4, CY, p.warn, 5);
  rrect(58, CY - 27, 80, 54, 8, tug ? p.warn : p.card2); if (!tug) rframe(58, CY - 27, 80, 54, 8, p.line, 1.5f);
  text(98, CY + 7, "Tug", 21, tug ? Col{0, 0, 0, 1} : p.text, C, tug);
  if (own && std::fabs(TUG.v) > 0.05) { const float d = TUG.v < 0 ? 1.f : -1.f; tri(98 + 26 * d, CY - 44, 98 - 10 * d, CY - 56, 98 - 10 * d, CY - 32, p.warn); }
  if (area(56, CY - 32, 84, 64, "map:tug")) act = 1;
  return act;
}

int draw() {
  const Pal &p = P();
  card(40, 84, 1456, 390);
  text(64, 124, "Aircraft", 29, p.text, L, true);
  clip(42, 86, 1452, 386);
  airframe(); load();
  const int act = equipment();
  unclip();
  doors();
  int nopen = 0; for (int i = 0; i < N_DOORS; i++) nopen += door_pos(i) > 0.02 || door_failed(i);
  if (gsx_active()) {
    const char *s = gsx_pushing() ? "pushback" : gsx_state(0) == 5 ? "boarding" : gsx_state(1) == 5 ? "deboarding" : gsx_state(2) == 5 ? "refuelling" : gsx_state(0) == 4 || gsx_state(1) == 4 || gsx_state(2) == 4 || gsx_state(3) == 4 ? "on the way" : "connected";
    textf(200, 116, 21, p.ok, L, "Ground services add-on: %s", s);
  }
  textf(1300, 456, 20, nopen ? p.warn : p.sub, R, nopen ? "%d not closed. Tap to open or close" : "All closed. Tap to open or close", nopen);
  return act;
}
}  // namespace acmap
int draw_ac_map() { return acmap::draw(); }
}  // namespace efb
}  // namespace dh8d
