// dh8d-fs EGPWS + the single aural voice channel.
// Modes: 1 excessive descent rate (SINK RATE / PULL UP), 2 excessive terrain closure (TERRAIN TERRAIN / PULL UP; 2A, or 2B with landing flaps, GPWS
// FLAP OVRD, on an ILS, in the first 60 s after takeoff or close to the airport), 3 altitude loss after takeoff (DON'T SINK), 4 insufficient terrain
// clearance (4A TOO LOW GEAR / TERRAIN, 4B TOO LOW FLAPS / TERRAIN, 4C after takeoff), 5 below glideslope (GLIDESLOPE soft / hard, BELOW G/S cancel),
// 6 minimums, bank angle, altitude callouts. Enhanced functions on the own terrain database (gfx/terr_db): terrain look-ahead alerting (CAUTION
// TERRAIN / TERRAIN PULL UP, W2.terr_caution / terr_warning = MFD pop-up + auto-range + alert patch) and the terrain clearance floor (TOO LOW
// TERRAIN). TERRAIN INHIBIT stops only those two, the basic modes 1..6 stay. GPWS FLAP OVRD, LANDING FLAP selector.
// The look-ahead and the floor use the real runways (nav data) and the runway just used for take-off; the required clearance grows from 0 at the
// runway, no look-ahead on the vertical speed of the lift-off itself. Every alert is logged when it starts ("dh8d: GPWS ...").
// Lights: PULL UP / GPWS with modes 1..4 and the look-ahead, BELOW G/S with mode 5, none with mode 6.
// Voice: one clip at a time in message priority order; L:DH8D_AUR_VOICE = clip id, L:DH8D_AUR_VOICE_SEQ += 1 per start. The stick shaker keeps the
// EGPWS voices quiet, its lights stay.
#include "dh8d.h"
#include "keep.h"
#include "pwr.h"
#include "sys.h"   // lamp2 (FLAP 35 APPROACH lower legend STEEP)
#include "sound_vo.gen.h"
#include "../gfx/terr_db.h"
#include "../sys/avx/navdb.h"
#include "afcs.h"
#include <initializer_list>
#include <string>
#include <utility>

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static double steep_btn = 0; static double steep_btn_t = -1; static bool steep_sel = false; static bool steep_was35 = false;

static AV a_gear{"GEAR HANDLE POSITION", "bool", 0}, a_flaps{"FLAPS HANDLE INDEX", "number", 0};
static AV a_hasgs{"NAV HAS GLIDE SLOPE", "bool", 1}, a_gsi{"NAV GSI", "number", 1};
static AV a_hasloc{"NAV HAS LOCALIZER", "bool", 1}, a_cdi{"NAV CDI", "number", 1};
static AV a_lat{"PLANE LATITUDE", "degrees", 0}, a_lon{"PLANE LONGITUDE", "degrees", 0}, a_galt{"PLANE ALTITUDE", "feet", 0};
static AV a_trk_t{"GPS GROUND TRUE TRACK", "degrees", 0}, a_hdg_t{"PLANE HEADING DEGREES TRUE", "degrees", 0};
static int lv_inh = -1, lv_fovr = -1, lv_lflap = -1, lv_voice = -1, lv_seq = -1, lv_pub[6];
static int lv_dh[2] = {-1, -1}, lv_minsel[2] = {-1, -1}, lv_tad = -1, lv_tad_av = -1, lv_tcf = -1, lv_gdh = -1;
static int lv_apt_ovr = -1, lv_apt_lat = -1, lv_apt_lon = -1, lv_apt_elev = -1, lv_apt_lat2 = -1, lv_apt_lon2 = -1;
static double prev_inh = 0, prev_fovr = 0;
static bool steep_on = false, fovr_quiet = false;              // steep approach selected (FLAP 35 APPROACH switchlight, option installed)
static int lv_gfail = -1;   // L:DH8D_FAIL_GPWS (EGPWS computer failed -> no alerts, CWP GPWS caution in warn.cpp)
static const double D2R = 3.14159265358979323846 / 180.0;

// ---- voice arbiter ---------------------------------------------------------------------------------------------------
static double pend[AU_COUNT];
static int cur = 0; static double cur_end = 0, seq = 0;
// clip lengths (s) + 0.2 s pause, from the generated clip table (sound_vo.gen.h); these values only stand in for a
// clip missing from it.
static float DUR[AU_COUNT] = {0,
  1.6f, 2.2f, 1.7f, 1.6f, 1.6f, 1.6f,                  // PULL UP .. TOO LOW TERRAIN
  1.6f, 1.0f, 1.0f, 1.8f, 1.0f, 0.7f, 0.7f, 0.7f, 0.7f, 0.7f,   // callouts
  1.6f, 1.6f, 1.6f, 1.2f, 1.3f, 1.3f, 1.4f,            // TOO LOW GEAR .. BANK ANGLE
  2.0f, 3.2f, 2.2f, 3.4f, 3.0f, 3.2f, 2.6f, 2.8f, 2.8f, 2.0f, 2.4f, 3.4f, 1.6f,   // RA
  1.6f, 1.6f, 1.6f, 4.0f, 2.0f, 2.5f, 1.55f};
// EGPWS aural message priority, then TCAS (GPWS alerts take priority over RAs), then the GPWS self test. RANK[id] = position, lower = higher priority.
static const int ORDER[] = {AU_PULL_UP, AU_PULL_UP_T, AU_TERRAIN_TERRAIN, AU_TERRAIN_PULL_UP, AU_OBSTACLE_PULL_UP,
  AU_CAUTION_TERRAIN, AU_CAUTION_OBSTACLE, AU_TOO_LOW_TERRAIN, AU_MINIMUMS, AU_CO_2500, AU_CO_1000, AU_CO_500, AU_CO_100,
  AU_CO_400, AU_CO_300, AU_CO_200, AU_CO_ONE_HUNDRED, AU_CO_50, AU_CO_40, AU_CO_30, AU_CO_20, AU_CO_10, AU_TOO_LOW_GEAR, AU_TOO_LOW_FLAPS, AU_SINK_RATE, AU_DONT_SINK, AU_GLIDESLOPE,
  AU_GLIDESLOPE_SOFT, AU_CO_APPR_MIN, AU_BANK_ANGLE,
  AU_CLIMB, AU_CLIMB_CROSSING, AU_DESCEND, AU_DESCEND_CROSSING, AU_INCREASE_CLIMB, AU_INCREASE_DESCENT, AU_CLIMB_NOW,
  AU_DESCEND_NOW, AU_ADJUST_VS, AU_MONITOR_VS, AU_MAINTAIN_VS, AU_MAINTAIN_VS_CROSSING, AU_CLEAR_OF_CONFLICT, AU_TRAFFIC,
  AU_TCAS_TEST_OK, AU_TCAS_TEST_FAIL, AU_GPWS_TEST};
static int RANK[AU_COUNT], BY_RANK[AU_COUNT];
static const double TEST_VOICE = 60.95;   // s after the press: end of the last call of the GPWS test
static bool low_call(int a) { return a == AU_CO_50 || a == AU_CO_40 || a == AU_CO_30 || a == AU_CO_20 || a == AU_CO_10; }      // they follow each other closely
static void arbiter_init() {
  for (int i = 0; i < AU_COUNT; i++) RANK[i] = 1000 + i;
  int n = 0;
  for (int id : ORDER) if (id > 0 && id < AU_COUNT && RANK[id] >= 1000) RANK[id] = ++n;
  for (int i = 1; i < AU_COUNT; i++) if (RANK[i] >= 1000) RANK[i] = ++n;   // anything new in the enum: after the list
  for (int i = 1; i < AU_COUNT; i++) BY_RANK[RANK[i]] = i;
  for (const auto &c : sndgen::kVoice) if (c.au > 0 && c.au < AU_COUNT && c.sec > 0) DUR[c.au] = c.sec + (low_call(c.au) ? 0.03f : 0.2f);
  DUR[AU_GPWS_TEST] = (float)TEST_VOICE;
}
void aural(int id, double hold) { if (id > 0 && id < AU_COUNT) pend[id] = std::fmax(pend[id], now() + hold); }
static void arbiter() {
  const double tn = now();
  { static int w1 = -1, w2 = -1; if (w1 < 0) { w1 = lv("DH8D_FAIL_WTG1"); w2 = lv("DH8D_FAIL_WTG2"); }
    if ((lvg(w1) > 0.5 && lvg(w2) > 0.5) || state_loading()) {
      for (int i = 0; i < AU_COUNT; i++) pend[i] = 0;
      if (cur) { cur = 0; lvs(lv_voice, 0); }
      W2.voice = 0; return;
    } }
  int best = 0; const bool quiet = W2.shaker && !S.on_ground;   // stall warning first: no EGPWS voice starts
  for (int r = quiet ? RANK[AU_BANK_ANGLE] + 1 : 1; r < AU_COUNT; r++) { const int i = BY_RANK[r]; if (i > 0 && pend[i] > tn) { best = i; break; } }
  const bool busy = cur && tn < cur_end;
  // PULL UP / terrain warnings interrupt anything of lower priority at once; the rest waits for the clip to end
  if (best && (!busy || (RANK[best] <= RANK[AU_OBSTACLE_PULL_UP] && RANK[best] < RANK[cur]))) {
    cur = best; cur_end = tn + DUR[best]; pend[best] = 0; seq += 1;
    lvs(lv_voice, cur); lvs(lv_seq, seq);
  } else if (!busy && cur) { cur = 0; lvs(lv_voice, 0); }
  W2.voice = cur;
}

enum { RK_ARP, RK_RWY, RK_DEP };
struct Ref { int kind = RK_ARP; double la1 = 0, lo1 = 0, la2 = 0, lo2 = 0, e1 = 0, e2 = 0; char id[8] = "", rw[8] = ""; };
static const int NCAND = 6, NREF = 16, APT_MAX = 40;
static const double RWY_MIN_NM = 3280 / 6076.1, ARP_R = 0.75;   // 3500 ft less a displaced threshold; half a 9100 ft runway
struct Cand { char id[8] = ""; double lat = 0, lon = 0, elev_ft = 0, d = 1e9; };
static Cand CA[NCAND]; static int n_ca = 0;
static Ref RF[NREF]; static int n_rf = 0;
static Ref dep; static bool dep_have = false, dep_roll = false;
struct Near { bool ok = false; double d = 1e9, elev_ft = 0, d_ctr = 1e9, half = 0; int i = -1; };   // nearest runway
static Near apt;

static double dist_nm(double la1, double lo1, double la2, double lo2) {   // flat earth, fine inside ~60 NM
  const double dn = (la2 - la1) * 60, de = std::remainder(lo2 - lo1, 360.0) * 60 * std::cos(0.5 * (la1 + la2) * D2R);
  return std::sqrt(dn * dn + de * de);
}
const char *near_airport(double *nm) {      // the closest airport of the last search; one with a four-letter code within 3 NM of it comes before a private strip
  int b = -1, w = -1;
  auto icao = [](const char *s) { int n = 0; for (; s[n]; n++) if (s[n] < 'A' || s[n] > 'Z') return false; return n == 4; };
  for (int c = 0; c < n_ca; c++) { if (b < 0 || CA[c].d < CA[b].d) b = c; if (icao(CA[c].id) && (w < 0 || CA[c].d < CA[w].d)) w = c; }
  if (w >= 0 && CA[w].d < CA[b].d + 3) b = w;
  if (nm) *nm = b < 0 ? 1e9 : CA[b].d;
  return b < 0 ? "" : CA[b].id;
}
static double bias_of(int kind) { return kind == RK_RWY ? 0.5 : kind == RK_DEP ? 1.0 : 0.75; }
// runway segments in NM east / north of an origin; distance of a point from the runway, field elevation at that place
struct Seg { double x1, y1, dx, dy, l2, e1, e2, r, bias; };
static Seg seg_of(const Ref &r, double la, double lo) {
  const double k = 60 * std::cos(la * D2R);
  Seg s; s.x1 = std::remainder(r.lo1 - lo, 360.0) * k; s.y1 = (r.la1 - la) * 60;
  s.dx = std::remainder(r.lo2 - r.lo1, 360.0) * k; s.dy = (r.la2 - r.la1) * 60; s.l2 = s.dx * s.dx + s.dy * s.dy;
  s.e1 = r.e1; s.e2 = r.e2; s.r = r.kind == RK_ARP ? ARP_R : 0; s.bias = bias_of(r.kind);
  return s;
}
static double seg_dist(const Seg &s, double x, double y, double *elev) {
  const double f = s.l2 > 1e-9 ? clamp(((x - s.x1) * s.dx + (y - s.y1) * s.dy) / s.l2, 0, 1) : 0;
  *elev = s.e1 + (s.e2 - s.e1) * f;
  return std::fmax(0, std::hypot(x - s.x1 - f * s.dx, y - s.y1 - f * s.dy) - s.r);
}
static void add_ref(const Ref &r) { if (n_rf < NREF) RF[n_rf++] = r; }

static void build_refs(bool low) {
  namespace navdb = dh8::avx::navdb;
  static char asked[APT_MAX][8]; static int n_asked = 0, waiting = -1;
  n_rf = 0;
  if (lvg(lv_apt_ovr) > 0.5) {
    Ref r; r.la1 = r.la2 = lvg(lv_apt_lat); r.lo1 = r.lo2 = lvg(lv_apt_lon); r.e1 = r.e2 = lvg(lv_apt_elev);
    if (lvg(lv_apt_ovr) > 1.5) { r.kind = RK_RWY; r.la2 = lvg(lv_apt_lat2); r.lo2 = lvg(lv_apt_lon2); }   // 2: a runway from there to _LAT2 / _LON2
    std::snprintf(r.id, sizeof r.id, "TEST"); add_ref(r); return;
  }
  if (dep_have) add_ref(dep);
  if (waiting >= 0) { navdb::CifpState st; navdb::cifp(asked[waiting], &st); if (st != navdb::CIFP_PENDING) waiting = -1; }
  int arps = 0;
  for (int c = 0; c < n_ca; c++) {
    const Cand &a = CA[c];
    int k = -1; for (int i = 0; i < n_asked; i++) if (!std::strcmp(asked[i], a.id)) { k = i; break; }
    if (k < 0 && low && a.d < 12 && waiting < 0 && n_asked < APT_MAX && a.id[0]) {
      std::snprintf(asked[n_asked], sizeof asked[0], "%s", a.id); k = waiting = n_asked++;
    }
    const navdb::Cifp *P = nullptr;
    if (k >= 0) { navdb::CifpState st; P = navdb::cifp(a.id, &st); }
    if (P) {
      for (int i = 0; i < P->n_rwy; i++) {
        const navdb::CifpRwy &w = P->rwy[i];
        const int num = std::atoi(w.id + 2);
        if (num < 1 || num > 18) continue;                    // each runway once, from its low-numbered end
        const char sd = w.id[4], os = sd == 'L' ? 'R' : sd == 'R' ? 'L' : sd;
        char op[8]; std::snprintf(op, sizeof op, os ? "RW%02d%c" : "RW%02d", num + 18, os);
        for (int j = 0; j < P->n_rwy; j++) {
          const navdb::CifpRwy &o = P->rwy[j];
          if (std::strcmp(o.id, op) || dist_nm(w.lat, w.lon, o.lat, o.lon) < RWY_MIN_NM) continue;
          Ref r; r.kind = RK_RWY; r.la1 = w.lat; r.lo1 = w.lon; r.la2 = o.lat; r.lo2 = o.lon; r.e1 = w.elev; r.e2 = o.elev;
          std::snprintf(r.id, sizeof r.id, "%s", a.id); std::snprintf(r.rw, sizeof r.rw, "%s", w.id + 2);
          add_ref(r); break;
        }
      }
    } else if (arps < 2) {
      Ref r; r.la1 = r.la2 = a.lat; r.lo1 = r.lo2 = a.lon; r.e1 = r.e2 = a.elev_ft; std::snprintf(r.id, sizeof r.id, "%s", a.id);
      add_ref(r); arps++;
    }
  }
}
static void apt_scan(double la, double lo) {
  namespace navdb = dh8::avx::navdb;
  static int next = -1, n_c = 0; static double sla = 0, slo = 0; static int ci[NCAND]; static double cd[NCAND];
  if (!navdb::xplm_ready()) { n_ca = 0; return; }
  const int a0 = navdb::first_of_type(navdb::T_AIRPORT), a1 = navdb::last_of_type(navdb::T_AIRPORT);
  if (a0 < 0 || a1 < a0) { n_ca = 0; return; }
  if (next < a0 || next > a1) { next = a0; sla = la; slo = lo; n_c = 0; }
  const double kc = std::cos(sla * D2R);
  for (int n = 0; n < 2000 && next <= a1; n++, next++) {
    const navdb::Rec *r = navdb::rec(next);
    if (!r || !(r->type & navdb::T_AIRPORT)) continue;
    const double dn = r->lat - sla, de = std::remainder(r->lon - slo, 360.0) * kc, d = dn * dn + de * de;
    if (d >= 1.0 || (n_c == NCAND && d >= cd[NCAND - 1])) continue;   // within ~60 NM
    int k = n_c < NCAND ? n_c++ : NCAND - 1;
    for (; k > 0 && cd[k - 1] > d; k--) { cd[k] = cd[k - 1]; ci[k] = ci[k - 1]; }
    cd[k] = d; ci[k] = next;
  }
  if (next > a1) {
    n_ca = 0;
    for (int k = 0; k < n_c; k++) if (const navdb::Rec *r = navdb::rec(ci[k])) {
      Cand &c = CA[n_ca++]; std::snprintf(c.id, sizeof c.id, "%s", r->id); c.lat = r->lat; c.lon = r->lon;
      c.elev_ft = r->elev_m * 3.28084; c.d = std::sqrt(cd[k]) * 60;
    }
    next = a0 - 1;
  }
}
// the runway in use, from the ground roll
static void dep_track(double la, double lo, double alt, double gs, bool ground) {
  static double pla = 1e9, plo = 0; static bool was = false;
  if (pla < 1e8 && dist_nm(la, lo, pla, plo) > 1) dep_roll = false;   // moved to another place
  pla = la; plo = lo;
  if (ground) {
    if (gs < 40) dep_roll = false;
    else {
      if (!dep_roll) { dep_roll = true; dep = Ref(); dep.kind = RK_DEP; dep.la1 = la; dep.lo1 = lo; dep.e1 = alt; std::snprintf(dep.id, sizeof dep.id, "ROLL"); }
      dep.la2 = la; dep.lo2 = lo; dep.e2 = alt; dep_have = true;
    }
  } else if (was && dep_roll) {   // lift-off: the rest of the runway lies ahead
    const double l = dist_nm(dep.la1, dep.lo1, dep.la2, dep.lo2);
    if (l > 0.05) { const double f = 0.5 / l; dep.la2 += (dep.la2 - dep.la1) * f; dep.lo2 += (dep.lo2 - dep.lo1) * f; }
    dep_roll = false;
  }
  was = ground;
}
// nearest runway of the aircraft, within 60 NM (the take-off roll: 20 NM, after that it says nothing about the area)
static void nearest_ref(double la, double lo) {
  apt = Near();
  for (int i = 0; i < n_rf; i++) {
    const Seg s = seg_of(RF[i], la, lo); double e = 0; const double d = seg_dist(s, 0, 0, &e);
    if (d > (RF[i].kind == RK_DEP ? 20 : 60) || (apt.ok && d >= apt.d)) continue;
    apt.ok = true; apt.i = i; apt.d = d; apt.elev_ft = e; apt.half = RF[i].kind == RK_ARP ? ARP_R : 0.5 * std::sqrt(s.l2);
    apt.d_ctr = std::hypot(s.x1 + 0.5 * s.dx, s.y1 + 0.5 * s.dy);
  }
}

// The runway under the nose wheels, from the runway ends of the nav data (used by the sound of the roll): 1 on it and rolling along it, off_m = the
// nose gear's distance from its axis; 2 on it but across; 0 on none of the known runways; -1 no runway data here (not loaded yet, or a short strip)
int rwy_axis(double *off_m) {
  const double la = a_lat.get(), lo = a_lon.get(), h = a_hdg_t.get() * D2R, NX = 12.6 / 1852;   // nose gear 12.6 m ahead of the datum
  int r = -1; *off_m = 0;
  for (int i = 0; i < n_rf; i++) if (RF[i].kind == RK_RWY) {
    const Seg s = seg_of(RF[i], la, lo); const double l = std::sqrt(s.l2); if (l < 0.1) continue;
    const double ux = s.dx / l, uy = s.dy / l, px = NX * std::sin(h) - s.x1, py = NX * std::cos(h) - s.y1, a = px * ux + py * uy, c = (px * uy - py * ux) * 1852;
    if (a > -3 && a < l + 3 && r < 0) r = 0;
    if (a < -0.03 || a > l + 0.03 || std::fabs(c) > 30) continue;
    if (std::fabs(std::sin(h) * ux + std::cos(h) * uy) > 0.9) { *off_m = std::fabs(c); return 1; }
    r = 2;
  }
  return r;
}

// ---- terrain look-ahead (TAD) ---------------------------------------------------------------------------------------
// Caution / warning "ribbons" project down (required terrain clearance), forward along the flight path angle and track (curved when turning), width
// 1/4 NM growing +-3 deg (more when turning). Caution typically 60 s ahead, warning 30 s / 4 NM (later at ~300 kt or more: 60 s / 8 NM). The look-down
// clearance by phase (estimates): enroute 700 / 500 ft level / descending, terminal 15 NM 350 / 300, approach 5 NM 150 / 100, departure 100; the
// warning ribbon uses half of it. Both depend on the height over the nearest runway and the distance to it, so that taking off and landing give no
// alerts: the required clearance starts at 0 near the runway end and grows 100 ft per NM, and terrain up to a cut-off height over the runway elevation
// counts as level with the runway (the 1 NM grid smears the surroundings into it): 400 ft within 2 NM of the runway, less further out, none from
// 5 NM (estimate). A path that comes down short of the runway or sinks back after lift-off is still a conflict. The 1 NM grid reads valley floors too
// high, taken as up to 0.4 x the relief between the grid points, 600 ft at most (estimate). Where the radio altimeter shows it over 80 ft too high
// under the aircraft (in.db_high = 2.5 x the excess), up to that much is taken off within 10 NM of a runway, fading out by 15 NM; over flat ground it
// is nothing. A descent towards a runway within 5 NM ends the look-ahead at the runway (the final visual segment), and in any case where the path
// comes within the envelope bias of a runway below 500 ft over it (landing); over the runway zone it ends where the path leaves it again.
// Descending to a runway with the gear down, terrain no higher than the runway is looked at to x_low only: 0.5 NM + 1/4 of the distance to the runway,
// at least 1.2 x the warning distance. Terrain 100 .. 300 ft over the runway fades to the full 60 s, terrain above that has them. (estimates)
// In a descent the crew must be able to level off with a lead of 20 % of the vertical speed at 1000 ft over the terrain enroute, 500 ft in the terminal
// area and 250 ft on final without any alert, so terrain further below the aircraft than that is no conflict yet. The lowest height for the warning
// (level at 500 / 300 / 100 ft after 3 / 1 / 1 s and 0.25 g): here it comes at 40 % of the way between the two (estimate), so that the caution goes first.
struct TadIn { double lat, lon, alt, gs, trk, rate, vs, rtc, d_c, d_w, x_cap, zone_end, db_high, x_low, e_rwy, h_max, h_warn; };
struct TadHit { double clr = 1e9, need = 0, x = 0, elev = 0; };   // smallest margin found (log)
static TadHit HIT;
static int tad_eval(const TadIn &in) {
  namespace terr = dh8::terr;
  const double gs = std::fmax(in.gs, 60);
  const double tan_fpa = std::tan(clamp(std::atan2(in.vs, gs * 101.27), -15 * D2R, 4 * D2R));
  const double rate = clamp(in.rate, -6, 6), turn_per_nm = rate / gs * 3600;   // deg per NM along the path
  const double spread = std::tan((3 + std::fmin(std::fabs(rate) * 2, 6)) * D2R);
  const double xmax = std::fmin(in.d_c, in.x_cap), step = 0.2, kl = 1.0 / (60 * std::fmax(0.05, std::cos(in.lat * D2R)));
  Seg sg[NREF]; int ns = 0;
  for (int i = 0; i < n_rf; i++) { sg[ns] = seg_of(RF[i], in.lat, in.lon); double e; if (seg_dist(sg[ns], 0, 0, &e) < 20) ns++; }
  double px = 0, py = 0, h = in.trk, turned = 0;   // path point, NM east / north of the aircraft
  int worst = 0;
  HIT = TadHit();
  for (double x = step; x <= xmax + 1e-6; x += step) {
    if (std::fabs(turned) < 60) { h += turn_per_nm * step; turned += turn_per_nm * step; }
    const double ch = std::cos(h * D2R), sh = std::sin(h * D2R);
    py += ch * step; px += sh * step;
    if (in.zone_end > 0) { double dz = 1e9, e; for (int i = 0; i < ns; i++) dz = std::fmin(dz, seg_dist(sg[i], px, py, &e)); if (dz > in.zone_end) break; }
    const double path = in.alt + tan_fpa * x * 6076.1;
    if (tan_fpa < 0) {   // descending into the runway zone: a landing
      bool ldg = false;
      for (int i = 0; i < ns && !ldg; i++) { double e = 0; ldg = seg_dist(sg[i], px, py, &e) < sg[i].bias && path < e + 500; }
      if (ldg) break;
    }
    const double half = 0.125 + x * spread;
    const int nl = x > 1.5 ? 2 : 1;
    for (int k = -nl; k <= nl; k++) {
      const double off = half * k / nl, sx = px + ch * off, sy = py - sh * off;
      double em = 0, rel = 0;
      if (terr::lookup(in.lat + sy / 60, in.lon + sx * kl, &em, nullptr, &rel) != terr::T_OK) continue;   // pending block: next evaluation
      double tf = em * 3.28084, dmin = 1e9;
      for (int i = 0; i < ns; i++) { double e = 0; dmin = std::fmin(dmin, seg_dist(sg[i], sx, sy, &e)); }
      if (in.db_high > 0 && dmin < 15) tf -= std::fmin(std::fmin(600, 0.4 * rel * 3.28084), in.db_high) * clamp((15 - dmin) / 5, 0, 1);
      double need = in.rtc;
      for (int i = 0; i < ns; i++) {
        double e = 0; const double d = seg_dist(sg[i], sx, sy, &e);
        if (d < 5 && tf > e && tf <= e + 400 * clamp((5 - d) / 3, 0, 1)) tf = e;
        need = std::fmin(need, 100 * std::fmax(0, d - sg[i].bias));
      }
      if (x > in.x_low + std::fmax(0, in.d_c - in.x_low) * clamp((tf - in.e_rwy - 100) / 200, 0, 1) + 1e-6) continue;
      if (in.alt - tf > in.h_max) continue;
      const double clr = path - tf;
      if (clr - need < HIT.clr - HIT.need) { HIT.clr = clr; HIT.need = need; HIT.x = x; HIT.elev = tf; }
      if (clr < need * 0.5 && x <= in.d_w && in.alt - tf <= in.h_warn) return 2;
      if (clr < need) worst = 1;
    }
  }
  return worst;
}
struct Tad { int raw = 0, level = 0, c_n = 0; double next_eval = 0, clear_t = 0, c_on = 0, w_on = 0, trk_prev = -1, rate = 0, vs = 0; };
static Tad TA;

// TCF: RA floor over the distance from the centre of the nearest runway, less half its length and
// the envelope bias factor. 0 -> 400 ft over 4 NM, 400 ft to 12 NM, 700 ft from 15 NM.
static double tcf_floor(const Near &n) {
  const double x = n.d_ctr - n.half - bias_of(n.i >= 0 ? RF[n.i].kind : RK_ARP);
  return x <= 0 ? 0 : x < 4 ? 100 * x : x < 12 ? 400 : x < 15 ? 400 + 100 * (x - 12) : 700;
}

// ---- EGPWS ------------------------------------------------------------------------------------------------------------
static double ra_prev = -1, closure = 0, alt_ref = 0, t_air = 0, t_gnd = 0;
static bool to_phase = false, to_ga = false, gs_cancel = false;   // a flight started in the air is not a take-off; to_ga: entered by a go-around
static double ra_f = 0, ra_peak = 0, t_high = 0;   // RA with a 3 s filter, its peak since the take-off / go-around, time above 925 ft
static bool was_low = false; static double t_climb = 0, t_m2 = 0;
static double test_end = -1e9, co_last = 1e9;
enum { CO_N = 14 };
static bool co_armed[CO_N];
static bool m2_latch = false; static double m2_alt = 0, m2_t = 0;
// Repetition of the alert voices: at once at the penetration, then again after a pause as long as the condition lasts (3 s; GLIDESLOPE: shorter the
// lower the aircraft). The lights stay on in between. A condition that has been gone for 2 s is a new penetration (estimate: noise at the boundary).
struct Dec { double last = -1e9, seen = -1e9; };
static Dec D_SINK, D_DONT, D_GEAR, D_FLAPS, D_TERR, D_TT, D_GS, D_BANK;
static double sink_due = -1;
static bool again(Dec &d, int au, double pause) {
  const double tn = now(), gone = tn - d.seen;
  d.seen = tn;
  if (gone >= 0 && gone < 2 && tn - d.last < DUR[au] + pause) return false;
  d.last = tn; return true;
}
static bool tcf_in = false; static double tcf_ref = 0;

// ---- log: one line when an alert starts (again after 5 s without it), at most 400 per session ---------------------------
enum { SRC_TAD = 7, SRC_TCF = 8 };
struct LogCtx { double ra, alt, vs, ias, gs, galt; bool gear_dn; int flap; double t_air; };
static LogCtx LC;
static const char *au_name(int a) {
  switch (a) {
    case AU_PULL_UP: case AU_PULL_UP_T: return "PULL UP"; case AU_TERRAIN_TERRAIN: return "TERRAIN TERRAIN"; case AU_TERRAIN_PULL_UP: return "TERRAIN PULL UP";
    case AU_CAUTION_TERRAIN: return "CAUTION TERRAIN"; case AU_TOO_LOW_TERRAIN: return "TOO LOW TERRAIN"; case AU_TOO_LOW_GEAR: return "TOO LOW GEAR";
    case AU_TOO_LOW_FLAPS: return "TOO LOW FLAPS"; case AU_SINK_RATE: return "SINK RATE"; case AU_DONT_SINK: return "DONT SINK";
    case AU_GLIDESLOPE: return "GLIDESLOPE"; case AU_GLIDESLOPE_SOFT: return "GLIDESLOPE (soft)"; case AU_BANK_ANGLE: return "BANK ANGLE";
  }
  return "ALERT";
}
static void alert_log(int au, int src) {
  static double last[AU_COUNT][9]; static bool first = true; static int n = 0;
  if (first) { first = false; for (auto &r : last) for (double &x : r) x = -1e9; }
  if (au <= 0 || au >= AU_COUNT || src < 0 || src > 8) return;
  const double tn = now(), was = last[au][src];
  last[au][src] = tn;
  if (tn - was < 5 || n >= 400) return;
  n++;
  static const char *SN[9] = {"", "mode 1", "mode 2", "mode 3", "mode 4", "mode 5", "mode 6", "look-ahead", "clearance floor"};
  char mg[96] = "terrain margin n/a", rf[96] = "no runway reference";
  if (HIT.clr < 1e8) std::snprintf(mg, sizeof mg, "terrain margin %.0f ft (needs %.0f) %.1f NM ahead, terrain %.0f ft", HIT.clr, HIT.need, HIT.x, HIT.elev);
  if (apt.ok && apt.i >= 0 && apt.i < n_rf) {
    const Ref &r = RF[apt.i];
    std::snprintf(rf, sizeof rf, "ref %s%s%s %.1f NM, elev %.0f ft", r.kind == RK_RWY ? "runway " : r.kind == RK_DEP ? "own ground roll" : "airport ",
                  r.kind == RK_DEP ? "" : r.id, r.kind == RK_RWY ? (std::string("/") + r.rw).c_str() : "", apt.d, apt.elev_ft);
  }
  dh8::log("dh8d: GPWS %s (%s%s): RA %.0f ft, baro %.0f ft, true %.0f ft, VS %.0f fpm, IAS %.0f kt, GS %.0f kt, gear %s, flap %d, %.0f s after lift-off, closure %.0f fpm; %s; %s",
            au_name(au), SN[src], src == 4 && to_phase ? "C" : "", LC.ra, LC.alt, LC.galt, LC.vs, LC.ias, LC.gs, LC.gear_dn ? "down" : "up", LC.flap, LC.t_air, closure, mg, rf);
}

static void init() {
  lv_inh = lv("DH8D_TERR_INHIBIT"); lv_fovr = lv("DH8D_GPWS_FLAP_OVRD"); lv_lflap = lv("DH8D_GPWS_LDG_FLAP");
  lv_gfail = lv("DH8D_FAIL_GPWS");
  lv_voice = lv("DH8D_AUR_VOICE"); lv_seq = lv("DH8D_AUR_VOICE_SEQ");
  const char *pub[6] = {"DH8D_GPWS_WARN", "DH8D_GPWS_CAUT", "DH8D_GPWS_BELOW_GS", "DH8D_GPWS_TERR_INH", "DH8D_GPWS_MODE", "DH8D_GPWS_FLAP_OVRD_ON"};
  for (int i = 0; i < 6; i++) lv_pub[i] = lv(pub[i]);
  lv_dh[0] = lv("DH8D_DH1"); lv_dh[1] = lv("DH8D_DH2"); lv_minsel[0] = lv("DH8D_ICP1_MINSEL"); lv_minsel[1] = lv("DH8D_ICP2_MINSEL");
  lv_tad = lv("DH8D_GPWS_TAD"); lv_tad_av = lv("DH8D_GPWS_TAD_AVAIL"); lv_tcf = lv("DH8D_GPWS_TCF"); lv_gdh = lv("DH8D_GPWS_DH");
  lv_apt_ovr = lv("DH8D_TEST_APT"); lv_apt_lat = lv("DH8D_TEST_APT_LAT"); lv_apt_lon = lv("DH8D_TEST_APT_LON"); lv_apt_elev = lv("DH8D_TEST_APT_ELEV"); lv_apt_lat2 = lv("DH8D_TEST_APT_LAT2"); lv_apt_lon2 = lv("DH8D_TEST_APT_LON2");
  arbiter_init();
  int st; dh8::terr::index_state(&st);   // start reading the terrain index
}

static double lerp(double x, double x0, double y0, double x1, double y1) { return y0 + (y1 - y0) * clamp((x - x0) / (x1 - x0), 0, 1); }

static void update() {
  const double t = dt();
  const bool dc = eqp(EQ_GPWS) && lvg(lv_gfail) < 0.5;   // own breaker, L MAIN
  W2.gpws_pwr = dc;
  // ---------------------------------------------------------------- panel
  const double iv = lvg(lv_inh), fv = lvg(lv_fovr);
  // TERRAIN INHIBIT / GPWS FLAP OVRD are alternate-action switchlights. The cockpit button latches (each press flips
  // its L:var: in = 1, out = 0), a key binding / the EFB sends a short 1 pulse. Both work: a 0 -> 1 edge toggles the
  // function, and a 1 -> 0 edge later than a pulse (button released to OUT) switches it off.
  static double t_inh = -1, t_fovr = -1;
  if (iv >= 0.5 && prev_inh < 0.5) { W2.terr_inhibit = !W2.terr_inhibit; t_inh = now(); }
  else if (iv < 0.5 && prev_inh >= 0.5 && now() - t_inh > 0.3) W2.terr_inhibit = false;
  if (fv >= 0.5 && prev_fovr < 0.5) { W2.flap_ovrd = !W2.flap_ovrd; t_fovr = now(); }
  else if (fv < 0.5 && prev_fovr >= 0.5 && now() - t_fovr > 0.3) W2.flap_ovrd = false;
  lamp(GPWS_FLAP_OVRD, W2.flap_ovrd && dc ? 1 : 0);
  { // always lit with the selected flap: GPWS LANDING FLAP windows, stop 0 = 35 (bottom), 1 = 15, 2 = 10 (top)
    const int wf = (int)std::lround(clamp(lvg(lv_lflap), 0, 2));
    lamp(GPWS_FLAP35, wf == 0 && dc ? 1 : 0); lamp(GPWS_FLAP15, wf == 1 && dc ? 1 : 0); lamp(GPWS_FLAP10, wf == 2 && dc ? 1 : 0); }
  prev_inh = iv; prev_fovr = fv;
  const int lf = (int)std::lround(lvg(lv_lflap));                           // knob 0 = 35 (default), 1 = 15, 2 = 10
  W2.ldg_flap = lf == 2 ? 10 : lf == 1 ? 15 : 35;
  const int flap_idx = (int)std::lround(a_flaps.get());
  const int flap_deg = flap_idx == 1 ? 5 : flap_idx == 2 ? 10 : flap_idx == 3 ? 15 : flap_idx >= 4 ? 35 : 0;
  const bool gear_dn = a_gear.get() > 0.5;
  const double ra = S.ra, ias = S.ias, sink = -S.vs;
  const bool air = !S.on_ground && ra > 0;
  // GPWS FLAP OVRD cancels itself below 50 ft on the way down (the 4B alert it kept away stays quiet until the landing or 245 ft)
  if (W2.flap_ovrd && air && ra < 50 && S.vs < 0) { W2.flap_ovrd = false; lvs(lv_fovr, 0); prev_fovr = 0; fovr_quiet = true; }
  if (S.on_ground || ra > 245) fovr_quiet = false;
  const bool ldg_flaps = flap_deg >= W2.ldg_flap || W2.flap_ovrd;
  // FLAP 35 APPROACH switchlight (left of the GPWS LANDING FLAP knob, an aircraft option: L:DH8D_OPT_STEEP; not installed = plain plate, both lamps out):
  // alternate action, same latch rules as above. Upper legend STD, lower legend STEEP (DH8D_LT2_). Steep approach mode needs the LANDING FLAP selector at
  // 35 and ends with the second push, when the flap lever leaves 35 again or with the selector. The selection is published (L:DH8D_STEEP_APPR).
  { double &prev_st = steep_btn; double &t_st = steep_btn_t; bool &steep = steep_sel; bool &was35 = steep_was35; static int l_st = -2, l_opt = -2;
    if (l_st == -2) { l_st = lv("DH8D_STEEP_APPR"); l_opt = lv("DH8D_OPT_STEEP"); }
    const bool opt = lvg(l_opt) > 0.5;
    const double sv = ctl(FLAP35_APPR);
    if (sv >= 0.5 && prev_st < 0.5) { steep = !steep; was35 = false; t_st = now(); }
    else if (sv < 0.5 && prev_st >= 0.5 && now() - t_st > 0.3) steep = false;
    prev_st = sv;
    if (flap_deg == 35) was35 = true;
    if (steep && (!opt || lf != 0 || (was35 && flap_deg != 35))) { steep = false; ctl_set(FLAP35_APPR, 0); prev_st = 0; }
    steep_on = steep && dc;
    lamp(FLAP35_APPR, opt && !steep && dc ? 1 : 0);     // STD
    lamp2(FLAP35_APPR, steep && dc ? 1 : 0);     // STEEP
    lvs(l_st, steep ? 1 : 0); }

  const double galt = a_galt.get();
  LC = {ra, S.alt, S.vs, ias, S.gs, galt, gear_dn, flap_deg, t_air};

  { static double sum = 0, st = 0, off = 0;
    if (ra_prev >= 0 && t > 0) {
      double dr = ra_prev - ra; off *= std::exp(-t / 0.5);
      if (std::fabs(dr) > 167 * t + 15) off += dr;
      else { if (dr * off < 0) { const double k = std::fabs(dr) < std::fabs(off) ? dr : -off; off += k; dr -= k; } sum += dr; }
      if ((st += t) >= 0.25) { closure = lag(closure, clamp(sum / st * 60, -10000, 10000), 0.8, st); sum = st = 0; }
    }
    ra_prev = ra; }
  // takeoff phase (modes 3 and 4C): from the ground until the RA has been above 925 ft for 17 s (or the landing configuration on a lower circuit,
  // estimate); also re-entered at a go-around (climbing with the gear or the flaps out of the landing configuration after having been below 245 ft in it)
  const bool ldg_cfg = gear_dn && ldg_flaps;
  auto to_start = [&](bool ga) { to_phase = true; to_ga = ga; alt_ref = galt; ra_f = ra_peak = ra; t_high = 0; };
  t_gnd = S.on_ground ? t_gnd + t : 0;
  if (S.on_ground && (to_phase || t_gnd > 1)) to_start(false);
  t_air = S.on_ground ? 0 : t_air + t;
  if (!to_phase && air && ra < 245 && ldg_cfg) was_low = true;
  if (S.on_ground || to_phase || ra > 1500) was_low = false;
  t_climb = was_low && !ldg_cfg && S.vs > 300 ? t_climb + t : 0;
  if (t_climb > 1) { to_start(true); was_low = false; }
  t_high = to_phase && ra > 925 ? t_high + t : 0;
  if (to_phase && (t_high > 17 || (t_air > 60 && ldg_cfg && S.vs <= 0))) to_phase = false;
  if (to_phase && air) {
    alt_ref = std::fmax(alt_ref, galt);
    ra_f = lag(ra_f, ra, 3, t); ra_peak = std::fmax(ra_peak, ra_f);
  }
  const double floor_4c = ra_peak > (to_ga ? 200 : 100) ? 0.75 * ra_peak : 0;   // 75 % of the highest height reached, from 100 ft (go-around 200 ft) on

  // ---------------------------------------------------------------- position, airport, terrain database
  const double lat = a_lat.get(), lon = a_lon.get();
  double trk = a_trk_t.get();
  if (S.gs < 5) trk = a_hdg_t.get();
  if (!(lvg(lv_apt_ovr) > 0.5)) apt_scan(lat, lon);
  dep_track(lat, lon, galt, S.gs, S.on_ground);
  { static double t_ref = -1; static bool hook = false;
    const bool hk = lvg(lv_apt_ovr) > 0.5;
    if (now() - t_ref > 0.5 || now() < t_ref || hk != hook) { t_ref = now(); hook = hk; build_refs(S.on_ground || ra < 5000 || (apt.ok && galt - apt.elev_ft < 5000)); } }
  nearest_ref(lat, lon);
  // error of the terrain database under the aircraft from the radio altimeter (+ = reads too high), 3 s filter; a high
  // reading is remembered for about a minute (a valley goes on)
  static double db_err = 0;
  { double em = 0;
    const double err = ra < 2450 && dh8::terr::lookup(lat, lon, &em) == dh8::terr::T_OK ? em * 3.28084 - (galt - ra) : 0;
    db_err = lag(db_err, err, err > db_err ? 3 : 60, t); }
  int idx_st = dh8::terr::T_NODATA;
  const bool idx_ok = dh8::terr::index_state(&idx_st) && idx_st == dh8::terr::T_OK;
  // TAD / TCF enabled and available: valid data, TERRAIN INHIBIT off
  const bool tad_av = dc && idx_ok && !W2.terr_inhibit;
  const double d_apt = apt.ok ? apt.d : 1e9;
  const double hgt_apt = apt.ok ? galt - apt.elev_ft : 1e9;

  bool warn = false, caut = false; int mode = 0;
  bool terr_c = false, terr_w = false;
  auto sig = [&](int au, int m, bool w) { alert_log(au, m); if (!mode || m < mode) mode = m; if (m < 5) (w ? warn : caut) = true; };
  auto req = [&](int au, int m, bool w) { aural(au); sig(au, m, w); };                                                    // repeated without a break
  auto req3 = [&](Dec &d, int au, int m, bool w = false) { if (again(d, au, 3)) aural(au, 3); sig(au, m, w); };             // 3 s pause between
  // ---------------------------------------------------------------- GPWS test
  // One press on the ground runs the self test, times in s after the press. Its calls are ONE sound track (dh8d_vo_gpws_test, L:DH8DSND_GPWS_TEST) with these
  // start times, so the frame rate cannot shift them. A second press ends it; a new one is accepted 30 s after the end. No test in the air. The GPWS
  // caution, BELOW G/S and PULL UP lights are on until the last call has ended.
  static const struct { float t; int au; } SEQ[] = {
    {4.49f, AU_PULL_UP_T}, {6.05f, AU_TERRAIN_PULL_UP}, {9.90f, AU_SINK_RATE}, {11.36f, AU_PULL_UP_T}, {12.95f, AU_TERRAIN_TERRAIN}, {14.46f, AU_PULL_UP_T},
    {16.06f, AU_DONT_SINK}, {17.66f, AU_DONT_SINK}, {19.24f, AU_TOO_LOW_TERRAIN}, {21.26f, AU_TOO_LOW_GEAR}, {23.15f, AU_TOO_LOW_FLAPS},
    {25.23f, AU_TOO_LOW_TERRAIN}, {27.26f, AU_GLIDESLOPE}, {29.12f, AU_BANK_ANGLE}, {31.44f, AU_MINIMUMS}, {33.13f, AU_CO_2500}, {35.35f, AU_CO_500},
    {37.45f, AU_CO_ONE_HUNDRED}, {39.29f, AU_CO_50}, {40.61f, AU_CO_40}, {41.87f, AU_CO_30}, {43.17f, AU_CO_20}, {44.48f, AU_CO_10},
    {45.72f, AU_TOO_LOW_TERRAIN}, {47.72f, AU_CAUTION_TERRAIN}, {49.77f, AU_CAUTION_TERRAIN}, {51.80f, AU_TERRAIN_PULL_UP},
    {54.47f, AU_CAUTION_OBSTACLE}, {56.67f, AU_CAUTION_OBSTACLE}, {58.86f, AU_OBSTACLE_PULL_UP}};
  static const int SEQ_N = (int)(sizeof SEQ / sizeof SEQ[0]);
  static const double T_LBL = 0.1, T_PAT = 6.3, T_FAIL = 15.0, T_FAIL_OFF = 65.45, T_END = 65.65;
  static double test_run = -1;
  bool test_now = false;
  auto test_stop = [&] { test_run = -1; test_end = now(); pend[AU_GPWS_TEST] = 0; if (cur == AU_GPWS_TEST) cur_end = 0; };
  if ((edge(GPWS_TEST1) || edge(GPWS_TEST2)) && dc) {
    if (test_run >= 0) test_stop();
    else if (!air && now() - test_end >= 30) { test_run = 0; aural(AU_GPWS_TEST, 3); }
  } else if (test_run >= 0) test_run += t;
  if (test_run >= 0 && (!dc || air || test_run >= T_END)) test_stop();
  const bool voices_on = test_run >= 0 && test_run < TEST_VOICE;
  if (voices_on) { warn = caut = true; W2.below_gs = true; }
  test_now = test_run >= 0;
  W2.gpws_aud = voices_on;
  W2.terr_tst_lbl = test_run >= T_LBL; W2.terr_tst_pat = test_run >= T_PAT; W2.terr_tst_fail = test_run >= T_FAIL && test_run < T_FAIL_OFF;
  { static int l_long = -1, l_ts = -1; if (l_long < 0) { l_long = lv("DH8D_GPWS_LONG_TEST"); l_ts = lv("DH8D_GPWS_TEST_STATE"); }
    int n = 0; while (voices_on && n < SEQ_N && test_run >= SEQ[n].t) n++;
    lvs(l_long, voices_on ? n + 100 : 0); lvs(l_ts, W2.terr_tst_lbl + 2 * W2.terr_tst_pat + 4 * W2.terr_tst_fail); }
  W2.gpws_test = voices_on;   // the test also lights the GPWS FLAP OVERRIDE switchlight
  if (W2.gpws_test && dc) lamp(GPWS_FLAP_OVRD, 1);

  // glideslope of NAV 1: dots below the beam (MSFS counts + above it; 119 = 2 dots)
  const bool gs_ok = a_hasgs.get() > 0.5; const double dots = gs_ok ? -a_gsi.get() / 59.5 : 0;
  static int lv_raf = -1; if (lv_raf < 0) lv_raf = lv("DH8D_FAIL_RA_FAIL");
  const bool ra_ok = lvg(lv_raf) < 0.5 && !cb_off(CB_RAD_ALT);                   // no height, no modes
  if (dc && air && !test_now && ra_ok && ra < 2500) {
    // ---- mode 5: below glideslope (ILS on NAV 1, gear down, 50 .. 925 ft)
    { static double t_nogs = 0; t_nogs = gs_ok ? 0 : t_nogs + t;
      if (ra > 1900 || ra < 50 || t_nogs > 3) gs_cancel = false; }                // cancel ends: climb through 1900 ft, descent through 50 ft, ILS deselected
    { static double t_held = 0; t_held = on(WARN_BELOW_GS1) || on(WARN_BELOW_GS2) ? t_held + t : 0;
      if (t_held >= 1 && ra < 1900 && ra > 50 && gs_ok) gs_cancel = true; }       // either BELOW G/S switchlight held for 1 s
    W2.below_gs_cancel = gs_cancel;
    W2.below_gs = false;
    if (gear_dn && !gs_cancel && gs_ok && ra > 50 && ra < 925 && S.vs < 0) {
      // soft (half volume) from 1.3 dots, hard from 2 dots below 300 ft; below 150 ft they widen to 2.7 and 3.25 dots at 50 ft
      const double w = clamp((150 - ra) / 100, 0, 1), soft = 1.3 + 1.4 * w, hard = 2.0 + 1.25 * w;
      const bool h = dots > hard && ra < 300; const int au = h ? AU_GLIDESLOPE : AU_GLIDESLOPE_SOFT;
      if (h || dots > soft) { if (again(D_GS, au, lerp(ra, 150, 0.5, 925, 4))) aural(au, h ? 1 : 3); sig(au, 5, false); W2.below_gs = true; }
    }
    // ---- mode 1: excessive descent rate. Above the glideslope more, below it less descent rate is allowed: 150 fpm per dot, 300 at most, from 200 ft up
    if (ra > 50 && ra < 2330 - std::fmax(0, sink - 5000) * 0.012) {
      const double bias = gs_ok && ra > 200 ? clamp(-dots * 150, -300, 300) : 0;
      const double sink_c = lerp(ra, 50, 1150, 2330, 5000) + bias, sink_w = (ra < 330 ? lerp(ra, 50, 1540, 330, 1900) : 1900 + (ra - 330) * 6.38) + bias;
      if (sink > sink_w) req(AU_PULL_UP, 1, true);
      else if (sink > sink_c && !steep_on) {                                      // steep approach selected: no SINK RATE
        if (again(D_SINK, AU_SINK_RATE, 3)) { if (W2.below_gs) { aural(AU_GLIDESLOPE, 1); sink_due = now() + DUR[AU_GLIDESLOPE]; } else aural(AU_SINK_RATE, 3); }   // with mode 5: GLIDESLOPE, SINK RATE
        sig(AU_SINK_RATE, 1, false);
      }
      if (sink_due >= 0 && now() >= sink_due) { sink_due = -1; aural(AU_SINK_RATE, 1); }
    }
    // ---- mode 2: excessive terrain closure, not affected by TERRAIN INHIBIT.
    // 2B: landing flaps / FLAP OVRD, on an ILS (not more than 1.3 dots below, not cancelled), the first 60 s after takeoff, or with TAD available within
    // 5 NM and 3500 ft of the airport; else 2A, which grows with the speed (168 .. 200 kt).
    // Caution "TERRAIN TERRAIN" on entry, again after 3 s, warning "PULL UP" repeated deeper in the envelope; in 2B with gear AND flaps in the landing
    // configuration no "PULL UP". The caution light of 2A stays on after the envelope until 300 ft of barometric altitude is gained, 45 s pass
    // (estimate) or landing flaps / FLAP OVRD are selected.
    // The closure has to last 0.5 s, 1.5 s in the landing configuration with TAD available (estimate: a bluff of 100 ft under the glide path is over
    // in 2 to 3 s, TAD and TCF watch the path).
    {
      const bool ils = gs_ok && a_hasloc.get() > 0.5 && std::fabs(a_gsi.get()) < 127 && std::fabs(a_cdi.get()) < 127 && dots <= 1.3 && !gs_cancel;
      const bool m2b = ldg_flaps || ils || t_air < 60 || (tad_av && d_apt < 5 && hgt_apt < 3500);
      const double c = closure, ex = clamp((ias - 168) / 32, 0, 1);
      auto poly = [&](std::initializer_list<std::pair<double, double>> p) {       // closure -> upper limit of the envelope
        double x0 = -1, y0 = 0; for (const auto &q : p) { if (x0 >= 0 && c < q.first) return c < x0 ? 0.0 : lerp(c, x0, y0, q.first, q.second); x0 = q.first; y0 = q.second; } return y0; };
      auto mix = [&](double a, double b) { return a + (b - a) * ex; };
      const double lim = c < (m2b ? 2000 : 1850) ? 0 : m2b ? poly({{2000, 50}, {2950, 820}, {10000, 340}})
                       : mix(poly({{1850, 50}, {3040, 1135}, {3350, 1265}, {5000, 1500}, {10000, 1445}}), poly({{1850, 50}, {3040, 1135}, {3350, 1265}, {5500, 1650}, {6800, 1875}, {10000, 1875}}));
      const double lim_w = c < 2350 ? 0 : m2b ? poly({{2350, 50}, {3180, 690}, {10000, 230}})
                       : mix(poly({{2350, 50}, {3500, 1170}, {3950, 1250}, {5000, 1390}, {10000, 1340}}), poly({{2350, 50}, {3500, 1170}, {3950, 1250}, {6800, 1790}, {10000, 1790}}));
      const double lo = m2b && ldg_flaps ? lerp(sink, 400, 200, 1000, 600) : 50;   // landing flaps: quiet over the last 200 .. 600 ft (estimate)
      const bool in = ra < lim && ra > lo;
      t_m2 = in ? t_m2 + t : 0;
      const double m2_dly = ldg_cfg && tad_av ? 1.5 : 0.5;                         // PULL UP follows the caution (first TERRAIN TERRAIN, at least 1 s)
      if (t_m2 > m2_dly) {
        if (!m2_latch) { m2_latch = true; m2_alt = S.alt; }
        m2_t = m2b ? 1e9 : 0;                                                     // 2B: the lights go out with the envelope
        if (ra < lim_w && !ldg_cfg && t_m2 > m2_dly + 1) req(AU_PULL_UP, 2, true);
        else req3(D_TT, AU_TERRAIN_TERRAIN, 2);
      }
    }
    // ---- mode 3: altitude loss after takeoff / go-around, gear or flaps not in the landing configuration, until a positive climb. True altitude, so
    // that setting the altimeter in the climb is no loss of height. About 10 % of the height, 20 % with FLAP OVRD, a little more from 700 ft up.
    if (to_phase && !ldg_cfg && ra > 50 && ra < 925 && S.vs < 0) {
      const double loss = alt_ref - galt, lim = W2.flap_ovrd ? (ra < 700 ? lerp(ra, 50, 11, 700, 130) : lerp(ra, 700, 142, 890, 175)) : (ra < 700 ? lerp(ra, 50, 11, 700, 62) : lerp(ra, 700, 75, 925, 94));
      if (loss > lim) req3(D_DONT, AU_DONT_SINK, 3);
    }
    // ---- mode 4: insufficient terrain clearance, not affected by TERRAIN INHIBIT
    if (!to_phase) {
      if (!gear_dn) {                                     // 4A
        if (ias < 178 && ra < 500 && ra > 30) req3(D_GEAR, AU_TOO_LOW_GEAR, 4);
        else if (ias >= 178 && ra < lerp(ias, 178, 500, 200, 750) && ra > 30) req3(D_TERR, AU_TOO_LOW_TERRAIN, 4, true);
      } else if (!ldg_flaps && !fovr_quiet && ra > 30) {   // 4B: flap lever below the LANDING FLAP selector
        if (ias < 152 && ra < 200) req3(D_FLAPS, AU_TOO_LOW_FLAPS, 4);
        else if (ias >= 152 && ra < lerp(ias, 152, 200, 200, 750)) req3(D_TERR, AU_TOO_LOW_TERRAIN, 4, true);
      }
    } else if (!ldg_cfg && ra > 30 && ra < std::fmin(floor_4c, gear_dn ? lerp(ias, 138, 500, 170, 750) : lerp(ias, 168, 500, 200, 750))) {
      req3(D_TERR, AU_TOO_LOW_TERRAIN, 4, true);          // 4C: the terrain comes closer than the floor built up in the climb
    }
    // ---- mode 6: bank angle
    if (ra > 5 && std::fabs(S.bank) > lerp(ra, 0, 15, 190, 50)) req3(D_BANK, AU_BANK_ANGLE, 6);
  } else if (!test_now) { W2.below_gs = false; if (!air) W2.below_gs_cancel = gs_cancel = false; }
  // mode 2 caution light hold after the envelope
  if (m2_latch) {
    m2_t += t;
    if (!dc || !air || S.alt > m2_alt + 300 || m2_t > 45 || ldg_flaps) m2_latch = false;
    else { caut = true; if (!mode) mode = 2; }
  }

  const bool ldg_unk = apt.ok && RF[apt.i].kind == RK_ARP && d_apt < 2 && ldg_cfg && !to_phase && ra < 750 && sink < 1000;
  // over the runway in the flare or a bounce (gear down, below 150 ft, not climbing away) the landing is made
  const bool flare = !to_phase && gear_dn && apt.ok && d_apt < 0.3 && ra < 150 && S.vs < 300;
  const bool tad_on = tad_av && air && !test_now && S.gs > 30 && (apt.ok || !gear_dn) && !ldg_unk && !flare;
  { // track rate (deg/s) for the curved ribbon
    if (TA.trk_prev >= 0 && t > 0) TA.rate = lag(TA.rate, std::remainder(trk - TA.trk_prev, 360.0) / t, 1.0, t);
    TA.trk_prev = trk;
    TA.vs = air ? lag(TA.vs, S.vs, 1.5, t) : 0;   // flight path, 1.5 s filter
  }
  const int tad_prev = TA.level;
  if (!tad_on) { HIT = TadHit(); TA.raw = TA.level = 0; TA.clear_t = 0; TA.next_eval = 0; }
  else {
    if (now() >= TA.next_eval) {
      TA.next_eval = now() + 0.25;
      // required terrain clearance, descending = more than 500 fpm down
      const bool desc = S.vs < -500;
      double rtc = desc ? 500 : 700;
      if (to_phase) rtc = 100;
      else if (apt.ok && d_apt <= 15) rtc = desc ? lerp(d_apt, 5, 100, 15, 300) : lerp(d_apt, 5, 150, 15, 350);
      const double gs = S.gs;
      const double t_w = gs >= 300 ? 60 : 30, d_wmax = gs >= 300 ? 8 : 4;
      TadIn in;
      in.lat = lat; in.lon = lon; in.alt = galt; in.gs = gs; in.trk = trk; in.rate = TA.rate; in.vs = TA.vs; in.rtc = rtc;
      // lift-off: the vertical speed is still building up (and the instrument lags), a level projection would sweep the
      // terrain at runway height. For 4 s a 6 % climb is assumed at least, fading out by 10 s (estimate)
      if (to_phase && t_air < 10) in.vs = std::fmax(in.vs, 0.06 * gs * 101.27 * clamp((10 - t_air) / 6, 0, 1));
      in.d_w = std::fmin(gs * t_w / 3600, d_wmax);
      in.d_c = std::fmax(gs * 60 / 3600, in.d_w + gs * 20 / 3600);
      const double lvl = !apt.ok ? 1000 : d_apt < 5 ? 250 : d_apt < 7 ? lerp(d_apt, 5, 250, 7, 500) : lerp(d_apt, 15, 500, 18, 1000);   // level-off height
      const double dn = std::fmax(0, std::fmin(-TA.vs, -S.vs)) / 1000, dly = !apt.ok ? 50 : lerp(d_apt, 15, 17, 18, 50);            // height lost in the 3 s / 1 s delay, per 1000 fpm
      const double low = !apt.ok ? 500 : d_apt < 7 ? lerp(d_apt, 5, 100, 7, 300) : lerp(d_apt, 15, 300, 18, 500);
      in.h_max = 0.92 * lvl + 200 * dn; const double h_e = low + dly * dn + 17.3 * dn * dn; in.h_warn = std::fmin(in.h_max, h_e + 0.4 * std::fmax(0, in.h_max - h_e));
      if (to_phase) in.h_max = in.h_warn = 1e9;                                                             // sinking back after take-off: no level-off is planned
      in.x_cap = in.x_low = 1e9; in.e_rwy = apt.elev_ft; in.zone_end = 0; in.db_high = 2.5 * (db_err - 80);
      if (apt.ok && d_apt < 10 && S.vs <= 0) {
        const Seg s = seg_of(RF[apt.i], lat, lon);
        const double f = s.l2 > 1e-9 ? clamp(-(s.x1 * s.dx + s.y1 * s.dy) / s.l2, 0, 1) : 0;
        const double brg = std::atan2(s.x1 + f * s.dx, s.y1 + f * s.dy) / D2R;   // to the nearest point of the runway
        const double off = std::fabs(std::remainder(brg - trk, 360.0));
        if (d_apt < 5 && d_apt > 0.3 && off < 60) in.x_cap = std::fmax(0.5, d_apt);
        if (d_apt < 2.0 && hgt_apt < 1500) in.zone_end = 2.0;
        // final, and the base turn of a visual circuit within 5 NM (up to 150 deg off the runway); not flying away from it
        if (gear_dn && !to_phase && off < (d_apt < 5 ? 150 : 60)) in.x_low = std::fmin(in.d_c, std::fmax(1.2 * in.d_w, 0.5 + 0.25 * d_apt));
      }
      TA.raw = tad_eval(in);
    }
    // a new or worse conflict shows at once, an easing one after 1 s (no flicker at the ribbon edge)
    if (TA.raw >= TA.level) { TA.level = TA.raw; TA.clear_t = 0; }
    else if ((TA.clear_t += t) > 1.0) { TA.level = TA.raw; TA.clear_t = 0; }
  }
  if (TA.level == 2) {
    // "TERRAIN (AHEAD) PULL UP" once, then "PULL UP" continuously while in the warning ribbon. Timing laid out in the clip lengths: PULL UP 1.9 s after the start of TERRAIN TERRAIN, then every 1.55 s (start to start)
    if (tad_prev != 2) { TA.w_on = now(); aural(AU_TERRAIN_PULL_UP, 3); }
    else if (now() - TA.w_on > DUR[AU_TERRAIN_PULL_UP]) aural(AU_PULL_UP_T);
    alert_log(AU_TERRAIN_PULL_UP, SRC_TAD);
    terr_w = terr_c = true; warn = true;
  } else if (TA.level == 1) {
    // "CAUTION TERRAIN, CAUTION TERRAIN" at the onset, repeated every 7 s while the conflict stays in the caution ribbon
    if (tad_prev != 1) { TA.c_on = now(); TA.c_n = tad_prev == 2 ? 2 : 0; }
    const double due = 7.0 * (TA.c_n / 2) + (TA.c_n % 2) * std::fmax(2.24, DUR[AU_CAUTION_TERRAIN]);   // the pair: 2.24 s start to start
    if (now() - TA.c_on >= due) { aural(AU_CAUTION_TERRAIN, 3); TA.c_n++; }
    alert_log(AU_CAUTION_TERRAIN, SRC_TAD);
    terr_c = true; caut = true;
  }

  int tcf = 0;
  if (tad_av && air && !test_now && ra_ok && apt.ok && !to_phase && ra > 30) {
    const double fl = tcf_floor(apt);
    if (ra < fl) {
      if (!tcf_in) { tcf_in = true; tcf_ref = ra; aural(AU_TOO_LOW_TERRAIN, 3); }
      else if (ra < 0.8 * tcf_ref) { tcf_ref = ra; aural(AU_TOO_LOW_TERRAIN, 3); }
    } else if (ra > fl + 20) tcf_in = false;
    if (tcf_in) { warn = true; tcf = 1; alert_log(AU_TOO_LOW_TERRAIN, SRC_TCF); }
  } else tcf_in = false;

  // ---------------------------------------------------------------- altitude callouts
  // Every height the unit can call: 2500, 1000, 500, 400, 300, 200, 100, 50 .. 10, with PLUS HUNDRED (DH + 100) and MINIMUMS (DH). The RA calls need no
  // DH; PLUS HUNDRED / MINIMUMS need a DH set and the gear down and take the place of a numeric call at the same height (within 10 ft). DH = the higher
  // PFD setting (one radio altimeter) of a side showing RA minimums. Each call once per approach (re-armed 4 % + 30 ft above it, so also on a circuit
  // flown at 1100 ft; the two DH calls above 925 ft and on the ground); the 50 .. 10 ft calls are dropped when they cannot start within 0.4 s or when the
  // next one is due (only one message at a time, MINIMUMS and above go first). A numeric call starts 0.15 s early, the time from the order to the first
  // sound of the voice: the word is heard at its height.
  static const double CO_H[CO_N] = {2500, 1000, 500, 400, 300, 200, 100, -100, -1, 50, 40, 30, 20, 10};   // -100 = DH + 100, -1 = DH
  static const int CO_A[CO_N] = {AU_CO_2500, AU_CO_1000, AU_CO_500, AU_CO_400, AU_CO_300, AU_CO_200, AU_CO_ONE_HUNDRED, AU_CO_100, AU_MINIMUMS, AU_CO_50, AU_CO_40, AU_CO_30, AU_CO_20, AU_CO_10};
  const double rv = ra + clamp(S.vs, -2000, 0) / 60 * 0.15; static double rv_last = 0;
  double dh = 0;
  for (int s = 0; s < 2; s++) if (std::lround(lvg(lv_minsel[s])) == 0 && iop_lost(s) <= 1.2) dh = std::fmax(dh, lvg(lv_dh[s]));
  const bool dh_ok = dh > 0 && gear_dn;
  lvs(lv_gdh, dc ? dh : 0);
  if (dc && air && !test_now && ra_ok) {
    for (int k = 0; k < CO_N; k++) {
      const bool by_dh = CO_H[k] < 0;
      const double h = CO_H[k] == -100 ? dh + 100 : CO_H[k] == -1 ? dh : CO_H[k];
      if (by_dh && !dh_ok) continue;
      if (!by_dh && dh_ok && (std::fabs(h - dh) < 10 || std::fabs(h - dh - 100) < 10)) { co_armed[k] = false; continue; }
      if (ra > (by_dh ? 925 : h * 1.04 + 30)) co_armed[k] = true;
      if (co_armed[k] && (by_dh ? co_last > h && ra <= h : rv_last > h && rv <= h) && S.vs < 0) {
        if (low_call(CO_A[k])) for (int q = 0; q < AU_COUNT; q++) if (low_call(q)) pend[q] = 0;
        aural(CO_A[k], low_call(CO_A[k]) ? 0.4 : 3.0); co_armed[k] = false;
        if (CO_A[k] == AU_MINIMUMS && !mode) mode = 6;
      }
    }
  }
  if (!air) co_armed[7] = co_armed[8] = true;
  co_last = ra; rv_last = rv;

  W2.terr_caution = terr_c && dc; W2.terr_warning = terr_w && dc;
  W2.terr_rwy_ft = apt.ok ? apt.elev_ft : S.on_ground ? galt : -1e9; W2.terr_x = TA.level && HIT.clr < 1e8 ? HIT.x : 0;
  W2.gpws_warn = warn && dc; W2.gpws_caut = caut && dc; W2.mode = mode;
  lvs(lv_pub[0], W2.gpws_warn); lvs(lv_pub[1], W2.gpws_caut); lvs(lv_pub[2], W2.below_gs);
  lvs(lv_pub[3], W2.terr_inhibit); lvs(lv_pub[4], mode); lvs(lv_pub[5], W2.flap_ovrd);
  lvs(lv_tad, dc ? TA.level : 0); lvs(lv_tad_av, tad_av ? 1 : 0); lvs(lv_tcf, tcf);
  arbiter();
}

// ---- state slots (keep.h)
DH8D_KEEP(gpws) {
  KEEP(steep_btn, steep_sel, steep_was35); KEEP_T(steep_btn_t);
  KEEP(steep_on, fovr_quiet, W2.terr_inhibit, W2.flap_ovrd, W2.ldg_flap, W2.below_gs_cancel, gs_cancel);
  if (k.here()) KEEP(to_phase, to_ga, ra_f, ra_peak, t_high, was_low, t_climb, t_m2, t_air, t_gnd, alt_ref, co_armed, m2_latch, m2_alt, m2_t, dep_have, dep_roll);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(gpws, ::dh8d::O_CWP - 4, ::dh8d::init, ::dh8d::update)
