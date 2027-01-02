#include "fms.h"
#include "fms_ctx.h"

namespace dh8 {
namespace avx {
namespace fms {

static double cons_top(const Cons &c) { if (!c.has()) return NIL; if (c.d == '+') return NIL; return c.a1; }
static double cons_any(const Cons &c) { if (!c.has()) return NIL; if (c.d == 'B') return c.a2; return c.a1; }

static double plan_top(int uid) { const Item *it = itp(uid); return it ? cons_top(it->alt) : NIL; }
static bool cons_range(const Cons &c, double *lo, double *hi) {
  if (!c.has() || isnil(c.a1)) return false;
  *lo = -1e9; *hi = 1e9;
  if (c.d == '+') *lo = c.a1;
  else if (c.d == '-') *hi = c.a1;
  else if (c.d == 'B') { *hi = c.a1; *lo = has(c.a2) ? c.a2 : -1e9; }
  else *lo = *hi = c.a1;
  return true;
}

struct VPath {
  int n = 0; double d[72], a[72];   // breakpoints along the route (nm ahead of the aircraft, ft); beyond the last: level
  bool ok = false;
  int first_it = 0; double first_alt = NIL, cap = NIL;   // first target ahead (its path altitude) / DESCENT cap
  bool capped = false;
  double tod_s = -1, next_s = -1;   // time to the TOD / to the next vertical point (s)
  int last_to = 0, settle = 0;   // TO waypoint changes: LN.dist_to is the old leg's for a frame -> hold the outputs
  bool was_active = false;
};
static VPath g_vp[3];
static VPath &VP() { return g_vp[FMS_ID == 2 ? 2 : 1]; }
static int g_off[3];
int vnav_off_count(int fms) { return g_off[fms == 2 ? 2 : 1]; }

double dist_along_to(int k) {
  int ti = to_index();
  if (!ti || !k || k < ti) return NIL;
  double d = LN.dist_to;
  const Wpt *prev = &IT(ti).w;
  for (int i = ti + 1; i <= k; i++) {
    const Item &it = IT(i);
    if (it.t == IT_WPT) { d += gc_dist(prev->lat, prev->lon, it.w.lat, it.w.lon); prev = &it.w; }
  }
  return d;
}
double dist_to_dest() {
  int di = 0;
  for (int k = FPL.n; k >= 1; k--) if (IT(k).proc == "DEST") { di = k; break; }
  if (!di) return NIL;
  for (int k = 1; k <= FPL.n; k++) if (IT(k).map) { di = k; break; }
  return dist_along_to(di);
}

double vwpt_dist(const VEnt &e) {
  int k = fpl_index(e.it); if (!k) return NIL;
  double d = dist_along_to(k); if (isnil(d)) return NIL;
  for (int i = to_index(); i < k; i++) if (IT(i).t == IT_DISC && !IT(i).skip) return NIL;
  return d + e.off;
}
int vnav_list(VEnt *l) {
  int n = 0;
  int ti = to_index();
  if (!ti) return 0;
  for (int i = 0; i < VN.n_user; i++) { double d = vwpt_dist(VN.user[i]); if (has(d) && d > -0.1 && n < 9) { l[n] = VN.user[i]; if (l[n].auto_) l[n].alt = plan_top(l[n].it); n++; } }
  if (n == 0) {
    for (int k = ti; k <= FPL.n; k++) {
      const Item &it = IT(k);
      if (it.t == IT_EOA || it.t == IT_DISC) break;
      if (it.t == IT_WPT && !it.has_cond && !(it.proc == "MAP")) { VEnt e; e.it = it.uid; e.off = 0; e.alt = cons_top(it.alt); e.auto_ = true; l[n++] = e; }
      if (n >= 9) break;
    }
  }
  double last = NIL;
  // without an altitude to descend to: the plan's "at or above" altitude, else the altitude before it
  for (int i = 0; i < n; i++) {
    l[i].fill = NIL;
    if (has(l[i].alt)) { last = l[i].alt; continue; }
    const Item *it = itp(l[i].it);
    if (it && it->alt.d == '+' && has(it->alt.a1)) last = has(last) ? std::fmin(last, it->alt.a1) : it->alt.a1;
    if (has(last)) l[i].fill = last;
  }
  return n;
}
// the list on the page becomes the pilot's list with the first entry there; waypoints passed since then drop out, so that
// row n of the page is entry n of the list
void vnav_user_from_list() {
  static VEnt l[9]; const int n = vnav_list(l);
  for (int i = 0; i < n; i++) { l[i].fill = l[i].vsr = NIL; VN.user[i] = l[i]; }
  VN.n_user = n;
}
// an altitude entered or removed on the FPL page: the pilot's vertical list takes it over
void vnav_plan_alt(int uid) {
  for (int i = 0; i < VN.n_user; i++) if (VN.user[i].it == uid) { VN.user[i].auto_ = true; VN.user[i].alt = plan_top(uid); }
}
void vnav_set_manual(int it, double alt, double offset) {
  VN.n_user = 1; VN.user[0] = VEnt(); VN.user[0].it = it; VN.user[0].off = nz(offset); VN.user[0].alt = alt; VN.tod_msg = false;
}
static void vnav_idle() {
  VN.vs_set = NIL; VN.vto = false; VN.active = false; VN.mode = "INACTIVE"; VN.lock_fpa = NIL;
  VP() = VPath();
}
void vnav_off(const char *why) {
  const bool on = !(VN.mode == "INACTIVE") && !VN.mode.empty();
  if (on || LN.appr == 2) { g_off[FMS_ID == 2 ? 2 : 1]++; dlog(1, "VNAV cancelled %s", why ? why : ""); }
  vnav_idle();
}
void vnav_cancel(const char *why) { vnav_off(why); VN.n_user = 0; }
static const char *vnav_no_wpt() {
  for (int i = 0; i < VN.n_user; i++) { const int k = fpl_index(VN.user[i].it); if (k && k >= to_index() && has(VN.user[i].alt) && isnil(vwpt_dist(VN.user[i]))) return "LINK NAV/FPL"; }
  return nullptr;
}
bool appr_vpath(double *dev, double *vs, double *tod) {
  const int ti = to_index();
  if (!PWR.on || !POS.valid || !LN.valid || !ti) return false;
  int fi = 0, mi = 0;
  for (int k = 1; k <= FPL.n; k++) { const Item &it = IT(k); if (it.t != IT_WPT) continue; if (it.faf) fi = k; if (it.map && !mi) mi = k; }
  if (!mi || ti > mi) return false;
  auto alt_of = [](const Item &it) { return it.alt.has() && has(it.alt.a1) ? it.alt.a1 : has(it.w.elev) ? it.w.elev + 50 : NIL; };
  double d = LN.dist_to, d_faf_map = 0; int pk = ti;
  for (int k = ti + 1; k <= mi; k++) if (IT(k).t == IT_WPT) { d += gc_dist(IT(pk).w.lat, IT(pk).w.lon, IT(k).w.lat, IT(k).w.lon); pk = k; }
  const double a_map = alt_of(IT(mi)), a_faf = fi && fi < mi ? alt_of(IT(fi)) : NIL;
  if (isnil(a_map)) return false;
  double fpa = 3.0;
  const double vpa = appr_vpa();
  if (has(vpa)) fpa = vpa;
  else if (has(a_faf)) {
    pk = fi; for (int k = fi + 1; k <= mi; k++) if (IT(k).t == IT_WPT) { d_faf_map += gc_dist(IT(pk).w.lat, IT(pk).w.lon, IT(k).w.lat, IT(k).w.lon); pk = k; }
    if (d_faf_map > 0.5) fpa = clamp(std::atan((a_faf - a_map) / (d_faf_map * FT_PER_NM)) * R2D, 2.5, 4.5);
  }
  double path = a_map + d * FT_PER_NM * std::tan(fpa * D2R);
  const bool level = has(a_faf) && path > a_faf;
  if (level) path = a_faf;
  *dev = POS.alt - path;
  *vs = level ? 0 : -std::fmax(POS.gs, 80) * 101.27 * std::tan(fpa * D2R);
  *tod = level ? d - (a_faf - a_map) / (FT_PER_NM * std::tan(fpa * D2R)) : -1;
  return true;
}
bool vnav_set_tgt_vs(double vs, const char **err) {
  static VEnt l[9]; int n = vnav_list(l);
  const VEnt *to = nullptr;
  for (int i = 0; i < n; i++) if (has(l[i].alt)) { to = &l[i]; break; }
  if (!to) { *err = vnav_no_wpt() ? vnav_no_wpt() : "NO VNAV WPT"; return false; }
  if (std::fabs(LN.xtk) > 12.5) { *err = "XTK TOO HIGH"; return false; }
  if (LN.offset != 0) { *err = "CLR SXTK"; return false; }
  double gs = std::fmax(POS.gs, 120);
  double fpa = std::atan(vs / (gs * 101.27)) * R2D;
  if (vs > 6000 || fpa > VN.max_fpa) { *err = "V/S TOO HIGH"; return false; }
  double d = nz(vwpt_dist(*to));
  double dh = POS.alt - e_alt(*to);
  if (dh > 0) {
    double vsr = dh / std::fmax(d / gs * 60, 0.01);
    if (vs < vsr - 10) dlog(1, "VNAV TGT V/S %d below VSR %d: VDEV high", (int)vs, (int)std::floor(vsr));
  }
  VN.vs_set = vs; VN.lock_fpa = fpa; VN.to_e = *to; VN.has_to_e = true; VN.mode = "CRUISE"; VN.tod_msg = false; VN.tod2_msg = false;
  dlog(1, "VNAV TGT V/S %d (FPA %.2f) to %s %s", (int)vs, fpa, itp(to->it)->w.id.c(), fmt_alt(e_alt(*to)));
  return true;
}
// the level-off lead (nm): half the 8 s VS REQ window + 3 s for the AFCS response
static double vnav_lead_nm(double gs) { return gs * 7.0 / 3600; }
bool vnav_vto(int nsel, const char **err) {
  static VEnt l[9]; int n = vnav_list(l);
  if (nsel < 1 || nsel > n || isnil(e_alt(l[nsel - 1]))) { *err = "VTO NOT AVAILABLE"; return false; }
  const VEnt e = l[nsel - 1];
  double d = nz(vwpt_dist(e));
  if (d < 0.5) { *err = "VTO NOT AVAILABLE"; return false; }
  // the path reaches the altitude the level-off lead before the fix (vnav_update): the FPA from here to there
  double fpa = std::atan((POS.alt - e_alt(e)) / (std::fmax(d - vnav_lead_nm(std::fmax(POS.gs, 120)), 0.25) * FT_PER_NM)) * R2D;
  if (fpa > VN.max_fpa) { *err = "FPA TOO STEEP"; return false; }
  VN.n_user = 0;
  for (int i = nsel; i <= n; i++) { VEnt k; k.it = l[i - 1].it; k.off = l[i - 1].off; k.alt = i == nsel ? e_alt(l[i - 1]) : l[i - 1].alt; k.auto_ = i != nsel && l[i - 1].auto_; VN.user[VN.n_user++] = k; }
  VN.lock_fpa = std::fmax(fpa, 0);
  VN.vs_set = std::floor(std::tan(VN.lock_fpa * D2R) * std::fmax(POS.gs, 120) * 101.27 + 0.5);
  VN.vto = true; VN.vto_lat = POS.lat; VN.vto_lon = POS.lon; VN.vto_alt = POS.alt; VN.vto_d0 = d;
  VN.mode = "DESCENT"; VN.to_e = VN.user[0]; VN.has_to_e = true;
  VP().cap = POS.alt; VP().first_it = 0;
  dlog(1, "VNAV VTO %s %s FPA %.2f", itp(e.it)->w.id.c(), fmt_alt(e_alt(e)), fpa);
  return true;
}

struct VC { double d, lo, hi; int it; };
static int vnav_targets(VC *c, int max) {
  int n = 0, ti = to_index();
  if (!ti) return 0;
  int last_k = 0;
  double low = 1e9;   // lowest altitude entered so far: an "at or above" of the plan behind it does not raise the path again
  for (int i = 0; i < VN.n_user && n < max; i++) {   // pilot vertical waypoints: "at" targets; the plan's altitudes as in the plan
    const VEnt &e = VN.user[i];
    const double d = vwpt_dist(e);
    if (!has(d) || d <= 0.05) continue;
    VC v{d, e.alt, e.alt, e.it};
    if (e.auto_) { if (!cons_range(itp(e.it)->alt, &v.lo, &v.hi)) continue; if (v.hi > 1e8) v.lo = std::fmin(v.lo, low); }
    else { if (isnil(e.alt)) continue; low = std::fmin(low, e.alt); }
    c[n++] = v;
    const int k = fpl_index(e.it); if (k > last_k) last_k = k;
  }
  for (int k = last_k ? last_k + 1 : ti; k <= FPL.n && n < max; k++) {   // then the plan's constraints
    const Item &it = IT(k);
    if (it.t == IT_EOA || it.t == IT_DISC) break;
    if (it.t != IT_WPT || it.has_cond || it.proc == "MAP" || !it.alt.has() || isnil(it.alt.a1)) continue;
    const double d = dist_along_to(k);
    if (!has(d) || d <= 0.05) continue;
    VC v{d, -1e9, 1e9, it.uid};
    cons_range(it.alt, &v.lo, &v.hi);
    c[n++] = v;
  }
  for (int i = 1; i < n; i++) for (int j = i; j > 0 && c[j].d < c[j - 1].d; j--) { VC t = c[j]; c[j] = c[j - 1]; c[j - 1] = t; }
  return n;
}
static double vpath_raw(const VPath &P, double d) {
  if (P.n <= 0) return NIL;
  if (P.n == 1) return P.a[0];
  if (d <= P.d[0]) return P.a[0] + (d - P.d[0]) * (P.a[1] - P.a[0]) / std::fmax(P.d[1] - P.d[0], 1e-6);
  for (int k = 1; k < P.n; k++)
    if (d <= P.d[k]) return P.a[k - 1] + (d - P.d[k - 1]) * (P.a[k] - P.a[k - 1]) / std::fmax(P.d[k] - P.d[k - 1], 1e-6);
  return P.a[P.n - 1];
}
static double vpath_at(const VPath &P, double d) { const double v = vpath_raw(P, d); return P.capped && v > P.cap ? P.cap : v; }
static double vpath_below(const VPath &P, double ref) {
  if (P.n <= 0) return -1;
  if (vpath_at(P, 0) < ref) return 0;
  double d0 = 0, a0 = vpath_raw(P, 0);
  for (int k = 0; k < P.n; k++) {
    if (P.d[k] <= 0) continue;
    const double d1 = P.d[k], a1 = P.a[k];
    if (a1 < ref) return d0 + (a0 - ref) / std::fmax(a0 - a1, 1e-6) * (d1 - d0);
    d0 = d1; a0 = a1;
  }
  return -1;
}
static bool leg_vnav_ok() {
  const Item *to = LN.to_it ? itp(LN.to_it) : nullptr;
  if (!to || to->t != IT_WPT || is_floating(to)) return to != nullptr && !is_floating(to);
  static const char *BAD[] = {"VA", "CA", "FA", "VI", "CI", "VD", "CD", "FD", "VR", "CR", "VM", "FM", "HA", "HM"};
  for (const char *b : BAD) if (to->leg == b) return false;
  return true;
}

void vnav_update(double dt) {
  (void)dt;
  int ti = to_index();
  VPath &P = VP();
  VN.tgt_it = 0; VN.has_tgt = false; VN.tgt_alt = NIL; VN.path_tgt = NIL; VN.dist = -1;
  VN.active = false;
  if (VN.mode.empty()) VN.mode = "INACTIVE";
  if (!PWR.on || !POS.valid || !ti || POS.on_ground) {
    if (POS.on_ground && !(VN.mode == "INACTIVE") && PERF.landed) vnav_cancel("landing");
    else if (!POS.on_ground && PWR.on && POS.valid && LN.dr && !(VN.mode == "INACTIVE")) vnav_off("gap");
    VN.tod = -1; VN.vdev = 0; VN.vs_req = 0; P.ok = false; P.n = 0;
    vnav_outputs(); return;
  }
  if (!(VN.mode == "INACTIVE")) {
    const Item *to = itp(LN.to_it);
    if (std::fabs(LN.xtk) > 12.5) { vnav_off("xtk"); msg_add("VNAV DISCONNECT", 1); }
    else if (LN.offset != 0) vnav_off("sxtk");
    else if (PERF.posunc) vnav_off("position uncertain");
    else if (to && (to->leg == "VA" || to->leg == "CA" || to->leg == "FA" || to->leg == "HA")) { vnav_off("leg to an altitude"); msg_add("VNAV DISCONNECT", 1); }
  }
  VN.n_list = vnav_list(VN.list);
  // sequencing frame(s): the distances to the new TO are not settled yet (LN.dist_to still the passed leg's) - a one-frame
  // jump of every along-track distance would make a false TOD / a lost target. Keep the last outputs for 2 updates.
  if (LN.to_it != P.last_to) { P.last_to = LN.to_it; P.settle = 2; }
  if (P.settle > 0 && P.ok && !(VN.mode == "INACTIVE")) {
    P.settle--; VN.active = P.was_active; vnav_outputs(); return;
  }
  P.settle = 0;
  if (!(VN.mode == "INACTIVE") && appr_on_final()) {
    double dev = 0, vs = 0, tod = 0;
    if (!P.was_active || (appr_vpath(&dev, &vs, &tod) && std::fabs(dev) < 175)) { dlog(1, "VNAV: approach path (%.0f ft)", dev); vnav_idle(); }
    else vnav_off("approach path not within 175 ft");
  }
  const double gs = std::fmax(POS.gs, 120);
  // CDU target (first vertical waypoint ahead with an altitude) and the VS required to make it from here
  {
    VEnt *l = VN.list; const int n = VN.n_list;
    for (int i = 0; i < n; i++) if (has(l[i].alt) && nz(vwpt_dist(l[i]), -1) > 0) {
      const double d = vwpt_dist(l[i]);
      VN.tgt_it = l[i].it; VN.tgt = itp(l[i].it)->w; VN.has_tgt = true; VN.tgt_alt = e_alt(l[i]); VN.dist = d;
      double pd = d, pa = VN.tgt_alt;
      for (int j = i + 1; j < n; j++) {
        VEnt &e = l[j]; const double dd = vwpt_dist(e), a = e_alt(e);
        if (has(dd) && has(a)) { e.vsr = (a - pa) / std::fmax((dd - pd) / gs * 60, 0.01); pd = dd; pa = a; } else e.vsr = NIL;
      }
      break;
    }
  }
  P.n = 0; P.ok = false;
  static VC c[64];
  const int nc = VN.mode == "INACTIVE" ? 0 : vnav_targets(c, 64);
  int e = -1;
  for (int i = nc - 1; i >= 0; i--) if (c[i].hi < 1e8) { e = i; break; }
  if (!(VN.mode == "INACTIVE") && e >= 0) {
    const double fpa = clamp(has(VN.lock_fpa) ? VN.lock_fpa : nz(VN.fpa, 3.0), 0.5, VN.max_fpa);
    const double grad = std::tan(fpa * D2R) * FT_PER_NM;   // ft per nm
    double pv[64]; bool corner[64];
    // a level-off at a target (the path level after it) is completed LEAD before the fix: the AFCS rounds the
    // corner over the centred 8 s VS REQ window (+ its lag), which would cross an "at or below" fix up to ~80 ft high
    const double lead = vnav_lead_nm(gs);
    pv[e] = c[e].hi; corner[e] = true;   // last target: its ceiling ("at" / "at or below" / the upper limit of "between")
    for (int i = e - 1; i >= 0; i--) {
      const double line = pv[i + 1] + std::fmax(c[i + 1].d - (corner[i + 1] ? lead : 0) - c[i].d, 0.0) * grad;
      double p = std::fmin(line, c[i].hi);
      corner[i] = line > c[i].hi + 1;
      if (p < c[i].lo) { p = c[i].lo; corner[i] = false; }
      pv[i] = p;
    }
    // first target passed (DESCENT): its path altitude caps the path from here on
    if (VN.mode == "DESCENT" && P.first_it && P.first_it != c[0].it) {
      const int k = fpl_index(P.first_it);
      const double d = k ? dist_along_to(k) : NIL;
      if (!(has(d) && d > 0.05) && has(P.first_alt)) P.cap = has(P.cap) ? std::fmin(P.cap, P.first_alt) : P.first_alt;
    }
    P.first_it = c[0].it; P.first_alt = pv[0];
    // polyline: aircraft (on the line into the first target), level-off points, targets
    P.d[0] = 0; P.a[0] = pv[0] + std::fmax(c[0].d - (corner[0] ? lead : 0), 0.0) * grad; P.n = 1;
    for (int i = 0; i <= e && P.n < 70; i++) {
      const double ci = c[i].d - (corner[i] ? lead : 0);   // where the path reaches the target's altitude
      if (i > 0) {
        const double dh = pv[i - 1] - pv[i], dd = ci - c[i - 1].d;
        if (dh >= 0 && dh < dd * grad - 1) { P.d[P.n] = ci - dh / grad; P.a[P.n] = pv[i - 1]; P.n++; }
      }
      if (corner[i] && ci > P.d[P.n - 1] + 1e-3) { P.d[P.n] = ci; P.a[P.n] = pv[i]; P.n++; }
      P.d[P.n] = c[i].d; P.a[P.n] = pv[i]; P.n++;
    }
    P.ok = true;
    VN.cur_fpa = fpa;
    VN.tgt_vs = -std::floor(std::tan(fpa * D2R) * gs * 101.27 + 0.5);
    P.capped = VN.mode == "DESCENT" && has(P.cap);
    const double here = vpath_at(P, 0);
    // CRUISE -> DESCENT at the top of descent (the path line reaches the aircraft)
    if (VN.mode == "CRUISE" && here <= POS.alt + 50) {
      VN.mode = "DESCENT"; P.cap = POS.alt; dlog(1, "VNAV DESCENT at TOD (path %.0f ft, %s)", here, fmt_alt(POS.alt));
    }
    P.capped = VN.mode == "DESCENT" && has(P.cap);   // the path never rises above the last vertical point passed
    VN.path_tgt = P.capped ? std::fmin(pv[0], P.cap) : pv[0];
    const double tau = 8.0, dl = gs * tau / 3600;   // centred window: the path's vertical speed here
    const double p0 = vpath_at(P, 0);
    VN.vdev = POS.alt - p0;
    VN.vs_req = (vpath_at(P, dl / 2) - vpath_at(P, -dl / 2)) / (tau / 60);
    const double pv0 = P.capped ? std::fmax(std::fmin(pv[0], P.cap), c[0].lo) : pv[0];
    if (VN.mode == "DESCENT" && pv0 > POS.alt + 200) {
      vnav_off("climb segment"); msg_add("VNAV DISCONNECT", 1);
      VN.tod = -1; VN.vdev = 0; VN.vs_req = 0; VN.phase = "CRZ"; VN.cur_fpa = NIL;
      vnav_build_profile(); vnav_outputs(); return;
    }
    // TOD: where the path first goes below the present level (cruise: below the aircraft; descent: the end of a level piece)
    double tod = -1;
    if (VN.mode == "CRUISE") tod = vpath_below(P, POS.alt);
    else if (std::fabs(VN.vs_req) < 100 && std::fabs(VN.vdev) < 300) tod = vpath_below(P, p0 - 1);
    VN.tod = tod > 0.05 ? tod : -1;
    P.tod_s = VN.tod > 0 ? VN.tod / gs * 3600 : -1;
    P.next_s = c[0].d / gs * 3600;
    const bool leg_ok = leg_vnav_ok();
    VN.active = leg_ok && (VN.mode == "DESCENT" || (VN.mode == "CRUISE" && P.tod_s > 0 && P.tod_s <= 120));
    VN.phase = VN.mode == "DESCENT" ? "DES" : "CRZ";
    if (VN.mode == "CRUISE" && P.tod_s > 0) {
      if (P.tod_s < 120 && !VN.tod2_msg) { VN.tod2_msg = true; msg_add("TOP OF DESCENT ALERT", 1); }
      if (P.tod_s < 15 && !VN.tod_msg) { VN.tod_msg = true; msg_add("VPATH CAPTURE", 1); }
    }
    if (VN.mode == "DESCENT" && P.next_s < 15 && !VN.wpt_msg) { VN.wpt_msg = c[0].it; msg_add("VERTICAL WPT ALERT", 1); }
    if (VN.wpt_msg && VN.wpt_msg != c[0].it) VN.wpt_msg = 0;
  } else {
    VN.tod = -1; VN.vdev = 0; VN.vs_req = 0; VN.phase = "CRZ"; VN.cur_fpa = NIL;
    P.first_it = 0; P.tod_s = P.next_s = -1;
    if (!(VN.mode == "INACTIVE")) VN.mode = "CRUISE";
  }
  P.was_active = VN.active;
  vnav_build_profile();
  vnav_outputs();
  dbg_set(10, VN.vdev); dbg_set(11, VN.vs_req); dbg_set(12, VN.tod);
}
void vnav_outputs() {
  if (FMS_ID != fms_nav_id()) return;
  set(D_fms_vnav_active, b2i(VN.active));
  set(D_fms_vdev_ft, VN.vdev);
  set(D_fms_vs_req, VN.vs_req);
  set(D_fms_tod_nm, VN.tod);
  set(D_fms_sc_tgt_vs, VN.tgt_vs);
  set(D_fms_sc_gs, POS.gs);
  set(D_fms_sc_trk, POS.trk); set(D_fms_sc_tas, POS.tas); set(D_fms_sc_mach, POS.mach);
}
void vnav_build_profile() {
  int n = 0;
  int ti = to_index();
  if (ti) {
    double d = LN.dist_to;
    const Wpt *prev = &IT(ti).w;
    for (int k = ti; k <= FPL.n && n < 120; k++) {
      const Item &it = IT(k);
      if (it.t == IT_WPT) {
        if (k > ti) { d += gc_dist(prev->lat, prev->lon, it.w.lat, it.w.lon); prev = &it.w; }
        VProf &p = VN.profile[n++];
        p.d = d; p.id = it.w.id; p.c = it.alt; p.alt = cons_any(it.alt); p.k = k;
        if (d > 400) break;
      } else if (it.t == IT_EOA) break;
    }
  }
  VN.n_prof = n;
}

// ---------------------------------------------------------------- fuel / performance
static void status_messages(double dt) {
  if (SETTINGS.gps_desel || !POS.valid) PERF.dr_t += dt; else { PERF.dr_t = 0; PERF.posunc = false; }
  if (PERF.dr_t > 28 * 30 && !PERF.posunc) { PERF.posunc = true; msg_add("POSITION UNCERTAIN", 1); }
  if (has(SETTINGS.man_var) && std::fabs(norm180(SETTINGS.man_var - POS.magvar_auto)) > 3) {
    if (!PERF.varw) { PERF.varw = true; msg_add("VARIATION WARNING", 1); }
  } else PERF.varw = false;
  if (!PERF.dbchk) {   // once, as soon as the dates are known
    // NAVDB.eff "...- DD/MON/YYYY": AIRAC end before the simulator date (day of year of the sim year)
    const char *eff = navdb::eff();
    const char *dash = std::strchr(eff ? eff : "", '-');
    int d = 0, y = 0; char mo[8] = "";
    if (dash && std::sscanf(dash + 1, " %d/%3[A-Za-z]/%d", &d, mo, &y) == 3) {
      PERF.dbchk = true;
      static const char *MON[] = {"JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC"};
      int m = 0;
      for (int i = 0; i < 12; i++) { char u[4]; for (int k = 0; k < 3; k++) u[k] = (char)((mo[k] >= 'a' && mo[k] <= 'z') ? mo[k] - 32 : mo[k]); u[3] = 0; if (!std::strcmp(u, MON[i])) m = i + 1; }
      if (m) {
        // compare as (year, day of year): sim date = current sim year + local_date_days
        static const int CUM[] = {0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334};
        double doy = sim("sim/time/local_date_days");
        double sim_year = sim("sim/time/local_date_year");   // MSFS: E:ZULU YEAR
        if (isnil(sim_year) || sim_year < 2000) sim_year = y;
        double exp_key = y * 400.0 + CUM[m - 1] + (m > 2 && y % 4 == 0 ? 1 : 0) + d;
        double now_key = sim_year * 400.0 + doy + 1;
        if (now_key > exp_key) msg_add("DATABASE EXPIRED", 1);
      }
    }
  }
}
void perf_update(double dt) {
  if (!POS.valid) { status_messages(dt); return; }
  status_messages(dt);
  bool running = POS.ff > 50;
  PERF.used_apu += POS.ff_apu * dt / 3600;
  if (running && isnil(FUELD.start_fob)) { FUELD.start_fob = POS.fob + PERF.used_apu; PERF.block_start = POS.zulu; dlog(1, "fuel: engines running, FOB %.0f kg", POS.fob); }
  PERF.used = has(FUELD.start_fob) ? std::fmax(0, FUELD.start_fob - POS.fob) : PERF.used_apu;
  for (int e = 0; e < NENG; e++) {
    double v = POS.ffe[e];
    if (has(FUELD.start_fob)) PERF.used_e[e] += v * dt / 3600;
    double sensor = POS.ffs[e];
    if (!POS.on_ground && sensor < 5 && isnil(FUELD.ff_man[e])) {
      PERF.ff_zero[e] += dt;
      if (PERF.ff_zero[e] > 240 && !PERF.ff_fail[e]) { PERF.ff_fail[e] = true; msg_add("FUEL FLOW FAIL", 1); }
    } else { PERF.ff_zero[e] = 0; PERF.ff_fail[e] = false; }
  }
  double gs = std::fmax(POS.gs, 1);
  PERF.dist_dest = dist_to_dest();
  if (has(PERF.dist_dest) && POS.gs > 60) {
    PERF.ete_dest = PERF.dist_dest / gs * 60;
    PERF.eta_dest = lua_mod(POS.zulu + PERF.ete_dest * 60, 86400);
    PERF.fuel_dest = POS.fob - POS.ff * PERF.ete_dest / 60;
  } else { PERF.ete_dest = NIL; PERF.eta_dest = NIL; PERF.fuel_dest = NIL; }
  if (POS.ff > 50) { PERF.endur = POS.fob / POS.ff * 60; PERF.range = PERF.endur / 60 * gs; }
  else { PERF.endur = NIL; PERF.range = NIL; }
  PERF.gw = FUELD.init ? ((has(FUELD.zfw_man) ? FUELD.zfw_man : (FUELD.bow + FUELD.pax * FUELD.pax_wt + FUELD.cargo)) + POS.fob) : POS.gw;
  PERF.lw = has(PERF.fuel_dest) ? (PERF.gw - (POS.fob - PERF.fuel_dest)) : NIL;
  if (!POS.on_ground) {
    PERF.airborne_t += dt;
    PERF.esad += POS.tas * dt / 3600;
    if ((isnil(PERF.takeoff_z) || PERF.landed) && isnil(LN.fr_z)) LN.fr_z = POS.zulu;   // lift-off: time of the first FR point
    if (isnil(PERF.takeoff_z) && !FUELD.fob_conf) msg_add("FUEL NOT CONFIRMED", 1);
    if (isnil(PERF.takeoff_z)) { PERF.takeoff_z = POS.zulu; PERF.takeoff_fuel = POS.fob; dlog(1, "takeoff at %s", fmt_zulu(POS.zulu)); }
    PERF.landed = false;
  } else if (PERF.airborne_t > 300 && POS.gs < 40 && !PERF.landed) {
    PERF.landed = true;
    PERF.land_z = POS.zulu;
    PERF.trip_fuel = (has(PERF.takeoff_fuel) ? PERF.takeoff_fuel : POS.fob) - POS.fob;
    dlog(1, "landed at %s, trip fuel %.0f kg", fmt_zulu(POS.zulu), PERF.trip_fuel);
    goto_page("LANDING");
  }
  dbg_set(28, POS.on_ground ? 0 : (VN.phase == "DES" ? 3 : 2));
}

}  // namespace fms
}  // namespace avx
}  // namespace dh8
