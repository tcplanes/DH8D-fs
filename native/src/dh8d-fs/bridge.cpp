#include "dh8d.h"
#include "nav.h"
#include "../gfx/screens.h"
#include "../sys/avx/avx_screens.h"
#include "../sys/avx/fms.h"
#include <cstdio>

namespace dh8d {

static void init() {
  dh8::set(dh8::D_anim_show_gns, 4);
  dh8::set(dh8::D_b2_kontur_on, 0);
}

static int coupled_fms() { return S.ap.nav_src[S.ap.cpl_right ? 1 : 0] == 3 ? 2 : 1; }

static void update() {
  using namespace dh8;
  set(D_anim_show_gns, 4);                                     // FMS face
  const bool cdu1 = S.di.cdu_pwr[0], cdu2 = S.di.cdu_pwr[1];
  set(D_switchers_ovhd_kln_on, cdu1 || cdu2 ? 1 : 0);          // FMS master
  set(D_elec_bus27_volt_right, cdu1 ? S.el.v_l_main : 0);      // FMS1 supply (L MAIN) (right 27 V bus of the core)
  set(D_elec_bus27_volt_left, cdu2 ? S.el.v_r_main : 0);       // FMS2 supply (R MAIN) (left 27 V bus)
  set(D_elec_bus36_volt_pts250_2, cdu1 || cdu2 ? 36 : 0);
  set(D_elec_bus115_1_volt, cdu1 || cdu2 ? 115 : 0);
  set(D_switchers_nav_select, S.ap.nav_src[S.ap.cpl_right ? 1 : 0] >= 2 ? 1 : 0);
  // which FMS drives the steering outputs (fms_fms2 fms_nav_id: nav_src 1 = FMS2); the guard "cap" is kept open so the
  // selector logic of the core does not undo the write
  set(D_fms_nav_src_cap, 1);
  set(D_fms_nav_src, coupled_fms() == 2 ? 1 : 0);
}

void fms_go_around() {
  using namespace dh8::avx::fms;
  FmsWith w(coupled_fms());
  const char *e = nullptr;
  if (LN.appr == 2 && lnav_missed_appr(&e)) dh8::log("dh8d fms: missed approach (GA)");
}

FmsMap FMSM;
FmsView FMSVN[2];   // per FMS (ND: left FMS 1, right FMS 2)
FmsMap FMSMN[2];

// the view of the FMS whose context is current (FmsWith)
static void view_of(FmsView &v) {
  using namespace dh8::avx::fms;
  v.on = PWR.on && POS.valid;
  // the steering is valid whenever the FMS navigates a leg it shows on the CDU (position known), a DIRECT TO flown before INIT ACCEPT included
  v.lnav_valid = v.on && LN.valid;
  v.roll_cmd = v.lnav_valid ? LN.roll : 0;
  v.xtk_nm = LN.xtk; v.dtk = LN.dtk; v.dist_nm = LN.dist_to; v.fs_nm = LN.fs; v.hsi_xtk_nm = LN.hsi_xtk; v.hsi_dtk = LN.hsi_dtk;
  if (LN.mode == "HDG") v.mode = LN.hdg_icpt ? 3 : 2;
  else if (LN.mode == "HOLD") v.mode = 4;
  else if (LN.mode == "PVOR") v.mode = 5;
  else if (LN.mode == "FPL" || LN.mode == "DTO") v.mode = 1;
  else v.mode = LN.to_it ? 1 : 0;
  v.appr = LN.appr;
  v.wpt_alert = dh8::get(dh8::D_fms_wpt_alert) > 0.5;
  const int ti = LN.to_it ? fpl_index(LN.to_it) : 0;
  std::snprintf(v.to_id, sizeof v.to_id, "%s", ti ? IT(ti).w.id.s : "");
  v.vnav_valid = v.on && VN.active;
  v.vdev_ft = VN.vdev; v.vs_req = VN.vs_req; v.tod_nm = VN.tod;
  v.vnav_tgt = v.vnav_valid && has(VN.path_tgt) ? VN.path_tgt : 0;
  // FMS approach active: the enroute VNAV ends there; the vertical path of the final segment = a straight path
  // onto the missed approach point at its altitude, level at the FAF altitude before the FAF. Angle from the FAF and MAP
  // altitudes of the procedure (2.5 .. 4.5 deg), else 3 deg.
  if (v.on && LN.appr == 2 && LN.valid && ti) {
    int fi = 0, mi = 0;
    for (int k = 1; k <= FPL.n; k++) { const Item &it = IT(k); if (it.t != IT_WPT) continue; if (it.faf) fi = k; if (it.map && !mi) mi = k; }
    if (mi && ti <= mi) {
      auto alt_of = [](const Item &it) { return it.alt.has() && has(it.alt.a1) ? it.alt.a1 : has(it.w.elev) ? it.w.elev + 50 : NIL; };
      double d = LN.dist_to, d_faf_map = 0; int pk = ti;
      for (int k = ti + 1; k <= mi; k++) if (IT(k).t == IT_WPT) { d += gc_dist(IT(pk).w.lat, IT(pk).w.lon, IT(k).w.lat, IT(k).w.lon); pk = k; }
      const double a_map = alt_of(IT(mi)), a_faf = fi && fi < mi ? alt_of(IT(fi)) : NIL;
      if (has(a_map)) {
        double fpa = 3.0;
        const double vpa = appr_vpa();   // the published vertical path angle of the approach (CIFP)
        if (has(vpa)) fpa = vpa;
        else if (has(a_faf)) {
          pk = fi; for (int k = fi + 1; k <= mi; k++) if (IT(k).t == IT_WPT) { d_faf_map += gc_dist(IT(pk).w.lat, IT(pk).w.lon, IT(k).w.lat, IT(k).w.lon); pk = k; }
          if (d_faf_map > 0.5) fpa = clamp(std::atan((a_faf - a_map) / (d_faf_map * FT_PER_NM)) * 57.2958, 2.5, 4.5);
        }
        double path = a_map + d * FT_PER_NM * std::tan(fpa / 57.2958);
        const bool level = has(a_faf) && path > a_faf;          // before the descent point: level at the FAF altitude
        if (level) path = a_faf;
        v.vnav_valid = true; v.vnav_tgt = 0; v.vdev_ft = POS.alt - path;
        v.vs_req = level ? 0 : -std::fmax(POS.gs, 80) * 101.27 * std::tan(fpa / 57.2958);
        v.tod_nm = level ? d - (a_faf - a_map) / (FT_PER_NM * std::tan(fpa / 57.2958)) : -1;
      }
    }
  }
  v.ete_min = v.lnav_valid ? LN.ete : 0;
  v.offs_nm = v.lnav_valid ? LN.offset : 0;
}

// the map of the FMS whose context is current (nav.h FmsMap: the plan as the FMS holds it), v = its view_of()
static void map_of(FmsMap &m, const FmsView &v) {
  using namespace dh8::avx::fms;
  m.n = 0; m.to_idx = -1; m.n_turn = 0;
  bool gap = false;
  if (PWR.on) for (int k = 1; k <= FPL.n && m.n < 160; k++) {
    const Item &it = IT(k);
    if (it.t == IT_DISC) { gap = true; continue; }
    if (it.t != IT_WPT) continue;
    // DIRECT TO from the present position (or a point off the plan): the active leg starts at the DTO origin,
    // not at the previous plan waypoint. The origin goes in before the TO (FMF_DTO: no symbol, no leg drawn into it) so
    // the map draws the magenta leg origin -> TO.
    if (LN.to_it && it.uid == LN.to_it && !LN.fr_it && LN.has_fr_pt && m.n < 159) {
      FmsMapPt &o = m.pt[m.n];
      o = FmsMapPt{}; o.lat = LN.fr_pt.lat; o.lon = LN.fr_pt.lon; std::snprintf(o.id, sizeof o.id, "%s", LN.fr_pt.id.c());
      o.flags = FMF_DTO | FMF_FROM | FMF_GAP_BEFORE;
      m.n++; gap = false;
      if (const int np = LN.fr_pt.arc_n / 2; np > 1 && LN.dto_dir) {   // the turn itself, at most 64 points
        const int st = (np + 61) / 62;
        for (int q = 0; q < np && m.n_turn < 63; q += st) { m.turn[2 * m.n_turn] = LN.fr_pt.arc[2 * q]; m.turn[2 * m.n_turn + 1] = LN.fr_pt.arc[2 * q + 1]; m.n_turn++; }
        m.turn[2 * m.n_turn] = LN.fr_pt.lat; m.turn[2 * m.n_turn + 1] = LN.fr_pt.lon; m.n_turn++;
      }
    }
    FmsMapPt &p = m.pt[m.n];
    p.lat = it.w.lat; p.lon = it.w.lon; std::snprintf(p.id, sizeof p.id, "%s", it.w.id.s);
    p.flags = (gap ? FMF_GAP_BEFORE : 0) | (it.proc == "APP" ? FMF_APPR : 0) | (it.proc == "MAP" ? FMF_MISSED : 0) |
              (it.ovfly ? FMF_OVERFLY : 0) | (it.faf ? FMF_FAF : 0) | (it.map ? FMF_MAP : 0) | (it.hold.has ? FMF_HOLD : 0) | (it.byp ? FMF_BYP : 0);
    if (LN.to_it && it.uid == LN.to_it) { p.flags |= FMF_TO; m.to_idx = m.n; }
    if (LN.fr_it && it.uid == LN.fr_it) p.flags |= FMF_FROM;
    p.alt_kind = it.alt.has() && has(it.alt.a1) ? it.alt.d : 0; p.alt_ft = p.alt_kind ? it.alt.a1 : 0;
    p.arc_lat = p.arc_lon = p.arc_r_nm = 0; p.arc_dir = 0;
    if (it.arc.has && !(LN.dto_dct && LN.dto_dct == it.uid && it.uid == LN.to_it)) { p.flags |= FMF_ARC; p.arc_lat = it.arc.c.lat; p.arc_lon = it.arc.c.lon; p.arc_r_nm = it.arc.r; p.arc_dir = it.arc.dir; }
    gap = false; m.n++;
  }
  const Hold &h = LN.hold;
  m.hold = PWR.on && LN.has_hold && has(h.inbd_true); m.hold_active = m.hold && h.active;
  m.hold_lat = h.fix.lat; m.hold_lon = h.fix.lon; m.hold_inbd_true = m.hold ? h.inbd_true : 0; m.hold_turn = h.turn;
  m.hold_len_nm = has(h.L) ? h.L : has(h.leg_nm) ? h.leg_nm : 0; m.hold_r_nm = has(h.R) ? h.R : 0;
  m.tod_valid = v.vnav_valid && v.tod_nm > 0; m.tod_nm = m.tod_valid ? v.tod_nm : 0;
  m.vnav = v.vnav_valid; m.vdev_ft = v.vdev_ft; m.appr = LN.appr; m.missed = LN.appr_missed;
}

static void fms_view() {
  using namespace dh8::avx::fms;
  FmsView &v = FMSV;
  const int cf = coupled_fms();
  FmsWith w(cf);
  view_of(v);
  // test / training hook: L:DH8D_FMS_VTO_ALT = altitude (ft) -> vertical direct-to the TO waypoint at that altitude
  { static int l_vto = -1; if (l_vto < 0) l_vto = lv("DH8D_FMS_VTO_ALT");
    const double a = lvg(l_vto);
    if (a > 0) { lvs(l_vto, 0); if (LN.to_it) { const char *e = nullptr; vnav_set_manual(LN.to_it, a, 0); if (!vnav_vto(1, &e)) dh8::log("dh8d fms: VTO refused (%s)", e ? e : "-"); } } }
  // map view (nav.h FmsMap): the plan as the coupled FMS holds it
  {
    FmsMap &m = FMSM;
    map_of(m, v);
    static int l_n = -1, l_to, l_hold, l_dto; if (l_n < 0) { l_n = lv("DH8D_FMS_MAP_N"); l_to = lv("DH8D_FMS_MAP_TO"); l_hold = lv("DH8D_FMS_MAP_HOLD"); l_dto = lv("DH8D_FMS_MAP_DTO"); }
    // (DH8D_FMS_MAP_N counts the plan waypoints; DH8D_FMS_MAP_DTO = 1 when the DTO origin point precedes the TO in the map list)
    const bool dto_pt = m.to_idx > 0 && (m.pt[m.to_idx - 1].flags & FMF_DTO);
    lvs(l_n, m.n - (dto_pt ? 1 : 0)); lvs(l_to, m.to_idx); lvs(l_hold, m.hold_active ? 2 : m.hold ? 1 : 0); lvs(l_dto, dto_pt ? 1 : 0);
  }
  // L:vars for the model / tests: DH8D_FMS_LNAV (valid), _ROLL (deg), _XTK (nm), _DTK, _DIST (nm), _MODE (FmsView.mode)
  static int l_val = -1, l_roll, l_xtk, l_dtk, l_dist, l_mode, l_dbg, l_vnav, l_vdev;
  if (l_val < 0) {
    l_val = lv("DH8D_FMS_LNAV"); l_roll = lv("DH8D_FMS_ROLL"); l_xtk = lv("DH8D_FMS_XTK"); l_dtk = lv("DH8D_FMS_DTK"); l_dist = lv("DH8D_FMS_DIST");
    l_mode = lv("DH8D_FMS_MODE"); l_dbg = lv("DH8D_FMS_DEBUG"); l_vnav = lv("DH8D_FMS_VNAV"); l_vdev = lv("DH8D_FMS_VDEV");
  }
  lvs(l_val, v.lnav_valid); lvs(l_roll, std::round(v.roll_cmd * 100) / 100); lvs(l_xtk, std::round(v.xtk_nm * 1000) / 1000);
  lvs(l_dtk, std::round(v.dtk * 10) / 10); lvs(l_dist, std::round(v.dist_nm * 100) / 100); lvs(l_mode, v.mode);
  lvs(l_vnav, v.vnav_valid); lvs(l_vdev, std::round(v.vdev_ft));
  { static int l_hx = -1, l_hd; if (l_hx < 0) { l_hx = lv("DH8D_FMS_HSI_XTK"); l_hd = lv("DH8D_FMS_HSI_DTK"); }   // tests: new leg's values in a turn
    lvs(l_hx, std::round(v.hsi_xtk_nm * 1000) / 1000); lvs(l_hd, std::round(v.hsi_dtk * 10) / 10); }
  { static int l_vsr = -1; if (l_vsr < 0) l_vsr = lv("DH8D_FMS_VSREQ"); lvs(l_vsr, std::round(v.vs_req)); }
  // the view + map of each FMS for its ND (the coupled one is
  // FMSV / FMSM; the other FMS is read in its own context). Each FMS has its own plan (the same one with FMS sync on); FMS 2 empty or off
  // = no route on the right ND. FMSV / FMSM (AFCS, PFD, DH8D_FMS_* probes) stay the coupled FMS.
  for (int f = 1; f <= 2; f++) {
    if (f == cf) { FMSVN[f - 1] = v; FMSMN[f - 1] = FMSM; continue; }
    FmsWith wf(f);
    view_of(FMSVN[f - 1]); map_of(FMSMN[f - 1], FMSVN[f - 1]);
  }
  // FMS log level (tests: 1 = event log lines)
  static int dbg = -1; if (dbg < 0) dbg = dh8::dyn("dh8/custom/fms/debug", 'i');
  const double want = lvg(l_dbg); if (dh8::get((dh8::D)dbg) != want) dh8::set((dh8::D)dbg, want);
}

}  // namespace dh8d

DH8D_SYSTEM(bridge, ::dh8d::O_BRIDGE, ::dh8d::init, ::dh8d::update)
DH8D_SYSTEM(bridge_fms, ::dh8d::O_AFCS - 8, nullptr, ::dh8d::fms_view)

namespace dh8 {
// hw_yoke* live in fcs.cpp (pitch / roll servo)
void hw_trim_step(int, int) {}
void hw_trim_set(int, double) {}
namespace avx {
const TcasScreen &tcas_screen() { static TcasScreen s{}; return s; }
}
namespace scr {
static const NdFms *g_ndfms = nullptr;
void set_nd_fms(const NdFms *f) { g_ndfms = f; }
const NdFms *nd_fms() { return g_ndfms; }
}
}  // namespace dh8
