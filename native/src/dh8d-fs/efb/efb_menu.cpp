#include <cmath>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "../rec.h"
#include "../../core/core_int.h"
#include "../../sys/avx/fms_ctx.h"

namespace dh8d {
namespace efb {
const dh8::avx::fms::PlanRoute &route_plan();
namespace menu {
namespace fms = dh8::avx::fms;

enum Cmd {
  M_PAX = 1, M_CARGO, M_FUEL, M_PRESET, M_LOAD_NOW, M_BOARD, M_DEBOARD, M_REFUEL,
  M_STATE = 10, M_STATE_CANCEL, M_DOOR, M_GPU, M_CHOCKS, M_TUG, M_TUG_STEER,
  M_TEXT = 20, M_DL_ON, M_OFP, M_OFP_LOAD, M_OFP_PERF, M_UPLINK, M_OFP_NOW,
  M_OPT = 30, M_SLOT_LOAD, M_SLOT_SAVE, M_IMPORT = 33,
};

// ---- options: ARG2 = index, ARG = value; published as L:DH8D_M_O<index> (the panel's OPT table has the same order)
static const int kFailLv[4] = {0, 2, 1, 3};   // Off / Low / Medium / High -> SET.rnd_fail (efb_settings.cpp)
static int fail_level() { for (int k = 0; k < 4; k++) if (kFailLv[k] == SET.rnd_fail) return k; return 0; }
static int ivol(double x) { return (int)std::lround(clamp(x, 0, 1) * 100); }
static void yoke(int i, double x) { SET.yoke_hide[i] = x > 0.5; lset(i ? "XMLVAR_YokeHidden2" : "XMLVAR_YokeHidden1", SET.yoke_hide[i]); }
static int pick(double x, int lo, int hi) { return (int)clamp(std::floor(x + 0.5), lo, hi); }
struct Opt { double (*get)(); void (*set)(double); };
static const Opt kOpt[] = {
  /* 0*/ {[]() -> double { return SET.units_lb; }, [](double x) { SET.units_lb = pick(x, 0, 1); }},
  /* 1*/ {[]() -> double { return SET.baro_in; }, [](double x) { SET.baro_in = pick(x, 0, 1); }},
  /* 2*/ {[]() -> double { return SET.fd_single; }, [](double x) { SET.fd_single = pick(x, 0, 1); }},
  /* 3*/ {[]() -> double { return SET.steep; }, [](double x) { SET.steep = pick(x, 0, 1); }},
  /* 4*/ {[]() -> double { return SET.plate; }, [](double x) { SET.plate = pick(x, 0, 2); }},
  /* 5*/ {[]() -> double { return SET.spd_hide; }, [](double x) { SET.spd_hide = pick(x, 0, 1); }},
  /* 6*/ {[]() -> double { return SET.card_hide; }, [](double x) { SET.card_hide = pick(x, 0, 1); }},
  /* 7*/ {[]() -> double { return SET.sync_baro; }, [](double x) { SET.sync_baro = pick(x, 0, 2); }},
  /* 8*/ {[]() -> double { return SET.sync_mins; }, [](double x) { SET.sync_mins = pick(x, 0, 2); }},
  /* 9*/ {[]() -> double { return SET.sync_lights; }, [](double x) { SET.sync_lights = pick(x, 0, 2); }},
  /*10*/ {[]() -> double { return fms::SETTINGS.dual_sync ? 1 : 0; }, [](double x) { fms::fms_sync_option(x > 0.5); }},
  /*11*/ {[]() -> double { return SET.yoke_hide[0]; }, [](double x) { yoke(0, x); }},
  /*12*/ {[]() -> double { return SET.yoke_hide[1]; }, [](double x) { yoke(1, x); }},
  /*13*/ {[]() -> double { return SET.yoke_wear; }, [](double x) { SET.yoke_wear = pick(x, 0, 2); }},
  /*14*/ {[]() -> double { return fail_level(); }, [](double x) { SET.rnd_fail = kFailLv[pick(x, 0, 3)]; }},
  /*15*/ {[]() -> double { return ivol(SET.vol_all); }, [](double x) { SET.vol_all = pick(x, 0, 100) / 100.0; }},
  /*16*/ {[]() -> double { return ivol(SET.vol_eng); }, [](double x) { SET.vol_eng = pick(x, 0, 100) / 100.0; }},
  /*17*/ {[]() -> double { return ivol(SET.vol_env); }, [](double x) { SET.vol_env = pick(x, 0, 100) / 100.0; }},
  /*18*/ {[]() -> double { return SET.wt_var; }, [](double x) { SET.wt_var = pick(x, 0, kWtVarN - 1); }},
  /*19*/ {[]() -> double { return SET.pax_kg; }, [](double x) { SET.pax_kg = pick(x, 60, 110); }},
  /*20*/ {[]() -> double { return SET.bag_kg; }, [](double x) { SET.bag_kg = pick(x, 0, 30); }},
  /*21*/ {[]() -> double { return SET.def_state; }, [](double x) { const int n = pick(x, -1, LOAD_SLOT + SLOT_N - 1); if (n <= ST_TAXI || (n >= LOAD_SLOT && slot_info(n - LOAD_SLOT).used)) SET.def_state = n; }},
  /*22*/ {[]() -> double { return SET.mtop; }, [](double x) { SET.mtop = pick(x, 0, 1); }},
  /*23*/ {[]() -> double { return SET.ext_hal; }, [](double x) { SET.ext_hal = pick(x, 0, 1); }},
  /*24*/ {[]() -> double { return SET.clip_hide; }, [](double x) { SET.clip_hide = pick(x, 0, 1); }},
  /*25*/ {[]() -> double { return SET.hub_blk; }, [](double x) { SET.hub_blk = pick(x, 0, 1); }},
  /*26*/ {[]() -> double { return SET.fms_apu; }, [](double x) { SET.fms_apu = pick(x, 0, 1); }},
  /*27*/ {[]() -> double { return SET.sb_hide; }, [](double x) { SET.sb_hide = pick(x, 0, 1); }},
};
constexpr int N_OPT = (int)(sizeof kOpt / sizeof *kOpt);

// ---- status
enum St { PAX, CARGO, FUEL, ZFW, TOW, LW, CG_Z, CG_T, CG_MIN, TRIM, WARN, L_ZFW, L_TOW, L_FUEL, L_PAX, L_CG, BRD, BRDP, REFU, TGT, JOB, JOBP, CAN, DOORS_M, GPU, CHK,
          TUGS, TUGV, TUGD, GSX, GSX_B, GSX_D, GSX_R, GSX_P, LINK, UNREAD, FLT_A, FLT_B, SBID, OFPS, ORIG, DEST, O_BLK, O_PAX, O_ETE, UPL, ENG, PARKED, GPU_DC, GPU_AC, SL_USED, SL_CAN, SL_POS, SL_SAVE, FPS, SB0, SB1, SB2, SB3, SB4, SB5, RTE, N_ST };
static const char *const kSt[N_ST] = {
  "PAX", "CARGO", "FUEL", "ZFW", "TOW", "LW", "CG_Z", "CG_T", "CG_MIN", "TRIM", "WARN", "L_ZFW", "L_TOW", "L_FUEL", "L_PAX", "L_CG", "BRD", "BRDP", "REFU", "TGT", "JOB", "JOBP", "CAN", "DOORS", "GPU",
  "CHK", "TUGS", "TUGV", "TUGD", "GSX", "GSX_B", "GSX_D", "GSX_R", "GSX_P", "LINK", "UNREAD", "FLT_A", "FLT_B", "SBID", "OFP", "ORIG", "DEST", "O_BLK", "O_PAX", "O_ETE", "UPL", "ENG", "PARKED", "GPU_DC", "GPU_AC", "SL_USED", "SL_CAN", "SL_POS", "SL_SAVE", "FPS", "SB0", "SB1", "SB2", "SB3", "SB4", "SB5", "RTE"};
static int l_cmd, l_arg, l_arg2, l_ack, l_ready, l_st[N_ST], l_opt[N_OPT];
constexpr int NAME_P = (SLOT_NAME + 6) / 7;                                       // names of the saved states: 7 characters of 7 bit per variable
static int l_nm[SLOT_N][NAME_P]; static double nm_sent[SLOT_N][NAME_P];
static double sent[N_ST], opt_sent[N_OPT], t_pub, ack;
static AV a_comb[2] = {{"GENERAL ENG COMBUSTION", "bool", 1}, {"GENERAL ENG COMBUSTION", "bool", 2}};

static void init() {
  char n[32];
  l_cmd = lv("DH8D_M_CMD"); l_arg = lv("DH8D_M_ARG"); l_arg2 = lv("DH8D_M_ARG2"); l_ack = lv("DH8D_M_ACK"); l_ready = lv("DH8D_M_READY");
  for (int i = 0; i < N_ST; i++) { std::snprintf(n, sizeof n, "DH8D_M_%s", kSt[i]); l_st[i] = lv(n); sent[i] = -1e9; }
  for (int i = 0; i < N_OPT; i++) { std::snprintf(n, sizeof n, "DH8D_M_O%d", i); l_opt[i] = lv(n); opt_sent[i] = -1e9; }
  for (int i = 0; i < SLOT_N; i++) for (int p = 0; p < NAME_P; p++) { std::snprintf(n, sizeof n, "DH8D_M_SN%d_%d", i, p); l_nm[i][p] = lv(n); nm_sent[i][p] = -1; }
  ack = 0; t_pub = 1; lvs(l_cmd, 0); lvs(l_ack, 0);
}

// up to 4 characters 0-9 A-Z in one number (base 37, 0 = none), first one most significant
static double pack4(const char *s) {
  double r = 0; bool end = false;
  for (int k = 0; k < 4; k++) {
    char c = end ? 0 : s[k]; if (!c) end = true;
    if (c >= 'a' && c <= 'z') c = (char)(c - 32);
    r = r * 37 + (c >= '0' && c <= '9' ? 1 + c - '0' : c >= 'A' && c <= 'Z' ? 11 + c - 'A' : 0);
  }
  return r;
}

// ---- text
static char TXT[44];
static void text_chunk(double a, int ib) {
  const int idx = ib & 63, target = ib >> 8; const bool last = (ib & 64) != 0;
  if (idx == 0) TXT[0] = 0;
  const size_t n = std::strlen(TXT);
  if (n != (size_t)idx * 3 || n + 3 >= sizeof TXT) { TXT[0] = 0; dh8::log("menu: text part %d lost, transfer dropped", idx); return; }
  const long v = std::lround(a); int m = 0;
  for (int k = 2; k >= 0; k--) { const int c = (int)((v >> (7 * k)) & 127); if (c < 32) break; TXT[n + m++] = (char)c; }
  TXT[n + m] = 0;
  if (!last) return;
  const int len = (int)std::strlen(TXT);
  if (target == 1) {
    if (len && len < 4) toast(T_WARN, "The Hoppie logon code is too short");
    else { fms::dl_set_logon_panel(TXT); toast(T_OK, len ? "Hoppie logon code saved, data link on" : "Hoppie logon code cleared"); dh8::log("menu: logon code %s", len ? "set" : "cleared"); }
  } else if (target == 2) {
    if (fms::dl_set_callsign_panel(TXT)) toast(T_OK, "Flight number %s", TXT); else toast(T_WARN, "Flight number: 2 to 8 letters and digits");
  } else if (target == 3) {
    std::snprintf(SET.sb_id, sizeof SET.sb_id, "%s", TXT); save_settings();
    toast(T_OK, len ? "SimBrief ID saved" : "SimBrief ID cleared"); dh8::log("menu: SimBrief ID %s", len ? "set" : "cleared");
  }
  std::memset(TXT, 0, sizeof TXT);
}

static void preset(int k) {   // the same share of seats, cargo stays as planned; 0 = empty aircraft
  PLAN.pax = (int)std::lround(PAX_MAX * clamp(k, 0, 4) / 4);
  if (k <= 0) PLAN.cargo = 0;
}
static void run(int c, double a, double b) {
  const int ib = (int)std::floor(b + 0.5);
  switch (c) {
    case M_PAX: PLAN.pax = pick(a, 0, (int)PAX_MAX); break;
    case M_CARGO: PLAN.cargo = clamp(std::floor(a + 0.5), 0, HOLD_FWD + HOLD_AFT); break;
    case M_FUEL: PLAN.fuel = clamp(std::floor(a + 0.5), 0, FUEL_MAX); FUEL_TGT = PLAN.fuel; break;
    case M_PRESET: preset(pick(a, 0, 4)); break;
    case M_LOAD_NOW: lb_load_now(); break;
    case M_BOARD: lb_board_start(); break;
    case M_DEBOARD: lb_deboard_start(); break;
    case M_REFUEL: FUEL_TGT = PLAN.fuel; refuel_start(false); break;
    case M_STATE: state_apply(pick(a, 0, ST_N - 1)); break;
    case M_STATE_CANCEL: state_cancel(); break;
    case M_DOOR: if (ib >= 0 && ib < N_DOORS && door_wanted(ib) != (a > 0.5)) door_toggle(ib); break;
    case M_GPU: gpu_set(ib == 1 ? 0 : ib == 2 ? 1 : -1, a > 0.5); break;      // b: 0 both, 1 DC, 2 AC
    case M_CHOCKS: chocks_set(a > 0.5); break;
    case M_TUG:                                         // 0 off, 1 connect, 2 push back, 3 pull forward, 4 stop
      if (ib == 0) { tug_stop(); tug_connect(false); }
      else if (gsx_pushing()) toast(T_WARN, "The ground services tug is connected");
      else if (ib == 1) tug_connect(true);
      else if (ib == 2 || ib == 3) { TUG.fwd = ib == 3; tug_start(); }
      else tug_stop();
      break;
    case M_TUG_STEER: TUG.pedals = false; TUG.steer_set = clamp(a, -1, 1); break;
    case M_TEXT: lvs(l_arg, 0); text_chunk(a, ib); break;
    case M_DL_ON: fms::dl_set_enabled_panel(a > 0.5); break;
    case M_OFP: if (plan_sim()) toast(T_WARN, "Flight Planner is Sim"); else ofp_fetch(); break;
    case M_OFP_LOAD: if (!plan_sim()) ofp_to_load(); break;
    case M_OFP_NOW: if (!plan_sim()) ofp_load_now(); break;
    case M_OFP_PERF: if (!plan_sim()) ofp_to_perf(); break;
    case M_UPLINK: fms_uplink(pick(a, 0, 2)); break;
    case M_IMPORT: if (plan_sim()) route_import(); else toast(T_WARN, "Flight Planner is SimBrief"); break;
    case M_OPT: if (ib >= 0 && ib < N_OPT) { kOpt[ib].set(a); save_settings(); } break;
    case M_SLOT_LOAD: slot_load(pick(a, 0, SLOT_N - 1)); break;
    case M_SLOT_SAVE: slot_save(pick(a, 0, SLOT_N - 1)); break;
    default: dh8::log("menu: unknown command %d", c);
  }
}

static void publish() {
  double s[N_ST];
  LbOut o; lb_compute(PLAN, o); LbLive l; lb_live(l);
  s[PAX] = PLAN.pax; s[CARGO] = PLAN.cargo; s[FUEL] = PLAN.fuel; s[ZFW] = o.zfw; s[TOW] = o.tow; s[LW] = o.lw;
  s[CG_Z] = o.cg_zfw; s[CG_T] = o.cg_tow; s[CG_MIN] = o.cg_fwd_tow; s[TRIM] = o.trim;
  s[WARN] = (o.over_mzfw ? 1 : 0) | (o.over_mtow ? 2 : 0) | (o.over_mlw ? 4 : 0) | (o.cg_bad ? 8 : 0) | (o.hold_over ? 16 : 0);
  s[L_ZFW] = l.zfw; s[L_TOW] = l.tow; s[L_FUEL] = l.fuel; s[L_PAX] = l.pax; s[L_CG] = l.cg;
  s[BRD] = lb_boarding(); s[BRDP] = lb_board_progress(); s[REFU] = refueling(); s[TGT] = FUEL_TGT;
  s[JOB] = slot_running() ? LOAD_SLOT + slot_run_n() : state_busy() ? state_kind() + 1 : 0; s[JOBP] = slot_running() ? slot_progress() : state_busy() ? state_progress() : 0;
  s[CAN] = 0; for (int k = 0; k < ST_N; k++) if (state_can_apply(k, nullptr)) s[CAN] += 1 << k;
  s[DOORS_M] = 0; for (int k = 0; k < N_DOORS; k++) if (door_wanted(k)) s[DOORS_M] += 1 << k;
  s[GPU] = gpu_on(); s[GPU_DC] = gpu_on(0); s[GPU_AC] = gpu_on(1); s[CHK] = chocks_on(); s[TUGS] = TUG.state ? (TUG.moving ? 2 : 1) : 0; s[TUGV] = TUG.v; s[TUGD] = TUG.steer_set;
  s[GSX] = gsx_active(); s[GSX_B] = gsx_state(0); s[GSX_D] = gsx_state(1); s[GSX_R] = gsx_state(2); s[GSX_P] = gsx_state(3);
  s[LINK] = fms::dl_link_state(); s[UNREAD] = fms::DL.unread;
  const char *cs = fms::DL.callsign.c(); s[FLT_A] = pack4(cs); s[FLT_B] = std::strlen(cs) > 4 ? pack4(cs + 4) : 0;
  s[SBID] = SET.sb_id[0] != 0; s[OFPS] = OFP_busy ? 1 : OFP_ok ? 2 : OFP_err[0] ? 3 : 0;
  s[FPS] = plan_sim() ? 0 : 1;
  {
    const int tl = (int)std::strlen(SET.sb_id);
    for (int p = 0; p < 6; p++) {
      double v = 0;
      for (int j = 0; j < 7; j++) { const int at = p * 7 + j; v = v * 128 + (at < tl ? SET.sb_id[at] & 127 : 0); }
      s[SB0 + p] = v;
    }
  }
  if (plan_sim()) {
    s[RTE] = route_have() ? 1 : 0;
    s[ORIG] = route_have() ? pack4(route_plan().orig) : 0;
    s[DEST] = route_have() ? pack4(route_plan().dest) : 0;
  } else {
    s[RTE] = 0;
    s[ORIG] = OFP_ok ? pack4(OFP.orig) : 0; s[DEST] = OFP_ok ? pack4(OFP.dest) : 0;
  }
  s[O_BLK] = OFP_ok ? OFP.f_block : 0; s[O_PAX] = OFP_ok ? OFP.pax : 0; s[O_ETE] = OFP_ok ? OFP.ete_s : 0;
  s[UPL] = fms_status()[0] != 0; s[ENG] = (a_comb[0].get() > 0.5 ? 1 : 0) + (a_comb[1].get() > 0.5 ? 2 : 0); s[PARKED] = stopped_on_ground();
  s[SL_USED] = s[SL_CAN] = s[SL_POS] = 0; s[SL_SAVE] = slot_can_save(nullptr);
  for (int k = 0; k < SLOT_N; k++) {
    const SlotInfo &q = slot_info(k); if (q.used) s[SL_USED] += 1 << k; if (q.pos) s[SL_POS] += 1 << k; if (slot_can_load(k, nullptr)) s[SL_CAN] += 1 << k;
    const char *t = q.used ? slot_name(k) : ""; const int tl = (int)std::strlen(t);
    for (int p = 0; p < NAME_P; p++) { double v = 0; for (int j = 0; j < 7; j++) { const int at = p * 7 + j; v = v * 128 + (at < tl ? t[at] & 127 : 0); } if (v != nm_sent[k][p]) lvs(l_nm[k][p], nm_sent[k][p] = v); }
  }
  for (int i = 0; i < N_ST; i++) { if (!(s[i] == s[i])) s[i] = 0; if (std::fabs(s[i] - sent[i]) > 1e-4) lvs(l_st[i], sent[i] = s[i]); }
  for (int i = 0; i < N_OPT; i++) { const double x = kOpt[i].get(); if (x != opt_sent[i]) lvs(l_opt[i], opt_sent[i] = x); }
  lvs(l_ready, 1);
}

static void update() {
  const int c = (int)std::floor(lvg(l_cmd) + 0.5);
  if (c > 0) {
    run(c, lvg(l_arg), lvg(l_arg2));
    lvs(l_cmd, 0); lvs(l_ack, ack = ack >= 1e6 ? 1 : ack + 1);
    t_pub = 1;                                          // the panel sees the result at once
  }
  t_pub += dt();
  if (t_pub >= 0.2) { t_pub = 0; publish(); }
}
}  // namespace menu
}  // namespace efb
}  // namespace dh8d

DH8D_SYSTEM(efb_menu, ::dh8d::efb::O_EFB + 2, ::dh8d::efb::menu::init, ::dh8d::efb::menu::update)
