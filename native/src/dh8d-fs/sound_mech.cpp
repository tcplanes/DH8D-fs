#include "cabin.h"
#include "sys.h"
#include "keep.h"
#include "cb.h"
#include "gear_alt.h"
#include "dh8d.h"
#include "snddbg.h"
#include "pwr.h"
#include "sound_mech.gen.h"
#include <cmath>
#include <cstring>

namespace dh8d {
int rwy_axis(double *off_m);                   // gpws.cpp: runway under the nose wheels
namespace mech {

static inline double sm(double e0, double e1, double v) { const double t = clamp((v - e0) / (e1 - e0), 0, 1); return t * t * (3 - 2 * t); }
static unsigned rs = 0x2545F491u;
static double rnd() { rs = rs * 1664525u + 1013904223u; return (rs >> 8) / 16777216.0; }

// ---- index channels --------------------------------------------------------------------------------------------------------------
struct Out { int id = -1; double off = -1; long set_f = 0, free_f = 0; int ev = 0; };     // one L:var; off >= 0: event is out until then
struct Player { int n = 0, next = 0; Out o[3]; };
struct Pend { double t; short ch, ev; double drop, g; };
static const int kCh = Z_N + M_N, kPend = 48;
static Player PLR[kCh];
static Pend pend[kPend];
static int npend = 0;
static long frame_no = 0;
static double clk = 0;                         // runs on in a pause too (switches click there)

// play event ev on channel ch after delay s, g = volume (power, like the loops); dedupe: the same event asked for twice in one frame plays once
static void play(int ch, int ev, double delay = 0, double drop = 0.35, double g = 1) {
  const double t = clk + delay;
  for (int i = 0; i < npend; i++) if (pend[i].ch == ch && pend[i].ev == ev && std::fabs(pend[i].t - t) < 0.004) return;
  if (npend < kPend) pend[npend++] = {t, (short)ch, (short)ev, drop, g};
}
static double click_g(int kind) { return kind >= K_FGE_HDG || (kind >= K_PB && kind <= K_ENC_PUSH) || kind == K_YOKE_SW ? 0.25 : 1; }
static void click(int zone, int kind) { if (state_loading()) return; play(zone, kind, 0, kind == K_ENC || kind == K_CARD || (kind >= K_FGE_CRS1 && kind <= K_FGE_BARO) ? 0.05 : 0.3, click_g(kind)); }
static void mplay(int m, int ev, double delay = 0) { play(Z_N + m, ev, delay); }
void door_at(int ev) { mplay(M_DR, ev); }                    // exits: handle and leaf, heard where they are (doors.cpp)
void click_at(int zone, int kind) { click(zone, kind); }     // for parts that are not panel controls (visor.cpp)
static void channels() {
  const bool first = dh8::frame_sub() == 0;
  if (first) for (int c = 0; c < kCh; c++) for (int k = 0; k < PLR[c].n; k++) {
    Out &o = PLR[c].o[k];
    if (o.off >= 0 && clk >= o.off && frame_no >= o.set_f + 2) { o.off = -1; o.free_f = frame_no + 1; lvs(o.id, 0); }   // the simulator sees 0 for one frame before the next event
  }
  int w = 0;
  for (int i = 0; i < npend; i++) {
    const Pend p = pend[i];
    if (p.t > clk) { pend[w++] = p; continue; }
    Player &pl = PLR[p.ch]; int k = -1;
    for (int j = 0; j < pl.n && k < 0; j++) { const int q = (pl.next + j) % pl.n; if (pl.o[q].off < 0 && frame_no >= pl.o[q].free_f) k = q; }
    if (k < 0) { if (clk - p.t < p.drop) pend[w++] = p; continue; }                      // channel busy: wait a moment, then forget it
    Out &o = pl.o[k]; pl.next = (k + 1) % pl.n;
    o.off = clk + 0.1; o.set_f = frame_no; o.ev = p.ev; sdbg::shotv(o.id, p.ev, p.g); lvs(o.id, p.ev);
  }
  npend = w;
}

// ---- loops -------------------------------------------------------------------------------------------------------------------------
struct Loop { const char *name; double up, dn; int id; double amp, out; };
enum { AV_FAN, PACK, RECIRC, FUELP, WIP_L, WIP_R, PTU, PTU_X, GEAR, GEAR_X, TRIM, ROLL, ROLL_I, BRK, BRK_X, NWS, RAIN_I, RAIN_X, WIND_I, WIND_X, GEAR_A, FLAP_A,
       AMB, RUMB, NOSE_W, THUMP, APU_X, APU_I, AIR_U, L_N };
static Loop LP[L_N] = {
  {"DH8DSND_AV_FAN", .8, 1.5}, {"DH8DSND_PACK_AIR", 1.0, 1.5}, {"DH8DSND_RECIRC", 1.0, 1.5}, {"DH8DSND_FUEL_PUMP", .25, .4}, {"DH8DSND_WIPER_L", .04, .06}, {"DH8DSND_WIPER_R", .04, .06},
  {"DH8DSND_HYD_PTU", .2, .3}, {"DH8DSND_HYD_PTU_EXT", .2, .3}, {"DH8DSND_GEAR_INT", .25, .25}, {"DH8DSND_GEAR_EXT", .25, .25},
  {"DH8DSND_TRIM_MOTOR", .05, .08}, {"DH8DSND_ROLL", .25, .3}, {"DH8DSND_ROLL_INT", .25, .3}, {"DH8DSND_BRAKE_INT", .3, .2}, {"DH8DSND_BRAKE_EXT", .3, .2}, {"DH8DSND_NWS", .08, .15},
  {"DH8DSND_RAIN_INT", .8, .8}, {"DH8DSND_RAIN_EXT", .8, .8}, {"DH8DSND_WIND_INT", .6, .6}, {"DH8DSND_WIND_EXT", .6, .6}, {"DH8DSND_GEAR_AIR", .4, .4}, {"DH8DSND_FLAP_AIR", .6, .6},
  {"DH8DSND_CK_AMBIENT", .4, .5}, {"DH8DSND_CK_RUMBLE", .5, .7}, {"DH8DSND_NOSE_W", .12, .06}, {"DH8DSND_RWY_THUMP", .3, .12}, {"DH8DSND_APU_EXT", .25, .06}, {"DH8DSND_APU_INT", .6, .8}, {"DH8DSND_AIR_UNIT", 2.2, 1.4}};
static void loop(int l, double amp) { LP[l].amp = clamp(amp, 0, 1.0); }
static int id_apu_start, id_apu_stop;                      // counters (one slot each)

// ---- inputs --------------------------------------------------------------------------------------------------------------------------
struct In { const char *name; int id; double prev; };
enum { CUT_ENG, CUT_ENV, CUT_SYS, I_APU_RUN, I_APU_START, I_FAN, I_PACK, I_RECIRC, I_FP1, I_FP2, I_PTU, I_WL, I_WR, I_WLP, I_WRP, I_GOUT, I_GLOCK, I_GLOCKP, I_CLL1, I_CLL2,
       I_TRG1, I_TRG2, I_TILL, I_YX, I_YY, I_YZ, I_SHAKER, I_N };
static In IN[I_N] = {{"DH8DSND_CUT_ENG"}, {"DH8DSND_CUT_ENV"}, {"DH8DSND_CUT_SYS"}, {"DH8D_SND_APU_RUN"}, {"DH8D_SND_APU_START"}, {"DH8D_SND_AVIONICS_FAN"}, {"DH8D_SND_PACK"},
  {"DH8D_SND_RECIRC_FAN"}, {"DH8D_SND_FUEL_PUMP1"}, {"DH8D_SND_FUEL_PUMP2"}, {"DH8D_SND_PTU"}, {"DH8D_SND_WIPER_L"}, {"DH8D_SND_WIPER_R"}, {"DH8D_WIPER_L_POS"}, {"DH8D_WIPER_R_POS"},
  {"DH8D_GEAR_LEVER_OUT"}, {"DH8D_GEAR_LEVER_LOCK"}, {"DH8D_GEAR_LOCK_POS"}, {"DH8D_CL1_LIFT"}, {"DH8D_CL2_LIFT"}, {"DH8D_PL1_TRIG"}, {"DH8D_PL2_TRIG"}, {"DH8D_TILLER_M"},
  {"DH8D_YOKE_IN_X"}, {"DH8D_YOKE_IN_Y"}, {"DH8D_YOKE_IN_Z"}, {"DH8D_AUR_SHAKER"}};
static double in(int i) { const double v = lvg(IN[i].id); return v == v ? v : 0; }
static bool rose(int i, double lim = 0.5) { return in(i) > lim && IN[i].prev <= lim; }
static bool fell(int i, double lim = 0.5) { return in(i) <= lim && IN[i].prev > lim; }

static AV a_ghandle{"GEAR HANDLE POSITION", "bool", 0}, a_fhandle{"FLAPS HANDLE INDEX", "number", 0};
static AV a_flap{"TRAILING EDGE FLAPS LEFT PERCENT", "percent over 100", 0}, a_park{"BRAKE PARKING POSITION", "bool", 0};
static AV a_trim{"ELEVATOR TRIM POSITION", "degrees", 0}, a_tas{"AIRSPEED TRUE", "knots", 0};
static AV a_precip_state{"AMBIENT PRECIP STATE", "mask", 0}, a_precip_rate{"AMBIENT PRECIP RATE", "millimeters of water", 0};

// ---- cockpit controls (right after the input pass, before any owner consumes encoder clicks) ---------------------------------------------
struct CkIo { int aux = -1, aux2 = -1; double aux_v = 0, aux_after = 0, aux2_after = 0, det = -99; unsigned char zone = Z_C, ev = 0; };       // ev: own click of a guidance panel control
static CkIo CK[CTL_COUNT];
static int fms_id[sizeof kFmsKey / sizeof *kFmsKey];
static double fms_v[sizeof kFmsKey / sizeof *kFmsKey];
static double t_run = 0;                       // since the first frame: nothing clicks while the panel state is being set up
static double park_click = -9;                 // the parking brake handle has just been heard

static bool is(const CtlDef &d, const char *id) { return std::strcmp(d.id, id) == 0; }
static bool starts(const CtlDef &d, const char *p) { return std::strncmp(d.id, p, std::strlen(p)) == 0; }
enum Special : unsigned char { SP_NONE, SP_YOKE, SP_DOOR, SP_PULL, SP_CARD, SP_PARK, SP_PUMP };
static unsigned char SPC[CTL_COUNT];

static void clicks() {
  int moved = 0;
  for (int i = 0; i < CTL_COUNT; i++) if (ctl_moved((Ctl)i)) moved++;
  const bool quiet = t_run < 2.0 || moved > 8;                     // a cockpit state being loaded is not a hand on a switch
  static int ga = 0; const int gb = gear_alt_bits(), gn = gb & ~ga; ga = gb;       // a gear hook lets go of the release cable
  if (gn && !quiet) click(gn & 3 ? Z_O : Z_P, K_HATCH);
  for (int i = 0; i < CTL_COUNT; i++) {
    const Ctl c = (Ctl)i;
    const CtlDef &d = kCtl[i];
    CkIo &k = CK[i];
    const int z = k.zone, sp = SPC[i];
    if (k.aux >= 0) {                                              // guard, fire-handle rotation, encoder counts
      const double v = lvg(k.aux);
      if (d.kind == CK_ENC) { if (v != 0 && v != k.aux_after && !quiet) click(z, sp == SP_CARD ? K_CARD : k.ev ? k.ev : K_ENC); }
      else if (v != k.aux_v && !quiet) {
        if (d.kind == CK_HANDLE) click(z, K_ROT);
        else click(z, sp == SP_DOOR ? K_HATCH : v > k.aux_v ? K_GUARD_OPEN : K_GUARD_CLOSE);
      }
      k.aux_v = v;
    }
    if (k.aux2 >= 0) { const double v = lvg(k.aux2); if (v > 0.5 && v != k.aux2_after && !quiet) click(z, K_ENC_PUSH); }
    if (!ctl_moved(c)) continue;                                   // the part itself, also on a panel without power
    const double v = ctl_raw(c);
    if (d.kind == CK_LEVER) {
      const double det = std::floor(v + 0.5), was = k.det; k.det = det;
      if (was < -90 || det == was || quiet) continue;
      if (is(d, "GUST_LOCK")) mplay(M_LV, det > was ? LV_GUST_ON : LV_GUST_OFF); else mplay(M_LV, LV_CL_DET);   // the clunk comes 0.1 s after the start of the clip; the lever is drawn 0.05..0.1 s behind its value
      continue;
    }
    if (quiet || is(d, "FD_DOOR") || std::strncmp(d.id, "MAPHOLD_", 8) == 0 || std::strncmp(d.id, "CAB_BIN", 7) == 0 || std::strncmp(d.id, "CAB_HDL_", 8) == 0 || is(d, "CAB_STAIRHDL") || starts(d, "OPN_") || starts(d, "OXY_MASK") || cabin::opens(c)) continue;                      // the door makes its sounds where it is: fd_door.cpp, sidebox.cpp
    if (is(d, "GPWS_FLAP_GUARD")) { click(z, v > 0.5 ? K_GUARD_OPEN : K_GUARD_CLOSE); continue; }
    if (sp == SP_YOKE) { if (d.kind != CK_KEY || ctl_rawedge(c)) click(z, K_YOKE_SW); continue; }
    if (sp == SP_PARK) { mplay(M_LV, v > 0.5 ? LV_PARK_ON : LV_PARK_OFF); park_click = clk; continue; }
    if (sp == SP_PUMP) { if (ctl_rawedge(c) && GA.handle) click(z, K_HATCH); continue; }
    if (sp == SP_PULL) { click(z, v > 0.5 ? K_PULL : K_PUSH); continue; }
    if (sp == SP_DOOR && d.kind == CK_T2) { click(z, K_HATCH); continue; }
    if (sp == SP_DOOR) { click(z, v > 0.5 ? K_PULL : K_PUSH); continue; }     // release handle behind its door
    switch (d.kind) {
      case CK_T2: case CK_GT2: click(z, ctl_rawedge(c) || v > 0.5 ? K_TOG_ON : K_TOG_OFF); break;
      case CK_T3: click(z, K_TOG3); break;
      case CK_PB: click(z, k.ev ? k.ev : K_PB); break;
      case CK_PBM: { const bool dn = ctl_rawedge(c) || v >= 0.5; click(z, k.ev ? (dn ? k.ev : k.ev + 1) : dn ? K_PBM_DN : K_PBM_UP); break; }
      case CK_KEY: if (ctl_rawedge(c)) click(z, K_KEY); break;
      case CK_KNOB: click(z, k.ev ? k.ev : K_KNOB); break;      // free turning knobs (lights, brightness, temperature): own click
      case CK_HANDLE: click(z, v > 0.5 ? K_PULL : K_PUSH); break;
      default: break;
    }
  }
  {
    static bool cbs[CB_COUNT], have = false; int out = -1, in = -1;
    for (int i = 0; i < CB_COUNT; i++) { const bool v = cb_in(i); if (have && v != cbs[i]) (v ? in : out) = i; cbs[i] = v; }
    const int k = out >= 0 ? out : in;
    if (have && k >= 0 && t_run >= 2.0) click(CBD[k].panel == 1 || CBD[k].panel == 3 ? Z_RC : Z_LC, out >= 0 ? K_PULL : K_PUSH);
    have = true;
  }
  int n = 0; for (int id : fms_id) { const double v = lvg(id); if (v != fms_v[n]) { if (v > 0 && !quiet) click(Z_P, K_KEY_FMS); fms_v[n] = v; } n++; }
}
static void clicks_after() {                    // owners have consumed their encoder counts by now
  for (int i = 0; i < CTL_COUNT; i++) {
    CkIo &k = CK[i];
    if (k.aux >= 0 && kCtl[i].kind == CK_ENC) k.aux_after = lvg(k.aux);
    if (k.aux2 >= 0) k.aux2_after = lvg(k.aux2);
  }
}

static void flaps() {
  static double fh = -1, t_last = -9, t_gate = 0;
  const double h = a_fhandle.get();
  if (fh >= 0 && h != fh && t_run > 2) {
    const int from = (int)std::lround(fh), to = (int)std::lround(h), dir = to > from ? 1 : -1;
    if (clk - t_last > 0.7) { mplay(M_LV, LV_FL_LIFT); t_gate = clk; }
    if (t_gate < clk) t_gate = clk;
    for (int g = from + dir, n = 0; n < std::abs(to - from) && n < 4; g += dir, n++) { t_gate += 0.33; mplay(M_LV, g <= 0 || g >= 4 ? LV_FL_STOP : LV_FL_GATE, t_gate - clk); }
    t_last = t_gate;
  }
  fh = h;
}

// ---- landing gear ------------------------------------------------------------------------------------------------------------------------
static void gear(double kSys, double kEnv) {
  static double gh = -1, t_pull = -9, t_held = -9, g0[3] = {-1, -1, -1}, d0[3] = {0, 0, 0}; static bool lk[3]; static int seq = -1;
  // lever: pulled out of its gate, over to the other one; held by the lock on the ground it only knocks against it
  const double h = a_ghandle.get();
  if (t_run > 2) {
    if (rose(I_GOUT)) { mplay(M_GL, GL_GL_PULL); t_pull = clk; }
    if (fell(I_GOUT) && h == gh && clk - t_pull > 1) mplay(M_GL, GL_GL_PULL);
    if (gh >= 0 && h != gh && clk - t_held > 1.5) {
      const bool held = h < 0.5 && in(I_GLOCK) > 0.5;
      double d = 0.08; if (clk - t_pull > 5) { mplay(M_GL, GL_GL_PULL); d = 0.13; }
      mplay(M_GL, held ? GL_GL_HELD : GL_GL_GATE, d); if (held) t_held = clk;
    }
    if (rose(I_GLOCKP) || fell(I_GLOCK)) mplay(M_GL, GL_GL_SOL);
  }
  gh = h;
  // locks, doors, legs: 0 nose, 1 left, 2 right
  const int sq = state_load_seq(); bool jump = sq != seq; seq = sq; bool mv = false; double doors = 0;
  for (int i = 0; i < 3; i++) if (g0[i] >= 0 && std::fabs(S.hy.gear[i] - g0[i]) > 0.4) jump = true;
  for (int i = 0; i < 3; i++) {
    const double g = S.hy.gear[i], d = S.hy.door[i]; const bool L = S.hy.gear_locked[i]; doors += d / 3;
    if (g0[i] >= 0 && !jump && t_run > 3.5) {
      const int ch = i == 0 ? M_NW : i == 1 ? M_GML : M_GMR;
      const auto ev = [&](int n, int m) { mplay(ch, i == 0 ? n : m); };
      if ((lk[i] && !L) || (g > 0.001 && g0[i] <= 0.001)) ev(NW_N_UNLOCK, GML_M_UNLOCK);
      if (d > 0.001 && d0[i] <= 0.001) ev(NW_N_DOPEN, GML_M_DOPEN);
      if (d <= 0.001 && d0[i] > 0.001) ev(NW_N_DCLOSE, GML_M_DCLOSE);
      if (g >= 0.999 && g0[i] < 0.999) ev(NW_N_DOWN, GML_M_DOWN);
      if (g <= 0.001 && g0[i] > 0.001) ev(NW_N_UP, GML_M_UP);
      if (g != g0[i] || d != d0[i]) mv = true;
    }
    if (dt() > 0 || g0[i] < 0) { g0[i] = g; d0[i] = d; lk[i] = L; }
  }
  const double air = sm(60, 170, S.ias) * (S.on_ground ? 0.3 : 1), dn = sm(0.05, 0.7, S.hy.door[0]);
  loop(GEAR, std::fmax(kEnv * dn * (0.12 + 0.88 * air), mv ? kSys * 0.18 : 0));
  loop(GEAR_X, mv ? kSys * (0.55 + 0.45 * sm(0.05, 0.6, doors)) : 0);
  const double pos = (S.hy.gear[0] + S.hy.gear[1] + S.hy.gear[2]) / 3;
  loop(GEAR_A, 0.75 * kEnv * sm(0.05, 0.8, pos) * sm(80, 190, S.ias) * (S.on_ground ? 0.3 : 1));
}

// ---- power / condition levers, park brake, column, pedals -----------------------------------------------------------------------------------
static void levers() {
  static const double kDet[] = {PL_MAXREV * 100 + 0.8, PL_DISC * 100 + 0.6, PL_FI * 100, PL_DET_LO * 100, PL_DET_HI * 100, 99.5};
  static const int kEv[] = {LV_PL_STOP, LV_PL_DET, LV_PL_GATE, LV_PL_DET, LV_PL_DET, LV_PL_STOP};
  static int zone[2] = {-1, -1}; static double pk = -1, ax[3] = {0, 0, 0}, rt[3] = {0, 0, 0}; static const int kAx[3] = {I_YX, I_YY, I_YZ};
  for (int i = 0; i < 2; i++) {
    const double pla = S.en.pla[i];                              // -20 max reverse .. 0 DISC .. 20 flight-idle gate .. 100
    int z = 0; for (double d : kDet) if (pla > d) z++;
    if (zone[i] < 0 || t_run < 2) zone[i] = z;
    else if (z != zone[i]) {
      const int e = z > zone[i] ? z - 1 : z;
      if (std::fabs(pla - kDet[e]) > 0.3) {                      // 0.3 % hysteresis; the stops only click on the way in
        const bool stop_out = (e == 0 && z > zone[i]) || (e == 5 && z < zone[i]);
        if (!stop_out) mplay(M_LV, e == 2 && z > zone[i] ? LV_PL_DET : kEv[e]);
        zone[i] = z;
      }
    }
    if (t_run > 2 && rose(I_TRG1 + i)) mplay(M_LV, LV_PL_TRIG);
    if (t_run > 2 && rose(I_CLL1 + i)) mplay(M_LV, LV_CL_LIFT);
  }
  const double p = a_park.get();
  if (pk >= 0 && p != pk && t_run > 2 && clk - park_click > 0.8) mplay(M_LV, p > 0.5 ? LV_PARK_ON : LV_PARK_OFF);       // set by a key or by the simulator: the handle was not heard yet
  pk = p;
  if (dt() > 0) for (int k = 0; k < 3; k++) {                    // column, wheel, pedals run against their stops
    const double v = in(kAx[k]); rt[k] = lag(rt[k], std::fabs(v - ax[k]) / dt(), 0.05, dt());
    if (std::fabs(v) > 0.985 && std::fabs(ax[k]) <= 0.985 && rt[k] > 1.2 && in(I_SHAKER) < 0.5 && t_run > 2) mplay(M_FD, k == 2 ? FD_PEDAL_STOP : FD_YOKE_STOP);
    ax[k] = v;
  }
}

// ---- systems, wipers, APU -----------------------------------------------------------------------------------------------------------------------
static void systems(double kSys, double kEng) {
  loop(AV_FAN, kSys * clamp(in(I_FAN), 0, 1)); loop(PACK, kSys * clamp(in(I_PACK), 0, 1)); loop(RECIRC, kSys * clamp(in(I_RECIRC), 0, 1));
  loop(FUELP, kSys * clamp(0.75 * (in(I_FP1) + in(I_FP2)), 0, 1));
  loop(PTU, kSys * clamp(in(I_PTU), 0, 1)); loop(PTU_X, kSys * clamp(in(I_PTU), 0, 1));
  static double tr0 = 0, rate = 0; const double tr = a_trim.get(), t = dt();
  if (t > 0) { rate = lag(rate, std::fabs(tr - tr0) / t, 0.08, t); tr0 = tr; }
  loop(TRIM, kSys * sm(0.02, 0.15, rate));
  // wipers: gain follows the blade speed (the blade stands still for a moment at each end of its stroke), knock when it turns over
  static double p0[2] = {0, 0}, dir[2] = {0, 0}; const double kWip = 0.09;
  for (int w = 0; w < 2 && t > 0; w++) {
    const double p = in(I_WLP + w), v = (p - p0[w]) / t, dr = v > 0.02 ? 1 : v < -0.02 ? -1 : dir[w]; p0[w] = p;
    if (dr != dir[w] && dir[w] != 0 && t_run > 2) play(Z_N + M_FD, w ? FD_WIPER_R : FD_WIPER_L, 0, 0.35, kWip);
    dir[w] = dr; loop(WIP_L + w, kWip * kSys * (in(I_WL + w) > 0.5 ? 0.18 + 0.72 * std::sqrt(clamp(std::fabs(v) / 5.5, 0, 1)) : 0));
  }
  // contactors behind the crew when buses switch over
  static int bus0 = -1; const int bus = (S.el.dc_gen_on[0] ? 1 : 0) | (S.el.dc_gen_on[1] ? 2 : 0) | (S.el.ac_gen_on[0] ? 4 : 0) | (S.el.ac_gen_on[1] ? 8 : 0) | (S.el.dc_ext ? 16 : 0) |
      (S.el.ac_ext ? 32 : 0) | (S.el.v_l_ess > 18 ? 64 : 0) | (S.el.v_l_main > 18 ? 128 : 0) | (S.el.apu_gen_on ? 256 : 0);
  if (bus0 >= 0 && bus != bus0 && t_run > 3) mplay(M_FD, FD_RELAY, 0.04 + 0.03 * rnd());
  bus0 = bus;
  // APU: outside the one-shots carry start and run-down, the loop the steady state
  static double apu0 = 0; const double rpm = in(I_APU_RUN);
  if (rose(I_APU_START)) { sdbg::shotv(id_apu_start, 0); lvs(id_apu_start, lvg(id_apu_start) + 1); }
  if (rpm < 0.85 && apu0 >= 0.85 && t_run > 2) { sdbg::shotv(id_apu_stop, 0); lvs(id_apu_stop, lvg(id_apu_stop) + 1); }
  apu0 = rpm;
  loop(APU_X, kEng * sm(0.85, 1.0, rpm)); loop(APU_I, kEng * sm(0.3, 1.0, rpm));
  loop(AIR_U, S.on_ground && GAIR.conn ? kSys * (0.85 + 0.15 * clamp(GAIR.flow, 0, 1)) : 0);      // the engine of the unit runs as long as it is connected
}

static AV a_rwy{"ON ANY RUNWAY", "bool", 0}, a_nose{"GEAR IS ON GROUND", "bool", 0}, a_surf{"SURFACE TYPE", "enum", 0};
static bool nose_down() {                       // nose wheels on the ground; by the pitch while the nose gear variable has not answered yet
  static bool seen = false; const bool ng = a_nose.get() > 0.5; if (ng) seen = true;
  return S.on_ground && S.pitch <= 2.5 && (ng || !seen);
}
static void runway_thump(double kEnv, double gs) {
  const int sf = (int)a_surf.get(); const bool hard = sf == 0 || sf == 4 || sf == 10 || sf == 17 || sf == 18 || sf == 19 || sf == 23;   // concrete, asphalt, urban, bitumen, brick, macadam, tarmac
  double off = 0; const int ax = rwy_axis(&off); const bool on = ax == 1 || (ax != 2 && a_rwy.get() > 0.5) || (ax < 0 && gs > 50);
  loop(THUMP, S.on_ground && on && hard && gs > 15 ? kEnv * std::pow(sm(5, 115, gs), 0.8) * (nose_down() ? 1 : 0.6) : 0);
}

// ---- nose wheels: the row of lines of their turning -------------------------------------------------------------------------------------------------
// Heard from 40 kt on, strong from 90 kt; the note is the speed (1.68 m of runway per turn, pitch curve on the ground speed). Against the steady 102 Hz of
// the propellers it throbs, slower and slower until 3 or 4 times the turns match them. Once the nose is up the wheels run down freely (a one-shot, 14 s);
// gone when the nose gear moves or the wheels touch again.
static int id_spin;
static void nose_wheels(double kEnv, double gs, double t) {
  static bool was = false; static double t_sp = -1, g_sp = 0, fade = 1;
  const bool dn = nose_down(); const double a = std::pow(clamp((gs - 30) / 80, 0, 1), 1.3);
  loop(NOSE_W, dn ? kEnv * a : 0);
  if (t > 0 && was && !dn && a > 0.25 && t_run > 3) { t_sp = 0; g_sp = a * a; fade = 1; sdbg::shotv(id_spin, 0, g_sp); lvs(id_spin, lvg(id_spin) + 1); }
  else if (t_sp >= 0) {
    t_sp += t; if (dn || S.hy.gear[0] < 0.98) fade = std::fmax(0.0, fade - t / (dn ? 0.15 : 0.6));
    if (t_sp > 14) { t_sp = -1; g_sp = 0; } sdbg::shotv(id_spin, 0, g_sp * fade);
  }
  if (t > 0) was = dn;
}

// ---- wheels, brakes, weather, airflow -------------------------------------------------------------------------------------------------------------
static void environment(double kEnv, double kEng) {
  const double ias = S.ias, gs = S.gs, t = dt();
  loop(WIND_X, kEnv * sm(25, 260, a_tas.get())); loop(WIND_I, kEnv * std::fmin(1.0, std::pow(std::fmax(0.0, ias) / 235, 3.3)));
  loop(FLAP_A, kEnv * sm(0.05, 0.6, a_flap.get()) * sm(70, 170, ias) * (S.on_ground ? 0.3 : 1));
  const double roll = S.on_ground ? sm(0.5, 18, gs) * (0.45 + 0.55 * sm(20, 120, gs)) : 0;
  loop(ROLL, kEnv * roll); loop(ROLL_I, kEnv * roll);
  runway_thump(kEnv, gs); nose_wheels(kEnv, gs, t);
  static bool gnd = true;
  // tyres touch: heard outside (the flight deck has the simulator's own contact events in sound.xml)
  if (S.on_ground && !gnd && gs > 40 && t_run > 3) { const double a = 0.05 * rnd(), b = 0.05 * rnd(); mplay(M_GML, GML_M_TOUCH, a); mplay(M_GMR, GMR_M_TOUCH, b); }
  gnd = S.on_ground;
  // brakes: groan at taxi speed, coming and going
  static double w = 0.5, tw = 0; tw -= t; if (tw <= 0) { tw = 1.5 + 4 * rnd(); w = rnd() < 0.35 ? 0.15 : 0.5 + 0.5 * rnd(); }
  const double bp = std::fmax(S.hy.emer_brk_p, std::fmax(S.hy.brk_p[0], S.hy.brk_p[1])), br = S.on_ground ? w * sm(150, 1500, bp) * sm(0.4, 3, gs) * (1 - sm(10, 32, gs)) : 0;
  loop(BRK, kEnv * br); loop(BRK_X, kEnv * br);
  // nose-wheel steering
  static double st0 = 0, sr = 0; static const int l_ny = lv("DH8D_OPT_NWS_YAW"); const double st = in(I_TILL) + (lvg(l_ny) > 0.5 ? 1 : 0.1) * in(I_YZ); if (t > 0) { sr = lag(sr, std::fabs(st - st0) / t, 0.08, t); st0 = st; }
  loop(NWS, S.on_ground && S.hy.nws ? kEnv * sm(0.05, 0.8, sr) * (1 - 0.6 * sm(5, 25, gs)) : 0);
  // rain (precip state bit 4 = rain; the kind is reported also while nothing falls, so the rate decides)
  const int ps = (int)a_precip_state.get(); const double rate = a_precip_rate.get(), rain = (ps & 4) && rate > 0.02 ? sm(0, 8, rate) * 0.8 + 0.2 : 0;
  loop(RAIN_I, kEnv * rain * (0.6 + 0.4 * sm(0, 200, ias))); loop(RAIN_X, kEnv * rain);
  // panels answering the propellers and the air
  double v = 0; for (int i = 0; i < 2; i++) v = std::fmax(v, sm(150, 500, S.en.np[i]) * (0.4 + 0.6 * clamp(S.en.trq[i] / 100, 0, 1)));
  loop(AMB, kEng * clamp(0.75 * v + 0.35 * sm(60, 260, ias) * (S.on_ground ? 0 : 1), 0, 1));
  // low rumble, 40-80 Hz against the whole level in a real cockpit: strongest on the take-off roll, weak in the climb, back with gear and flaps out
  double q = 0, hi = 0; for (int i = 0; i < 2; i++) { q = std::fmax(q, S.en.np[i] > 500 ? clamp(S.en.trq[i] / 100, 0, 1) : 0); hi = std::fmax(hi, sm(930, 1010, S.en.np[i])); }
  const double gd = (S.hy.gear[0] + S.hy.gear[1] + S.hy.gear[2]) / 3;
  loop(RUMB, kEng * clamp(S.on_ground ? sm(0.3, 0.85, q) * (0.49 + 0.21 * sm(20, 90, gs)) : 0.20 * sm(0.2, 0.75, q) + 0.14 * hi + 0.18 * sm(180, 240, ias) + (0.32 * gd + 0.12 * sm(0.1, 0.6, a_flap.get())) * sm(80, 140, ias), 0, 1));
}

static void init() {
  const auto chan = [](int c, const Chan &d) { PLR[c].n = d.n; for (int k = 0; k < d.n; k++) { PLR[c].o[k].id = lv(d.lv[k]); lvs(PLR[c].o[k].id, 0); } };
  for (int z = 0; z < Z_N; z++) chan(z, kZone[z]);
  for (int m = 0; m < M_N; m++) chan(Z_N + m, kMech[m]);
  for (auto &l : LP) { l.id = lv(l.name); l.amp = l.out = 0; }
  for (auto &i : IN) { i.id = lv(i.name); i.prev = lvg(i.id); }
  id_apu_start = lv("DH8DSND_APU_START"); id_apu_stop = lv("DH8DSND_APU_STOP"); id_spin = lv("DH8DSND_NOSE_SPIN");
  for (int i = 0; i < CTL_COUNT; i++) {
    const CtlDef &d = kCtl[i]; CkIo &k = CK[i];
    if (d.aux && (d.kind == CK_ENC || d.kind == CK_GT2 || d.kind == CK_T2 || d.kind == CK_HANDLE)) { k.aux = lv(d.aux); k.aux_v = lvg(k.aux); }
    if (d.aux2 && d.kind == CK_ENC) { k.aux2 = lv(d.aux2); k.aux2_after = lvg(k.aux2); }
    if (d.kind == CK_LEVER) k.det = std::floor(lvg(lv(d.lvar)) + 0.5);
    for (const IdZone &z : kCtlZone) if (std::strcmp(z.id, d.id) == 0) { k.zone = z.zone; k.ev = z.ev; break; }
    SPC[i] = starts(d, "YOKE_") || is(d, "TCS1") || is(d, "TCS2") || is(d, "AP_DISC1") || is(d, "AP_DISC2") ? SP_YOKE : is(d, "GEAR_ALT_REL") || is(d, "GEAR_ALT_EXT_DOOR") ? SP_DOOR
           : is(d, "PITCH_DISC") || is(d, "ROLL_DISC") || is(d, "GEAR_ALT_NOSE_REL") || is(d, "GEAR_PUMP_HANDLE") ? SP_PULL : is(d, "GEAR_ALT_PUMP") ? SP_PUMP : is(d, "SPDCARD") ? SP_CARD : is(d, "EMER_BRAKE") ? SP_PARK : SP_NONE;
  }
  int n = 0; for (const char *k : kFmsKey) { fms_id[n] = lv(k); fms_v[n] = lvg(fms_id[n]); n++; }
}

static void pre() {                              // O_INPUT + 5
  if (dh8::frame_sub() == 0) frame_no++;
  clicks();
}

static void post() {                             // O_CWP + 5: after every system
  const double t = dt(); static double tn0 = -1; const double tn = now();
  clk += t > 0 ? t : tn0 >= 0 ? clamp(tn - tn0, 0, 0.1) : 0; if (t <= 0 && tn == tn0) clk += 1 / 60.0;     // paused: count frames
  tn0 = tn; t_run += t;
  const auto keep = [](int i) { return 1 - clamp(in(i), 0, 1); };
  const double kEng = keep(CUT_ENG), kEnv = keep(CUT_ENV), kSys = keep(CUT_SYS);
  clicks_after(); flaps(); gear(kSys, kEnv); levers(); systems(kSys, kEng); environment(kEnv, kEng);
  for (auto &i : IN) i.prev = lvg(i.id);
  channels();
  for (auto &l : LP) {
    if (t > 0) l.out = lag(l.out, l.amp, l.amp > l.out ? l.up : l.dn, t);
    const double a = l.out < 0.012 ? 0 : l.out; lvs(l.id, sdbg::loopv(l.id, a > 0 ? std::fmax(a * a, 0.001) : 0));
  }
}

}  // namespace mech
}  // namespace dh8d

DH8D_SYSTEM(sound_mech_in, ::dh8d::O_INPUT + 5, ::dh8d::mech::init, ::dh8d::mech::pre)
DH8D_SYSTEM(sound_mech_out, ::dh8d::O_CWP + 5, nullptr, ::dh8d::mech::post)
