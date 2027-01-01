#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "rec.h"
#include "keep.h"
#include "sys.h"
#include "pwr.h"
#include "efb/efb.h"
#include "../core/core_int.h"
#include "../sys/misc/work_file.h"
#include "../sys/avx/fms.h"

namespace dh8d {

TechLog TLOG;

static const char *const kExcName[EX_KIND_N] = {"VMO", "VFE", "VLO", "VLE", "ALTN GEAR EXT", "TYRE SPEED", "LOAD FACTOR +", "LOAD FACTOR -",
                                                "HARD LANDING", "OVERWEIGHT LANDING", "TAIL STRIKE", "GEAR/FLAPS ABOVE 15000",
                                                "CONTROL INPUT ABOVE VA", "AP BELOW MIN HEIGHT", "TORQUE", "ITT", "NH", "NP",
                                                "OIL PRESSURE", "OIL TEMPERATURE", "STARTER LIMIT", "TAKE-OFF RATING TIME",
                                                "HOT START", "EARLY SHUT-DOWN", "APU STARTER LIMIT", "APU AMBIENT LIMITS"};
static const char *const kExcUnit[EX_KIND_N] = {"kt", "kt", "kt", "kt", "kt", "kt GS", "g", "g", "fpm", "kg", "deg", "ft", "kt", "ft RA",
                                                "%", "C", "%", "rpm", "psi", "C", "", "s", "", "", "", "C"};
const char *exc_name(int k) { return k >= 0 && k < EX_KIND_N ? kExcName[k] : "?"; }
const char *exc_unit(int k) { return k >= 0 && k < EX_KIND_N ? kExcUnit[k] : ""; }
int exc_open() { int n = 0; for (int i = 0; i < TLOG.nexc; i++) n += TLOG.exc[i].open; return n; }

static AV a_flap{"TRAILING EDGE FLAPS LEFT ANGLE", "degrees", 0}, a_g{"G FORCE", "gforce", 0}, a_wt{"TOTAL WEIGHT", "kilograms", 0};
static AV a_tdv{"PLANE TOUCHDOWN NORMAL VELOCITY", "feet per second", 0};
static AV a_elev{"ELEVATOR DEFLECTION PCT", "percent over 100", 0}, a_ail{"AILERON LEFT DEFLECTION PCT", "percent over 100", 0};
static AV a_rud{"RUDDER DEFLECTION PCT", "percent over 100", 0};
static int ev_d = -2, ev_m = -2, ev_y = -2, u_num = -1;
static int lv_rec = -1, lv_open = -1, lv_last = -1, lv_flt = -1, lv_phase = -1, lv_rst = -1, lv_ra = -1, lv_rf = -1;
static const char *const kEngExc[10] = {"TRQ", "ITT", "NH", "NP", "OILP", "OILT", "TO_TIME", "STARTER", "HOT_START", "SHUTDOWN"};
static const int kEngKind[10] = {EX_TRQ, EX_ITT, EX_NH, EX_NP, EX_OIL_P, EX_OIL_T, EX_TO_TIME, EX_STARTER, EX_HOT_START, EX_SHUTDOWN};
static const double kEngLim[10] = {106, 880, 100, 1071, 44, 107, 300, 0, 0, 0};
static int lv_eng[2][10], lv_eng_pk[2][4], lv_eng_t[2][4], lv_apu[2];
static bool eng_prev[2][10], apu_prev_x[2];
static int eng_seq[2][4];
static int g_rec_session = 0;

// ---- time -------------------------------------------------------------------------------------------------------------------
static double utc() { const double s = dh8::sim("sim/time/zulu_time_sec"); return s == s ? s : 0; }
static void date(int &y, int &mo, int &d) {
  if (ev_d == -2) { ev_d = dh8::plat::evar_id("ZULU DAY OF MONTH"); ev_m = dh8::plat::evar_id("ZULU MONTH OF YEAR"); ev_y = dh8::plat::evar_id("ZULU YEAR"); u_num = dh8::plat::unit_id("number"); }
  d = ev_d >= 0 ? (int)dh8::plat::evar_get(ev_d, u_num) : 0; mo = ev_m >= 0 ? (int)dh8::plat::evar_get(ev_m, u_num) : 0;
  y = ev_y >= 0 ? (int)dh8::plat::evar_get(ev_y, u_num) : 0;
}

// ---- file -------------------------------------------------------------------------------------------------------------------
static void file_name(char *b, int n) { std::snprintf(b, n, "dh8d_techlog_%s.txt", TLOG.reg); }
void techlog_save() {
  if (!TLOG.loaded) return;
  char fn[64]; file_name(fn, sizeof fn);
  FILE *f = dh8::misc::open_work_file(fn, "wb");
  if (!f) return;
  std::fprintf(f, "# DH8D-fs airframe log (Q System 4.00): totals, flights F|, exceedances X|\n");
  std::fprintf(f, "reg=%s\nair_s=%.0f\nblock_s=%.0f\ncycles=%d\nlandings=%d\neng1_s=%.0f\neng2_s=%.0f\neng1_starts=%d\neng2_starts=%d\napu_s=%.0f\n"
               "apu_starts=%d\nseq=%d\n", TLOG.reg, TLOG.air_s, TLOG.block_s, TLOG.cycles, TLOG.landings, TLOG.eng_s[0], TLOG.eng_s[1],
               TLOG.eng_starts[0], TLOG.eng_starts[1], TLOG.apu_s, TLOG.apu_starts, TLOG.seq);
  for (int i = 0; i < TLOG.nflt; i++) {
    const FlightRec &r = TLOG.flt[i];
    std::fprintf(f, "F|%d|%d|%d|%s|%s|%.0f|%.0f|%.0f|%.0f|%.0f|%.0f|%.0f|%.2f|%d\n", r.y, r.mo, r.d, r.from, r.to, r.out, r.off, r.on, r.in,
                 r.block_s, r.flight_s, r.rate_fpm, r.ldg_g, r.oooi_clr ? 1 : 0);
  }
  for (int i = 0; i < TLOG.nexc; i++) {
    const TlEntry &r = TLOG.exc[i];
    std::fprintf(f, "X|%d|%d|%d|%.3f|%.3f|%.1f|%d|%d|%d|%.0f|%.0f|%.0f|%d\n", r.seq, r.kind, r.eng, r.peak, r.limit, r.dur, r.y, r.mo, r.d,
                 r.utc, r.alt, r.ias, r.open ? 1 : 0);
  }
  std::fclose(f);
}
int oooi_list(const FlightRec **out, int max) {
  int n = 0;
  for (int i = TLOG.nflt - 1; i >= 0 && n < max; i--) if (!TLOG.flt[i].oooi_clr) out[n++] = &TLOG.flt[i];
  return n;
}
void oooi_clear() { for (int i = 0; i < TLOG.nflt; i++) TLOG.flt[i].oooi_clr = true; techlog_save(); }
static void parse_line(char *l) {
  if (l[0] == 'F' && l[1] == '|') {
    if (TLOG.nflt >= FLIGHT_MAX) { std::memmove(TLOG.flt, TLOG.flt + 1, sizeof(FlightRec) * (FLIGHT_MAX - 1)); TLOG.nflt = FLIGHT_MAX - 1; }
    FlightRec r{}; int clr = 0;
    char from[16] = "----", to[16] = "----";
    if (std::sscanf(l + 2, "%d|%d|%d|%7[^|]|%7[^|]|%lf|%lf|%lf|%lf|%lf|%lf|%lf|%lf|%d", &r.y, &r.mo, &r.d, from, to, &r.out, &r.off, &r.on, &r.in,
                    &r.block_s, &r.flight_s, &r.rate_fpm, &r.ldg_g, &clr) >= 13) {   // the 14th is missing in older files
      r.oooi_clr = clr != 0;
      std::snprintf(r.from, sizeof r.from, "%s", from); std::snprintf(r.to, sizeof r.to, "%s", to);
      TLOG.flt[TLOG.nflt++] = r;
    }
    return;
  }
  if (l[0] == 'X' && l[1] == '|') {
    if (TLOG.nexc >= EXC_MAX) { std::memmove(TLOG.exc, TLOG.exc + 1, sizeof(TlEntry) * (EXC_MAX - 1)); TLOG.nexc = EXC_MAX - 1; }
    TlEntry r{}; int open = 0;
    if (std::sscanf(l + 2, "%d|%d|%d|%lf|%lf|%lf|%d|%d|%d|%lf|%lf|%lf|%d", &r.seq, &r.kind, &r.eng, &r.peak, &r.limit, &r.dur, &r.y, &r.mo, &r.d,
                    &r.utc, &r.alt, &r.ias, &open) == 13 && r.kind >= 0 && r.kind < EX_KIND_N) {
      r.open = open != 0;
      TLOG.exc[TLOG.nexc++] = r;
    }
    return;
  }
  char *e = std::strchr(l, '=');
  if (!e) return;
  *e++ = 0;
  const double v = std::atof(e);
  if (!std::strcmp(l, "air_s")) TLOG.air_s = v;
  else if (!std::strcmp(l, "block_s")) TLOG.block_s = v;
  else if (!std::strcmp(l, "cycles")) TLOG.cycles = (int)v;
  else if (!std::strcmp(l, "landings")) TLOG.landings = (int)v;
  else if (!std::strcmp(l, "eng1_s")) TLOG.eng_s[0] = v;
  else if (!std::strcmp(l, "eng2_s")) TLOG.eng_s[1] = v;
  else if (!std::strcmp(l, "eng1_starts")) TLOG.eng_starts[0] = (int)v;
  else if (!std::strcmp(l, "eng2_starts")) TLOG.eng_starts[1] = (int)v;
  else if (!std::strcmp(l, "apu_s")) TLOG.apu_s = v;
  else if (!std::strcmp(l, "apu_starts")) TLOG.apu_starts = (int)v;
  else if (!std::strcmp(l, "seq")) TLOG.seq = (int)v;
}
static void load(const char *reg) {
  const int ph = TLOG.phase;
  TLOG = TechLog{};
  TLOG.phase = ph;
  std::snprintf(TLOG.reg, sizeof TLOG.reg, "%s", reg);
  TLOG.loaded = true;
  char fn[64]; file_name(fn, sizeof fn);
  FILE *f = dh8::misc::open_work_file(fn, "rb");
  if (!f) { dh8::log("dh8d: tech log %s: new airframe log", TLOG.reg); return; }
  char l[256]; int n = 0;
  while (std::fgets(l, sizeof l, f)) {
    size_t k = std::strlen(l);
    while (k && (l[k - 1] == '\n' || l[k - 1] == '\r')) l[--k] = 0;
    if (!k || l[0] == '#') continue;
    parse_line(l); n++;
  }
  std::fclose(f);
  for (int i = 0; i < TLOG.nexc; i++) if (TLOG.exc[i].seq > TLOG.seq) TLOG.seq = TLOG.exc[i].seq;
  dh8::log("dh8d: tech log %s loaded: %d flights, %d entries (%d open), %.1f h, %d cycles", TLOG.reg, TLOG.nflt, TLOG.nexc, exc_open(),
            TLOG.air_s / 3600, TLOG.cycles);
}
// registration: letters, digits and '-' of A:ATC ID (the livery's), "DH8D" when empty
static void read_reg(char *o, int n) {
  const char *s = dh8::plat::calc_str("(A:ATC ID, string)");
  int k = 0;
  for (; s && *s && k < n - 1; s++) {
    const char c = *s;
    if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-') o[k++] = c;
    else if (c >= 'a' && c <= 'z') o[k++] = (char)(c - 32);
  }
  o[k] = 0;
  if (!k) std::snprintf(o, n, "DH8D");
}

// ---- entries ----------------------------------------------------------------------------------------------------------------
static TlEntry *find_seq(int seq) { for (int i = 0; i < TLOG.nexc; i++) if (TLOG.exc[i].seq == seq) return &TLOG.exc[i]; return nullptr; }
static int add_rec(int kind, int eng, double peak, double limit, double dur, double alt, double ias, double t_utc) {
  if (TLOG.nexc >= EXC_MAX) {   // drop the oldest signed-off entry, else the oldest
    int drop = 0;
    for (int i = 0; i < TLOG.nexc; i++) if (!TLOG.exc[i].open) { drop = i; break; }
    std::memmove(TLOG.exc + drop, TLOG.exc + drop + 1, sizeof(TlEntry) * (TLOG.nexc - drop - 1));
    TLOG.nexc--;
  }
  TlEntry &r = TLOG.exc[TLOG.nexc++];
  r = TlEntry{};
  r.seq = ++TLOG.seq; r.kind = kind; r.eng = eng; r.peak = peak; r.limit = limit; r.dur = dur; r.alt = alt; r.ias = ias;
  date(r.y, r.mo, r.d); r.utc = t_utc; r.open = true;
  g_rec_session++;
  lvs(lv_rec, g_rec_session); lvs(lv_last, kind + 1);
  dh8::log("dh8d: EXCEEDANCE %s%s%d: %.2f %s (limit %.2f) at %.0f ft, %.0f KIAS", kExcName[kind], eng ? " eng " : "", eng, peak, kExcUnit[kind],
            limit, alt, ias);
  return r.seq;
}
static void event(int kind, int eng, double v, double lim) { add_rec(kind, eng, v, lim, 0, S.alt, S.ias, utc()); techlog_save(); }
void exc_signoff_all() {
  lvs(lv_rst, 1);   // maintenance reset of the ENG / APU records (fadec.cpp takes it back after one frame)
  int n = 0;
  for (int i = 0; i < TLOG.nexc; i++) if (TLOG.exc[i].open) { TLOG.exc[i].open = false; n++; }
  dh8::log("dh8d: tech log %s: %d entries signed off", TLOG.reg, n);
  techlog_save();
}

// a condition held: an entry from min_t on, worst value and duration updated while it lasts, closed 1 s after it ends
struct Mon { bool on; double t, off_t, peak, lim, alt, ias, t0; int seq; };
static Mon M[EX_KIND_N][3];
static void watch(int kind, int eng, bool cond, double v, double lim, bool hi, double min_t) {
  Mon &m = M[kind][eng];
  const double t = dt();
  if (cond) {
    if (!m.on) { m = Mon{}; m.on = true; m.peak = v; m.alt = S.alt; m.ias = S.ias; m.t0 = utc(); m.seq = 0; }
    m.off_t = 0; m.t += t; m.lim = lim;
    m.peak = hi ? std::fmax(m.peak, v) : std::fmin(m.peak, v);
    if (!m.seq && m.t >= min_t) m.seq = add_rec(kind, eng, m.peak, lim, m.t, m.alt, m.ias, m.t0);
    if (TlEntry *r = m.seq ? find_seq(m.seq) : nullptr) { r->peak = m.peak; r->dur = m.t; }
  } else if (m.on) {
    m.off_t += t;
    if (m.off_t > 1.0) { m.on = false; if (m.seq) techlog_save(); m.seq = 0; }
  }
}

// ---- limits -----------------------------------------------------------------------------------------------------------------
static double vmo(double alt) {
  static const double A[6] = {8000, 10000, 18000, 20000, 25000, 99999}, V[6] = {245, 282, 286, 275, 248, 248};
  if (alt <= A[0]) return V[0];
  for (int i = 1; i < 6; i++) if (alt <= A[i]) return V[i - 1] + (V[i] - V[i - 1]) * (alt - A[i - 1]) / (A[i] - A[i - 1]);
  return V[5];
}
static double vfe(double deg) {
  static const double D[4] = {5, 10, 15, 35}, V[4] = {200, 181, 172, 158};
  for (int i = 0; i < 4; i++) if (deg <= D[i] + 0.5) return V[i];
  return V[3];
}

// ---- update ------------------------------------------------------------------------------------------------------------------
static bool was_air = false, alt_ext_prev = false, ap_prev = false, touched_prev = false, run_prev[2], apu_prev = false;
static double air_t = 0, gnd_t = 0, park_t = 0, min_vs = 0, td_g = 0, td_g_t = -1, save_t = 0;
static FlightRec cur;
static int load_seq = -1;
static double boot_t = 0;

static void init() {
  lv_rec = lv("DH8D_EXC_REC"); lv_open = lv("DH8D_EXC_OPEN"); lv_last = lv("DH8D_EXC_LAST"); lv_flt = lv("DH8D_LOG_FLIGHTS"); lv_phase = lv("DH8D_LOG_PHASE");
  lv_rst = lv("DH8D_EXC_RESET"); lv_ra = lv("DH8D_ROLL_AUTH"); lv_rf = lv("DH8D_RUD_FULL");
  for (int i = 0; i < 2; i++) {
    for (int k = 0; k < 10; k++) { char n[40]; std::snprintf(n, sizeof n, "DH8D_EXC_%s%d", kEngExc[k], i + 1); lv_eng[i][k] = lv(n); eng_prev[i][k] = false; }
    for (int k = 0; k < 4; k++) {
      char n[40]; std::snprintf(n, sizeof n, "DH8D_EXC_%s_PK%d", kEngExc[k], i + 1); lv_eng_pk[i][k] = lv(n);
      std::snprintf(n, sizeof n, "DH8D_EXC_%s_T%d", kEngExc[k], i + 1); lv_eng_t[i][k] = lv(n); eng_seq[i][k] = 0;
    }
  }
  lv_apu[0] = lv("DH8D_EXC_APU_STARTER"); lv_apu[1] = lv("DH8D_EXC_APU_AMBIENT"); apu_prev_x[0] = apu_prev_x[1] = false;
  TLOG = TechLog{};
}

// airports still unknown (no SimBrief plan): those of the flight plan in FMS 1
static void fms_route() {
  const dh8::avx::fms::Fpl &p = dh8::avx::fms::fms_inst(1).fpl;
  if (cur.from[0] == '-' && p.has_orig) std::snprintf(cur.from, sizeof cur.from, "%s", p.orig.id.c());
  if (cur.to[0] == '-' && p.has_dest) std::snprintf(cur.to, sizeof cur.to, "%s", p.dest.id.c());
}
static void flight_close() {
  cur.in = utc(); fms_route();
  cur.block_s = cur.out >= 0 ? std::fmod(cur.in - cur.out + 86400, 86400) : 0;
  if (TLOG.nflt >= FLIGHT_MAX) { std::memmove(TLOG.flt, TLOG.flt + 1, sizeof(FlightRec) * (FLIGHT_MAX - 1)); TLOG.nflt = FLIGHT_MAX - 1; }
  TLOG.flt[TLOG.nflt++] = cur;
  dh8::log("dh8d: logbook %s: flight %s-%s, block %.0f min, flight %.0f min, landing %.0f fpm %.2f g", TLOG.reg, cur.from, cur.to,
            cur.block_s / 60, cur.flight_s / 60, cur.rate_fpm, cur.ldg_g);
  techlog_save();
}

static void update() {
  const double t = dt();
  boot_t += t;
  if (boot_t < 2.0) return;                                         // the livery / ATC ID settle first
  if (!TLOG.loaded) {
    char reg[16]; read_reg(reg, sizeof reg);
    TLOG.phase = S.on_ground ? 0 : 2;
    load(reg);
    was_air = !S.on_ground;
    for (int i = 0; i < 2; i++) run_prev[i] = S.en.running[i];
    apu_prev = S.en.apu_run; alt_ext_prev = SX.gear_alt_ext; touched_prev = SX.touched_rwy; ap_prev = S.ap.ap;
    load_seq = state_load_seq();
    cur = FlightRec{}; cur.out = cur.off = cur.on = cur.in = -1;
    std::snprintf(cur.from, sizeof cur.from, "----"); std::snprintf(cur.to, sizeof cur.to, "----");
  }
  if (state_loading()) {                                             // a saved state is put back: nothing of it was flown
    load_seq = state_load_seq() - 1;
    for (int i = 0; i < 2; i++) run_prev[i] = S.en.running[i];
    apu_prev = S.en.apu_run; alt_ext_prev = SX.gear_alt_ext; touched_prev = SX.touched_rwy; ap_prev = S.ap.ap;
    return;
  }
  if (state_load_seq() != load_seq) {                                // flight reload / teleport: no logbook phase across it
    load_seq = state_load_seq();
    TLOG.phase = S.on_ground ? 0 : 2; was_air = !S.on_ground;
  }
  const bool gnd = S.on_ground, air = !gnd;
  const double ias = S.ias, alt = S.alt, flap = a_flap.get();
  const bool any_eng = S.en.running[0] || S.en.running[1];

  // ------------------------------------------------------------ totals
  for (int i = 0; i < 2; i++) {
    if (S.en.running[i]) TLOG.eng_s[i] += t;
    if (S.en.running[i] && !run_prev[i]) TLOG.eng_starts[i]++;
    run_prev[i] = S.en.running[i];
  }
  if (S.en.apu_run) TLOG.apu_s += t;
  if (S.en.apu_run && !apu_prev) TLOG.apu_starts++;
  apu_prev = S.en.apu_run;
  if (air) TLOG.air_s += t;
  if (TLOG.phase >= 1) TLOG.block_s += t;
  save_t += t;
  if (save_t > 300 && (any_eng || air)) { save_t = 0; techlog_save(); }

  // ------------------------------------------------------------ phases (logbook)
  air_t = air ? air_t + t : 0;
  gnd_t = gnd ? gnd_t + t : 0;
  park_t = gnd && S.gs < 1 && !any_eng ? park_t + t : 0;
  // touchdown sink rate: vertical speed of the last airborne frame (+ the sim's touchdown velocity when it gives one)
  if (air) min_vs = S.vs;
  switch (TLOG.phase) {
    case 0:   // off blocks: the pushback starts, or the aircraft taxies out under its own power
      if (gnd && ((S.gs > 3 && any_eng) || (efb::TUG.state && std::fabs(efb::TUG.v) > 0.5))) {
        TLOG.phase = 1;
        cur = FlightRec{}; date(cur.y, cur.mo, cur.d); cur.out = utc(); cur.off = cur.on = cur.in = -1;
        const bool ofp = efb::OFP_ok && efb::OFP.orig[0];
        std::snprintf(cur.from, sizeof cur.from, "%s", ofp ? efb::OFP.orig : "----");
        std::snprintf(cur.to, sizeof cur.to, "%s", ofp && efb::OFP.dest[0] ? efb::OFP.dest : "----");
        fms_route();
        dh8::log("dh8d: logbook: block off");
      }
      break;
    case 1:
      if (air && air_t > 0.5 && ias > 50) { TLOG.phase = 2; cur.off = utc(); dh8::log("dh8d: logbook: take-off"); }
      else if (park_t > 600) TLOG.phase = 0;                           // back on the stand, engines off: no flight
      break;
    case 2:
      if (gnd && gnd_t > 0.0 && was_air) {
        TLOG.phase = 3;
        cur.on = utc();
        if (cur.off >= 0) cur.flight_s = std::fmod(cur.on - cur.off + 86400, 86400);
        const double tdv = a_tdv.get();
        cur.rate_fpm = std::fmax(-min_vs, tdv == tdv && tdv > 0 ? tdv * 60 : 0);
        td_g = a_g.get(); td_g_t = 0;
        TLOG.landings++; TLOG.cycles++;
        dh8::log("dh8d: logbook: touchdown %.0f fpm", cur.rate_fpm);
        if (cur.rate_fpm >= 600) event(EX_HARD_LDG, 0, cur.rate_fpm, 600);
        const double w = a_wt.get();
        if (w == w && w > efb::MLW() + 50) event(EX_OVW_LDG, 0, w, efb::MLW());
      }
      break;
    case 3:
      if (air && air_t > 0.5 && ias > 50) TLOG.phase = 2;              // touch and go
      else if (park_t > 2) { TLOG.phase = 0; flight_close(); }          // on blocks: stopped, engines off
      break;
    default: TLOG.phase = 0;
  }
  if (td_g_t >= 0) { td_g_t += t; td_g = std::fmax(td_g, a_g.get()); cur.ldg_g = td_g; if (td_g_t > 1.0) td_g_t = -1; }
  was_air = air;

  // ------------------------------------------------------------ airframe limits
  watch(EX_VMO, 0, air && ias > vmo(alt) + 1, ias, vmo(alt), true, 1.0);
  const double vf = vfe(flap);
  watch(EX_VFE, 0, air && flap > 1 && ias > vf + 1, ias, vf, true, 1.0);
  bool g_up = true, g_dn = true;
  for (int i = 0; i < 3; i++) { g_up &= S.hy.gear[i] < 0.02; g_dn &= S.hy.gear[i] > 0.98 && S.hy.gear_locked[i]; }
  watch(EX_VLE, 0, air && g_dn && ias > 216, ias, 215, true, 1.0);
  watch(EX_VLO, 0, air && !g_dn && !g_up && ias > 201, ias, 200, true, 1.0);
  if (SX.gear_alt_ext && !alt_ext_prev && air && ias > 185) event(EX_ALT_GEAR, 0, ias, 185);
  alt_ext_prev = SX.gear_alt_ext;
  watch(EX_TYRE, 0, gnd && S.gs > 182, S.gs, 182, true, 0.5);
  {
    const double g = a_g.get();
    const bool fl_dn = flap > 1;
    const double gmax = fl_dn ? 2.0 : 2.5, gmin = fl_dn ? 0.0 : -1.0;
    watch(EX_G_POS, 0, air && air_t > 1 && g > gmax, g, gmax, true, 0.1);
    watch(EX_G_NEG, 0, air && air_t > 1 && g < gmin, g, gmin, false, 0.1);
  }
  if (SX.touched_rwy && !touched_prev) event(EX_TAIL, 0, S.pitch, 7.5);
  touched_prev = SX.touched_rwy;
  watch(EX_GEAR_FLAP_ALT, 0, air && alt > 15000 && (flap > 1 || !g_up), alt, 15000, true, 2.0);
  {
    const double ka = lvg(lv_ra), kr = lvg(lv_rf);
    const double defl = std::fmax(std::fabs(a_elev.get()), std::fmax(std::fabs(a_ail.get()) / (ka > 0.2 ? ka : 1), std::fabs(a_rud.get()) / (kr > 0.2 ? kr : 1)));
    watch(EX_VA, 0, air && ias > 204 && defl > 0.9, ias, 204, true, 0.3);
  }
  if (S.ap.ap && !ap_prev && air && S.ra < 1000 && S.vs > 300) event(EX_AP_LOW, 0, S.ra, 1000);
  ap_prev = S.ap.ap;
  watch(EX_AP_LOW, 0, air && S.ap.ap && S.ra < 200 && S.vs < -200, S.ra, 200, false, 0.5);

  // ------------------------------------------------------------ engines + APU: the system records (rising edges)
  for (int i = 0; i < 2; i++) {
    const Eng &e = S.en;
    for (int k = 0; k < 10; k++) {
      const bool f = lvg(lv_eng[i][k]) > 0.5;
      if (f && !eng_prev[i][k]) {
        double v = 0;
        if (k < 4) v = lvg(lv_eng_pk[i][k]);
        else if (k == 4) v = e.oil_p[i];
        else if (k == 5) v = e.oil_t[i];
        else if (k == 6) v = PW.mtop_time[i];
        const int seq = add_rec(kEngKind[k], i + 1, v, kEngLim[k], k < 4 ? lvg(lv_eng_t[i][k]) : 0, S.alt, S.ias, utc());
        if (k < 4) eng_seq[i][k] = seq;
        techlog_save();
      }
      if (!f && k < 4) eng_seq[i][k] = 0;
      if (f && k < 4 && eng_seq[i][k]) if (TlEntry *r = find_seq(eng_seq[i][k])) { r->peak = std::fmax(r->peak, lvg(lv_eng_pk[i][k])); r->dur = lvg(lv_eng_t[i][k]); }
      eng_prev[i][k] = f;
    }
  }
  for (int k = 0; k < 2; k++) {
    const bool f = lvg(lv_apu[k]) > 0.5;
    if (f && !apu_prev_x[k]) {
      const double hi = std::fmin(30.0, 40 - 1.98 * S.alt / 1000);   // apu.cpp ambient limits: ISA + 25 (max 30 C), -54 C
      if (k == 0) event(EX_APU_STARTER, 0, 0, 0); else event(EX_APU_AMBIENT, 0, S.oat, S.oat < -54 ? -54 : hi);
    }
    apu_prev_x[k] = f;
  }
  lvs(lv_open, exc_open());
  lvs(lv_flt, TLOG.nflt);
  lvs(lv_phase, TLOG.phase);
}

}  // namespace dh8d

DH8D_SYSTEM(exceed, ::dh8d::O_CWP + 4, ::dh8d::init, ::dh8d::update)
