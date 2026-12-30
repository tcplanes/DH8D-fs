#include "dh8d.h"
#include "sound_vo.gen.h"
#include "pwr.h"
#include "snddbg.h"
#include <cmath>
#include <cstring>

namespace dh8d {
namespace snd {

static inline double sm(double e0, double e1, double v) { const double t = clamp((v - e0) / (e1 - e0), 0, 1); return t * t * (3 - 2 * t); }

// ---- output L:vars ------------------------------------------------------------------------------------------------------------
struct Loop { const char *name; int id; double amp; double tc_up, tc_dn; double out; };
enum LoopId {
  L_AW_FIRE, L_AW_SHAKER, L_AW_CLACKER, L_AW_GEAR_HORN, L_AW_CONFIG, L_AW_TRIM, L_AW_ELT,
  L_N };
static Loop LP[L_N] = {
  {"DH8DSND_AW_FIRE"}, {"DH8DSND_AW_SHAKER"}, {"DH8DSND_AW_CLACKER"}, {"DH8DSND_AW_GEAR_HORN"}, {"DH8DSND_AW_CONFIG"},
  {"DH8DSND_AW_TRIM"}, {"DH8DSND_AW_ELT"},
  };

enum ShotId {
  S_AW_TRIPLE, S_AW_SINGLE, S_AW_ALT, S_AW_CABIN, S_AW_PAX, S_AW_PUSHER, S_AW_CABIN1, S_AW_SELCAL, S_AW_AP_DISC, S_N };
static const char *const kShot[S_N] = {
  "DH8DSND_AW_TRIPLE", "DH8DSND_AW_SINGLE", "DH8DSND_AW_ALT", "DH8DSND_AW_CABIN", "DH8DSND_AW_PAX", "DH8DSND_AW_PUSHER",
  "DH8DSND_AW_CABIN1", "DH8DSND_AW_SELCAL", "DH8DSND_AW_AP_DISC"};
static int shot_id[S_N];
static double shot_cnt[S_N];
static bool shot_fired[S_N];
static void shot(int s) {                       // at most one trigger per sound per frame
  if (shot_fired[s]) return;
  shot_fired[s] = true;
  shot_cnt[s] = lvg(shot_id[s]) + 1;
  sdbg::shotv(shot_id[s], 0); lvs(shot_id[s], shot_cnt[s]);
}

// ---- inputs ------------------------------------------------------------------------------------------------------------------
enum InId {
  I_CUT_ENG, I_CUT_ENV, I_CUT_SYS, I_CUT_CLICK, I_CUT_WARN, I_CUT_VOICE,
  I_FIRE_BELL, I_GEAR_HORN, I_SHAKER, I_OVSPD, I_TOCFG, I_AP_DISC, I_TRIM_WARN,
  I_WARN_CHIME, I_CAUT_CHIME, I_ALT_ALERT, I_PAX_CHIME, I_CABIN_CALL, I_VOICE, I_VOICE_SEQ, I_PUSHER, I_CABIN_CHIME, I_SELCAL, I_BETA_HORN, I_TRIG1, I_TRIG2, I_ELT, I_N };
static const char *const kIn[I_N] = {
  "DH8DSND_CUT_ENG", "DH8DSND_CUT_ENV", "DH8DSND_CUT_SYS", "DH8DSND_CUT_CLICK", "DH8DSND_CUT_WARN", "DH8DSND_CUT_VOICE",
  "DH8D_SND_FIRE_BELL", "DH8D_SND_GEAR_HORN", "DH8D_AUR_SHAKER",
  "DH8D_AUR_OVSPD", "DH8D_AUR_TOCFG", "DH8D_SND_AP_DISC", "DH8D_SND_TRIM_WARN",
  "DH8D_SND_WARN_CHIME", "DH8D_SND_CAUTION_CHIME", "DH8D_SND_ALT_ALERT", "DH8D_SND_PAX_CHIME", "DH8D_SND_CABIN_CALL",
  "DH8D_AUR_VOICE", "DH8D_AUR_VOICE_SEQ", "DH8D_STALL_PUSHER", "DH8D_SND_CABIN_CHIME", "DH8D_SND_SELCAL", "DH8D_AUR_BETA_HORN", "DH8D_PL1_TRIG", "DH8D_PL2_TRIG", "DH8D_SND_ELT" };
static int in_id[I_N];
static double in_prev[I_N];
static inline double in(int i) { const double v = lvg(in_id[i]); return v == v ? v : 0; }
static inline double keep(int i) { return 1 - clamp(in(i), 0, 1); }       // CUT -> volume factor

// ---- state -------------------------------------------------------------------------------------------------------------------
// voices
static int vo_id[2] = {-1, -1}, vo_busy = -1, vo_next = 0;
static double vo_reset[2] = {-1, -1}, vo_end = 0, vo_seq_prev = 0;
static bool vo_seq_init = false;

static void set_loop(int l, double amp) { LP[l].amp = clamp(amp, 0, 1.5); }

static void init() {
  for (auto &l : LP) { l.id = lv(l.name); l.amp = 0; l.out = 0; if (!l.tc_up) { l.tc_up = 0.12; l.tc_dn = 0.25; } }
  for (int s = 0; s < S_N; s++) { shot_id[s] = lv(kShot[s]); shot_cnt[s] = lvg(shot_id[s]); }
  for (int i = 0; i < I_N; i++) { in_id[i] = lv(kIn[i]); in_prev[i] = in(i); }
  vo_id[0] = lv("DH8DSND_VO_A"); vo_id[1] = lv("DH8DSND_VO_B"); vo_busy = lv("DH8DSND_VOICE_BUSY");
  // warning loops react fast
  for (int l = L_AW_FIRE; l <= L_AW_TRIM; l++) { LP[l].tc_up = 0.01; LP[l].tc_dn = 0.03; }
}

static void pre() {                              // O_INPUT + 5
  for (bool &f : shot_fired) f = false;
}

static void warnings(double kWarn) {
  // the tone generator gives one continuous tone at a time: fire, take-off configuration, trim in motion, overspeed, landing gear, beta
  // (top = rank of the highest one wanted); the chimes and the autopilot horns come on top
  const bool beta = in(I_BETA_HORN) > 0.5 && (in(I_TRIG1) > 0.5 || in(I_TRIG2) > 0.5);
  const int top = in(I_FIRE_BELL) > 0.5 ? 1 : in(I_TOCFG) > 0.5 ? 2 : in(I_TRIM_WARN) > 0.5 ? 3 : in(I_OVSPD) > 0.5 ? 4 : in(I_GEAR_HORN) > 0.5 || beta ? 5 : 0;
  set_loop(L_AW_FIRE, top == 1 ? kWarn : 0);
  set_loop(L_AW_SHAKER, kWarn * (in(I_SHAKER) > 0.5 ? 1 : 0));
  set_loop(L_AW_CLACKER, top == 4 ? kWarn : 0);
  // beta warning horn (fadec.cpp: in flight) with a FLT IDLE gate trigger lifted, on the gear horn's tone. A lever the gate merely holds
  // (hardware axis at its idle stop in a descent) stays silent
  set_loop(L_AW_GEAR_HORN, top == 5 ? kWarn : 0);
  set_loop(L_AW_CONFIG, top == 2 ? kWarn : 0);
  {   // autopilot disengage: three short horns at once; after an automatic disconnect again every 2 s until AP DISC
    static double ap_t = 0;
    if (in(I_AP_DISC) > 0.5) { if (ap_t <= 0) { shot(S_AW_AP_DISC); ap_t = 2.0; } ap_t -= dt(); } else ap_t = 0;
  }
  set_loop(L_AW_TRIM, top == 3 ? kWarn : 0);
  set_loop(L_AW_ELT, 0.5 * kWarn * clamp(in(I_ELT), 0, 1));                 // sweep of the emergency transmitter on 121.5 MHz, at the volume of that receiver (recorders.cpp)
  // counters from the systems -> one-shots (first frame only records)
  const struct { int in; int s; } C[] = {{I_WARN_CHIME, S_AW_TRIPLE}, {I_CAUT_CHIME, S_AW_SINGLE}, {I_ALT_ALERT, S_AW_ALT},
                                         {I_PAX_CHIME, S_AW_PAX}, {I_CABIN_CALL, S_AW_CABIN},
                                         {I_CABIN_CHIME, S_AW_CABIN1}, {I_SELCAL, S_AW_SELCAL}};
  for (const auto &c : C) if (in(c.in) != in_prev[c.in] && in(c.in) != 0) shot(c.s);
  if (in(I_PUSHER) > 0.5 && in_prev[I_PUSHER] <= 0.5) shot(S_AW_PUSHER);    // stall.cpp: pusher firing (incl. pusher test)
}

static void voices() {
  const double tn = now(), seq = in(I_VOICE_SEQ);
  if (!vo_seq_init) { vo_seq_init = true; vo_seq_prev = seq; }
  if (seq != vo_seq_prev) {
    vo_seq_prev = seq;
    const int au = (int)std::lround(in(I_VOICE));
    for (int k = 0; k < sndgen::kVoiceN; k++)
      if (sndgen::kVoice[k].au == au) {
        const int ch = vo_next; vo_next ^= 1;
        sdbg::shotv(vo_id[ch], sndgen::kVoice[k].idx); lvs(vo_id[ch], sndgen::kVoice[k].idx);
        vo_reset[ch] = tn + 0.15;
        vo_end = tn + sndgen::kVoice[k].sec;
        break;
      }
  }
  for (int ch = 0; ch < 2 && dh8::frame_sub() == 0; ch++) if (vo_reset[ch] >= 0 && tn >= vo_reset[ch]) {   // the simulator sees it for one frame at least
    vo_reset[ch] = -1; lvs(vo_id[ch], 0); }
  static int id_gt = -1; if (id_gt < 0) id_gt = lv("DH8DSND_GPWS_TEST");   // GPWS test: one track with all its calls, starts with the press (gpws.cpp)
  const double ga = W2.gpws_aud && dt() > 0 ? keep(I_CUT_VOICE) : 0; lvs(id_gt, sdbg::loopv(id_gt, ga > 0.012 ? ga * ga : 0));
  lvs(vo_busy, tn < vo_end || W2.gpws_aud ? 1 : 0);
}

static void post() {                             // O_CWP + 5: after every system and the CWP
  const bool paused = dt() <= 0;
  warnings(keep(I_CUT_WARN));
  voices();
  for (int i = 0; i < I_N; i++) in_prev[i] = in(i);
  for (auto &l : LP) {
    if (!paused) l.out = lag(l.out, l.amp, l.amp > l.out ? l.tc_up : l.tc_dn, dt());
    const double a = l.out < 0.012 ? 0 : l.out;
    lvs(l.id, sdbg::loopv(l.id, a > 0 ? std::fmax(a * a, 0.001) : 0));
  }
}

}  // namespace snd
}  // namespace dh8d

DH8D_SYSTEM(sound_in, ::dh8d::O_INPUT + 5, ::dh8d::snd::init, ::dh8d::snd::pre)
DH8D_SYSTEM(sound_out, ::dh8d::O_CWP + 5, nullptr, ::dh8d::snd::post)
