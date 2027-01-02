#pragma once
#include <cstdint>
#include <cstddef>
#include "../gen/drefs.gen.h"

namespace dh8 {

// ---- scalar / array / string state ------------------------------------------------------------------------------
double get(D id);
void set(D id, double v);              // int datarefs store the value truncated toward 0
double geta(DA id, int i);             // i 0-based; out of range -> 0
void seta(DA id, int i, double v);
const char *gets(DS id);
void sets(DS id, const char *s);
int dyn(const char *name, char type);  // id for ANY dataref name ("name[i]" = array element); same storage as the L:var rows

double frame_dt();
double run_time();                     // s since module start
void run_time_ahead(double t);         // a saved state is loaded: its ages need a clock at least as old
int frame_sub();                       // sub-step of a long frame: 0 = the first (or only) one
bool sim_paused_held();

enum Phase { BEGIN = 0, CONTINUE = 1, END = 2 };
typedef void (*CmdFn)(Phase ph, void *ud);
void on_command(C id, CmdFn fn, void *ud = nullptr);              // several handlers allowed, called in registration order
void on_sim_command(const char *xp_cmd, CmdFn fn, void *ud = nullptr);  // sim/... commands the cockpit sends
void run_command(C id, Phase ph);
void run_sim_command(const char *xp_cmd, Phase ph);               // sim/... command: native handlers, else its MSFS K: event
void run_sim_default(const char *xp_cmd, Phase ph);
void on_command_name(const char *name, CmdFn fn, void *ud = nullptr);  // command without a C id (built in loops)
void run_command_name(const char *name, Phase ph);
// Click dispatch contract: dref rows rw w/rw: cockpit L:var -> clamp [min,max] -> state, BEFORE the
// systems of that frame; momentary buttons: 1 on press, -77 (RELEASE_MARK) on release, press kept >= MINH frames;
// hold commands: 1 BEGIN / CONTINUE, -1 or 0 END (-1 cleared); once: count -> N x (BEGIN+END); kind=sim rows
// (L:DH8W_*) -> sim_set on change. Write-only rows are published back when code changes their dataref.

// ---- sim datarefs over MSFS (src/sim) ----------------------------------------------------------------------
double sim(const char *xp_dref, int idx = -1);                    // read; cached by the name's address (no allocation)
void sim_set(const char *xp_dref, double v, int idx = -1);        // write where MSFS allows (A:var set / K: event)
typedef int SimH;                                                 // handle bound at init: no lookup at all in update()
SimH sim_h(const char *xp_dref, int idx = -1);
double sim(SimH h);
void sim_set(SimH h, double v);
int sim_reset_prefix(const char *prefix);                          // every bound dref under prefix -> 0 (count reset)

// ---- raw L:vars (names that are not datarefs: sound package, toolbar menu, touch) ----------------------------------
int lvar_id(const char *name);             // no "L:" prefix; call at init
double lvar_get(int id);
void lvar_set(int id, double v);

// ---- package files (async MSFS file API in the wasm; stdio in the desk twin) -------------------------------------------
// rel = path below html_ui/Pages/VCockpit/Instruments/DH8D-fs/DATA/ (e.g. "nav/Custom Data/earth_fix.dat", "xp/rsbn.dat").
// done() is called exactly once, from a later frame (or at once in the desk); data = nullptr if missing. The buffer is
// freed after done() returns: copy what you keep. Private nav data: never log contents.
typedef void (*FileDone)(const char *rel, const char *data, size_t len, void *ud);
void read_file(const char *rel, FileDone done, void *ud);

// clicks reaction 5 (right after the adopt), main_panel 90 (components 91..99), overhead 100, animation 110,
// electric 120, lights 130, apu 140, engines 150, fuel 160, hydro 170, kskv 180, start 190, controls 200, fire 210,
// antiice 220, msrp 230, brakes 240, sounds 250, panels_2d 260, flight_card 270, efb 280, engine_study 290,
// cockpit_look 300, ..., later scripts 500..599, switch_anim 1000 (last).
struct System {
  const char *name;
  int order;
  void (*init)();
  void (*update)();                    // once per gauge frame
};
void register_system(const System &s);
#define DH8_SYSTEM(NAME, ORDER, INIT, UPDATE) \
  static struct NAME##_reg { NAME##_reg() { ::dh8::register_system({#NAME, ORDER, INIT, UPDATE}); } } NAME##_reg_inst;

typedef unsigned long long GfxCtx;
struct GfxHooks {
  void (*init)(int gauge, GfxCtx ctx);
  void (*draw)(int gauge, GfxCtx ctx, void *draw_data);
  void (*kill)(int gauge, GfxCtx ctx);
  void (*mouse)(int gauge, GfxCtx ctx, float x, float y, unsigned flags);
};
void gfx_register(const GfxHooks *h);
const GfxHooks *gfx_hooks();

// ---- logging -----------------------------------------------------------------------------------------------------
void log(const char *fmt, ...);
void crumb(const char *fmt, ...);

}  // namespace dh8
