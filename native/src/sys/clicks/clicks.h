#pragma once
#include "../../core/dh8.h"

namespace dh8 {
namespace clicks {

D dref(const char *name);
// Array dataref; DA_COUNT when unknown.
DA darr(const char *name);
void arr_set(const char *name, int i, double v);
double arr_get(const char *name, int i);
C cmd_id(const char *name);

// ---- command handlers -------------------------------------------------------------------------------------------
// command handler semantics: phase 0 begin, 1 continue (every frame while held),
// 2 end; duration = s since begin (`duration`).
typedef void (*Handler)(Phase ph, double duration, void *ud);
// Custom command: registered with on_command when the id exists, else by name with on_command_name.
void cmd(const char *name, Handler fn, void *ud = nullptr);
// sim/... command the cockpit sends: handler registered with on_sim_command. A handler that does not consume
// the command (returns 1) forwards it itself with run_sim_command.
void simcmd(const char *xp_cmd, Handler fn, void *ud = nullptr);
// run a sim command once
void sim_once(const char *xp_cmd);
// handler returned 1 (pass-through): the sim command runs too -> core run_sim_default (also recorded in
// pass_log for the tests).
void sim_pass(const char *xp_cmd, Phase ph);
int pass_log(const char *const **names, const Phase **phases);   // test: pass-throughs so far
void pass_log_clear();

void note(const char *what, const char *how, const char *src);
struct Note { const char *what, *how, *src; };
int notes(const Note **out);

// ---- parts -------------------------------------------------------------------------------------------------------
struct Part {
  const char *name;
  int order;
  void (*init)();
  void (*update)(double dt);  // dt = frame_dt()
};
void add_part(const Part &p);
#define CLICKS_PART(NAME, ORDER, INIT, UPDATE) \
  static struct NAME##_cpart { NAME##_cpart() { ::dh8::clicks::add_part({#NAME, ORDER, INIT, UPDATE}); } } NAME##_cpart_inst;

inline double gd(D id) { return get(id); }
inline bool on(D id) { return get(id) > 0; }
double lua_floor(double v);
double clampd(double v, double a, double b);
// shared cockpit role (dh8/crew/ismaster): 0 solo, 1 participant, 2 host
bool participant();

}  // namespace clicks
}  // namespace dh8
