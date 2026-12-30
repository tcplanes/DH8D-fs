#pragma once

namespace dh8 {
namespace schook {
// lv_pull start (slave: run the host's broadcast commands; host: inject the slaves' cockpit inputs)
extern void (*pre_pull)();
// true while this PC is crew (slave) in a shared cockpit: local automatics that would fight the host's state stay off
extern bool slave;
// true on host and crew while a shared cockpit session runs (dh8sc/active = 1)
extern bool session;
struct Blob { const char *name; void *p; int n; };
void blob_add(const char *name, void *p, int n);
int blob_count();
const Blob &blob(int i);
// lv_pull is about to apply a cockpit input. kind = LvKind (LV_DREF / LV_CMD_HOLD / LV_CMD_ONCE / LV_SIM), name = dataref
// or command, idx = dataref index (-1 none), lvar = the cockpit L:var, v = its raw value. true = consumed: the input is
// forwarded to the host and NOT applied here (lv_pull still does the L:var bookkeeping: -1 / once counters back to 0)
extern bool (*input)(int kind, const char *name, int idx, const char *lvar, double v);
// lv_pull dispatched a cockpit command phase (host: broadcast to the slaves)
extern void (*cmd)(const char *name, int phase);
// after sys_update_all, before sim_frame_end / lv_push (host: publish the state; slave: adopt the host's state)
extern void (*post_systems)();
extern bool (*touch)(int area, int kind, float x, float y, float v);
// the next touch from the crew / host to replay here (false = none left)
extern bool (*touch_remote)(int *area, int *kind, float *x, float *y, float *v);
// dyn scalars (names built at run time): count and name of dyn slot j (state id = D_COUNT + j)
int dyn_count();
const char *dyn_name(int j);
int arr_base();   // state id of array element 0 (D_COUNT + DYN_MAX): array element k = arr_base() + k
}  // namespace schook
}  // namespace dh8
