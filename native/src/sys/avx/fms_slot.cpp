// The FMS part of an aircraft state slot (dh8d-fs/efb/efb_slots.cpp): both computers with flight plan, legs, vertical path, fuel, performance, messages
// and the page shown. The settings, the pilot data base, the stored routes and the datalink are not part of a state: they stay as they are.
//   F <section><1|2> <bytes> <hex>
#include "fms_ctx.h"
#include "fms_slot.h"
#include <new>

namespace dh8 {
namespace avx {
namespace fms {
unsigned save_layout_sig();      // fms_fpl.cpp
void hold_seq_min(int id);       // fms_lnav.cpp
void msg_seq_min(int seq);       // fms_pages.cpp
namespace {
struct Stage { Fpl fpl; Ln ln; Vn vn; Fueld fueld; Perf perf; Pwr pwr; Ui ui; int nmsgs = 0; Msg msgs[4]; Extra x; int items = -1; unsigned have = 0; int ver = 0; };
Stage *st[2] = {nullptr, nullptr};
Pair pair_; bool have_pair = false, same_ver = false;      // same_ver: the plan data are laid out as in this version
double zulu_ = NIL;
enum { S_PLAN = 1, S_ITEMS = 2, S_LEG = 4, S_VERT = 8, S_FUEL = 16, S_PERF = 32, S_PWR = 64, S_UI = 128, S_MSG = 256, S_EXTRA = 512, S_ALL = 1023 };
struct PlanHead { bool has_orig, has_dest; Wpt orig, dest; Dep dep; ArrP arr; double ta, crz; S16 flt_id; int n; };
// pages that need nothing but the FMS data; from any other one the flight plan is shown
bool plain_page(const S16 &p) {
  static const char *const OK[] = {"INIT", "NAV", "FPL", "FUEL", "VNAV", "DATA", "PERF", "TUNE", "MSG", "LANDING", "MENU"};
  for (const char *k : OK) if (p == k) return true;
  return false;
}
void put(dh8d::TextOut &o, const char *tag, int id, const void *p, unsigned n) { o.f("F %s%d %u ", tag, id, n); o.hex(p, (int)n); o.add("\n", 1); }
int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }
bool take(const char *h, unsigned n, void *dst, unsigned want) {
  if (n != want) { dlog(0, "slot: an FMS section has %u bytes, this version %u: left out", n, want); return false; }
  unsigned char *d = (unsigned char *)dst;
  for (unsigned i = 0; i < n; i++) { const int a = hexv(h[2 * i]), b = hexv(h[2 * i + 1]); if (a < 0 || b < 0) return false; d[i] = (unsigned char)(a * 16 + b); }
  return true;
}
void shift(double &z, double d) { if (has(z)) z = lua_mod(z + d, 86400); }
}  // namespace

void slot_save(dh8d::TextOut &o) {
  o.f("F sig0 4 "); const unsigned sig = save_layout_sig(); o.hex(&sig, 4); o.add("\n", 1);
  for (int id = 1; id <= 2; id++) {
    const Fms &f = fms_inst(id);
    static const PlanHead none{}; static PlanHead h; std::memcpy((void *)&h, (const void *)&none, sizeof h);
    h.has_orig = f.fpl.has_orig; h.has_dest = f.fpl.has_dest; h.orig = f.fpl.orig; h.dest = f.fpl.dest; h.dep = f.fpl.dep; h.arr = f.fpl.arr;
    h.ta = f.fpl.ta; h.crz = f.fpl.crz; h.flt_id = f.fpl.flt_id; h.n = f.fpl.n;
    put(o, "plan", id, &h, sizeof h);
    if (f.fpl.n > 0) put(o, "items", id, f.fpl.items, (unsigned)(sizeof(Item) * (unsigned)f.fpl.n));
    put(o, "leg", id, &f.ln, sizeof f.ln); put(o, "vert", id, &f.vn, sizeof f.vn); put(o, "fuel", id, &f.fueld, sizeof f.fueld);
    put(o, "perf", id, &f.perf, sizeof f.perf); put(o, "power", id, &f.pwr, sizeof f.pwr); put(o, "page", id, &f.ui, sizeof f.ui);
    put(o, "msgs", id, f.msgs, sizeof f.msgs); put(o, "nmsg", id, &f.nmsgs, sizeof f.nmsgs); put(o, "extra", id, f.x, sizeof *f.x);
  }
  put(o, "pair", 0, &PAIR, sizeof PAIR);
  put(o, "time", 0, &fms_inst(1).pos.zulu, sizeof(double));
}
void slot_begin() {
  for (int i = 0; i < 2; i++) { if (!st[i]) st[i] = new (std::nothrow) Stage; if (st[i]) *st[i] = Stage{}; }
  have_pair = same_ver = false; zulu_ = NIL;
}
bool slot_line(const char *ln, int len) {
  if (len < 6 || ln[0] != 'F' || ln[1] != ' ') return false;
  char tag[12] = ""; unsigned n = 0; int used = 0;
  static char head[48]; const int hl = len < 47 ? len : 47; std::memcpy(head, ln + 2, (size_t)(hl - 2 > 0 ? hl - 2 : 0)); head[hl - 2] = 0;
  if (std::sscanf(head, "%11s %u %n", tag, &n, &used) < 2 || used <= 0) return false;
  const char *h = ln + 2 + used;
  if (n > (1u << 21) || (long)(ln + len - h) < 2 * (long)n) return false;
  const int k = (int)std::strlen(tag) - 1;
  if (k < 1) return false;
  const int id = tag[k] - '0'; tag[k] = 0;
  auto is = [&](const char *t) { return !std::strcmp(tag, t); };
  if (id == 0) {
    if (is("sig")) { unsigned s = 0; same_ver = take(h, n, &s, 4) && s == save_layout_sig(); return true; }
    if (is("pair")) { have_pair = take(h, n, &pair_, sizeof pair_); return true; }
    if (is("time")) { take(h, n, &zulu_, sizeof zulu_); return true; }
    return false;
  }
  if (id > 2 || !st[id - 1]) return false;
  Stage &s = *st[id - 1];
  auto got = [&](void *d, unsigned want, unsigned bit) { if (take(h, n, d, want)) s.have |= bit; return true; };
  if (is("plan")) {
    static PlanHead p;
    if (!take(h, n, &p, sizeof p) || p.n < 0 || p.n > MAXI) return false;
    s.fpl.has_orig = p.has_orig; s.fpl.has_dest = p.has_dest; s.fpl.orig = p.orig; s.fpl.dest = p.dest; s.fpl.dep = p.dep; s.fpl.arr = p.arr;
    s.fpl.ta = p.ta; s.fpl.crz = p.crz; s.fpl.flt_id = p.flt_id; s.items = p.n; s.fpl.n = 0; s.have |= S_PLAN;
    if (p.n == 0) s.have |= S_ITEMS;
    return true;
  }
  if (is("items")) {
    if (s.items <= 0 || !take(h, n, s.fpl.items, (unsigned)(sizeof(Item) * (unsigned)s.items))) return false;
    s.fpl.n = s.items; s.have |= S_ITEMS;
    return true;
  }
  if (is("leg")) return got(&s.ln, sizeof s.ln, S_LEG);
  if (is("vert")) return got(&s.vn, sizeof s.vn, S_VERT);
  if (is("fuel")) return got(&s.fueld, sizeof s.fueld, S_FUEL);
  if (is("perf")) return got(&s.perf, sizeof s.perf, S_PERF);
  if (is("power")) return got(&s.pwr, sizeof s.pwr, S_PWR);
  if (is("page")) return got(&s.ui, sizeof s.ui, S_UI);
  if (is("msgs")) return got(s.msgs, sizeof s.msgs, S_MSG);
  if (is("nmsg")) return got(&s.nmsgs, sizeof s.nmsgs, 0);
  if (is("extra")) return got(&s.x, sizeof s.x, S_EXTRA);
  return false;
}
bool slot_complete() { return same_ver && st[0] && st[1] && st[0]->have == S_ALL && st[1]->have == S_ALL; }
void slot_apply(bool here, bool first) {
  if (!slot_complete()) return;
  const int cur = FMS_ID;
  for (int id = 1; id <= 2; id++) {
    fms_enter(id);
    Stage &s = *st[id - 1];
    if (first) {
      int mx = 0, hx = s.ln.hold.id;
      for (int i = 0; i < s.fpl.n; i++) { if (s.fpl.items[i].uid > mx) mx = s.fpl.items[i].uid; if (s.fpl.items[i].hold_ref > hx) hx = s.fpl.items[i].hold_ref; }
      while (new_uid() < mx) {}
      hold_seq_min(hx);
      for (int i = 0; i < 4; i++) msg_seq_min(s.msgs[i].seq);
      s.ver = FPL.ver + 1;
      const double d = has(zulu_) && has(POS.zulu) ? POS.zulu - zulu_ : 0;      // times of day keep their distance from the present
      shift(s.ln.fr_z, d); shift(s.perf.takeoff_z, d); shift(s.perf.land_z, d); shift(s.perf.block_start, d); shift(s.pwr.off_z, d); shift(s.pwr.stby_z, d);
      if (!plain_page(s.ui.page)) { s.ui.page = s.pwr.accepted ? "FPL" : "INIT"; s.ui.sub = 1; }
      s.ui.cur = ""; s.ui.buf = ""; s.ui.nstack = 0; s.ui.err = ""; s.ui.bad = ""; s.ui.srch = false; s.ui.del_armed = 0; s.ui.list_ret = ListRet{}; s.ui.dim_inset = false;
      s.fpl.ver = s.ver;
    }
    FPL = s.fpl; FUELD = s.fueld; PWR = s.pwr; UI = s.ui; XT = s.x;
    CUR->nmsgs = s.nmsgs < 0 ? 0 : s.nmsgs > 4 ? 4 : s.nmsgs;
    for (int i = 0; i < 4; i++) CUR->msgs[i] = s.msgs[i];
    if (here) { LN = s.ln; VN = s.vn; }
    else if (first) {                                      // another place: the plan is there, the leg flown and the path are found anew
      LN = Ln{}; VN = Vn{}; VN.tgt_vs = -SETTINGS.def_vs; VN.fpa = SETTINGS.def_fpa;
      for (int i = FPL.n; i >= 1; i--) if (IT(i).t == IT_HOLD) fpl_remove(i);
      s.fpl = FPL; s.fpl.ver = s.ver; FPL.ver = s.ver;
    }
    PERF = s.perf;
  }
  if (have_pair) PAIR = pair_;
  fms_enter(cur);
}

}  // namespace fms
}  // namespace avx
}  // namespace dh8
