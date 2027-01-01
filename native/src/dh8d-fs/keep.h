// What a system remembers from one frame to the next, named once: the aircraft state slots of the tablet write it to a file and put it back (efb/efb_slots.cpp).
//   DH8D_KEEP(elec) { KEEP(bus_lock, ext_trip); KEEP_T(on_at); if (k.here()) KEEP(alt_ref); }
#pragma once
#include <type_traits>
#include "dh8d.h"

namespace dh8d {

struct TextOut {              // text that grows
  char *p = nullptr; int n = 0, cap = 0; bool bad = false;
  bool room(int need);
  void add(const char *s, int len);
  void hex(const void *b, int bytes);
  void f(const char *fmt, ...);
};

class Keep {
 public:
  bool save = false;        // true: into the slot, false: back from it
  bool at_place = true;     // the aircraft stands or flies where the slot was saved
  bool gnd = true;          // on the ground
  bool first = true;        // the first frame of a restore (the values are put back for some frames)
  bool here() const { return save || at_place; }            // values that belong to the place: altitudes, legs, cabin pressure
  bool block(const char *name, void *p, int bytes);         // plain data without pointers, taken back only with the same size
  bool num(const char *name, int len, double *v, int n);    // name[len]; loading leaves v alone when the slot does not have it
  bool num(const char *name, double *v, int n);
  void lvar(const char *name);                              // an L:var that is nobody's switch
  void lvar(const char *name, int id);
  template <class... T> void many(const char *names, T &...v) { const char *p = names; (one(p, v, false), ...); }
  template <class... T> void many_t(const char *names, T &...v) { const char *p = names; (one(p, v, true), ...); }

 private:
  template <class T> void one(const char *&p, T &v, bool stamp) {
    typedef typename std::remove_all_extents<T>::type E;
    static_assert(std::is_arithmetic<E>::value || std::is_enum<E>::value, "plain numbers only");
    constexpr int n = (int)(sizeof(T) / sizeof(E));
    static_assert(n <= 512, "use block()");
    while (*p == ' ' || *p == ',') p++;
    const char *a = p;
    int in = 0;
    while (*p && (*p != ',' || in)) { if (*p == '[' || *p == '(') in++; else if (*p == ']' || *p == ')') in--; p++; }
    E *e = reinterpret_cast<E *>(&v);
    static double b[512];
    const double t = stamp ? now() : 0;                      // a time stamp is kept as its age; -1 and the far past mean "none" and stay
    for (int i = 0; i < n; i++) { const double x = (double)e[i]; b[i] = stamp && (x == -1 || x <= -100) ? x + NONE : x - t; }
    if (!num(a, (int)(p - a), b, n) || save) return;
    for (int i = 0; i < n; i++) e[i] = (E)(stamp && b[i] < NONE / 2 ? b[i] - NONE : b[i] + t);
  }
  static constexpr double NONE = -1e15;
};
struct KeepReg { KeepReg(const char *sec, void (*fn)(Keep &)); };
void keep_save(TextOut &o, bool gnd);                 // all systems, one line per value
void keep_clear();                                    // forget the values read last
bool keep_line(const char *ln, int len);              // a line of a slot; false = not one of these
int keep_apply(bool at_place, bool gnd, bool first);  // put the values back; returns how many the slot had
int keep_missing(char *names, int cap);               // values the last keep_apply did not find in the slot
bool state_loading();                                 // a slot is being put back: no sounds, no warnings, no logbook (efb/efb_slots.cpp)

}  // namespace dh8d

#define DH8D_KEEP(SEC) static void keep_##SEC(::dh8d::Keep &k); static ::dh8d::KeepReg keep_reg_##SEC(#SEC, keep_##SEC); static void keep_##SEC([[maybe_unused]] ::dh8d::Keep &k)
#define KEEP(...) k.many(#__VA_ARGS__, __VA_ARGS__)
#define KEEP_T(...) k.many_t(#__VA_ARGS__, __VA_ARGS__)
