#pragma once
#include "dh8d.h"
#include "../gfx/gfx.h"

namespace dh8d {

struct RawKey {                       // KEY / PBM / switch position
  const char *name; int id = -2; double v = 0, prev = 0, held = 0, def = 0;
  void upd() {
    if (id == -2) { id = lv(name); if (def != 0) lvs(id, def); }
    prev = v; v = lvg(id); if (v != v) v = 0;
    held = v >= 0.5 ? held + dt() : 0;
    if (v != prev) dh8::g::cache_touch();
  }
  bool edge() const { return prev < 0.5 && v >= 0.5; }
  bool rel() const { return prev >= 0.5 && v < 0.5; }
  bool down() const { return v >= 0.5; }
  int pos() const { return (int)std::lround(v); }
};
struct RawEnc {                       // ENC: clicks since the last frame (+ CW), push
  const char *inc, *push; int id = -2, pid = -2;
  int take() {
    if (id == -2) { id = lv(inc); pid = push ? lv(push) : -1; }
    const double v = lvg(id); if (v == 0 || v != v) return 0;
    lvs(id, 0); const int n = (int)std::lround(v); dh8::g::cache_touch();
    enc_turned(id, n);
    return n;
  }
  bool pushed() {
    if (pid == -2) { id = lv(inc); pid = push ? lv(push) : -1; }
    if (pid < 0 || lvg(pid) < 0.5) return false;
    lvs(pid, 0); dh8::g::cache_touch(); return true;
  }
};

}  // namespace dh8d
