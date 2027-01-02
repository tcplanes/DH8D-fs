#pragma once
#include "gfx.h"

namespace dh8 {
namespace scr {

enum Gauge { PANEL = 0, EFB = 1, REG = 2, COVER = 3, GAUGES = 4 };
static const float COVER_S = 1024;              // COVER: head rest cover of a set (VCockpit04, material DH8D_COVER), dh8d-fs/covers.cpp
static const float REG_W = 2048, REG_H = 256;   // REG: registration placards (VCockpit03, material DH8D_REG), px, y up
struct Screen { const char *name; int gauge; int order; void (*init)(); void (*draw)(); };
void register_screen(const Screen &s);
#define DH8_SCREEN(NAME, GAUGE, ORDER, INIT, DRAW) \
  static struct NAME##_scr { NAME##_scr() { ::dh8::scr::register_screen({#NAME, GAUGE, ORDER, INIT, DRAW}); } } NAME##_scr_inst;

// device mouse phases (avionics screenMouseClick: 1 down, 2 drag, 3 up); kind WHEEL / CURSOR use v / nothing
enum MouseKind { DOWN = 1, DRAG = 2, UP = 3, WHEEL = 4, CURSOR = 5 };
struct Device {
  const char *id;
  float w, h;                              // device px
  void (*init)();
  void (*draw)();                          // device px, y up, clipped to w x h
  void (*mouse)(int kind, float x, float y, float v);
  float (*brightness)();                   // 0..1 (nullptr = 1): black overlay 1 - b
};
void register_device(const Device &d);
#define DH8_DEVICE(NAME, ID, W, H, INIT, DRAW, MOUSE, BRIGHT) \
  static struct NAME##_dev { NAME##_dev() { ::dh8::scr::register_device({ID, W, H, INIT, DRAW, MOUSE, BRIGHT}); } } NAME##_dev_inst;

struct NdFms { int (*count)(); bool (*entry)(int i, double *lat, double *lon, const char **name); };
void set_nd_fms(const NdFms *f);

// common helpers
inline double clampd(double v, double a, double b) { return v < a ? a : v > b ? b : v; }
double now();                              // run time s (blinkers)
int frame_no();                            // drawn frames of the current gauge

}  // namespace scr
}  // namespace dh8
