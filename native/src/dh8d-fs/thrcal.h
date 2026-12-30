#pragma once

namespace dh8d {
namespace thr {

enum Pt { T_AFT = 0, T_DISC, T_FI, T_RAT, T_FWD, T_N };   // full aft (MAX REV), DISC, FLT IDLE, RATING notch, full forward
struct Cal {
  double pt[T_N];   // raw axis position of each point, -1..1 (increasing or decreasing = inverted axis)
  double dz[T_N];   // dead zone half width around each point (raw units 0..0.15); inside it the lever sits on the detent
  bool rev;         // the axis has a reverse range (full aft = MAX REV); off: the lowest axis position is DISC
};
extern const Cal kDefault;                  // linear: raw 0..1 = MAX REV -0.20 .. full forward 1.00 (RATING notch 0.88)
extern const double kOut[T_N];              // lever position of each point
constexpr double DZ_MAX = 0.15, SPAN_MIN = 0.02;   // largest dead zone, smallest live span between two dead zones (raw)

double map(const Cal &c, double raw);       // raw -1..1 -> power lever -0.20 .. 1.00
bool valid(const Cal &c, const char **why); // points in order with a live span between the dead zones
int zone_at(const Cal &c, double raw);      // -1 live range, else the Pt whose dead zone holds raw

struct State { bool on, link; Cal cal[2]; };   // active calibration (= what dh8d_efb.cfg holds)
State &st();
void defaults();                            // calibration off, both levers kDefault, linked
// apply a new calibration (validated by the caller): saved by the caller (efb save_settings); engines running or airborne:
// each lever is held until the hardware meets its present position (pick-up), no jump
void apply(const Cal &c1, const Cal &c2, bool link, bool on);
const Cal &cal_of(int lever);               // the calibration a lever uses (link: lever 1's)

// live hardware (both modes): last raw value per lever (0..1; a "0 TO 100%" axis -1..1, its lower half below 0) and its age
bool seen(int lever);                       // the axis has moved since load
double raw(int lever);                      // 0 while not seen
bool wide(int lever);                       // the axis runs -1..1: it has been below 0
double raw_age(int lever);
int events();                               // axis events seen since load
bool picking(int lever);                    // waiting for the hardware to meet the lever (pick-up)
// app link: the page is drawn (notify the axes while it is shown); test view (ground only: axes masked, no writes)
void app_seen();
void test_set(bool on);
bool test_on();
int watch_mode();                           // 0 axes not watched, 1 notify only (MSFS still applies them), 2 masked
void axis(int lever, double raw);           // a hardware axis event (core/msfs_sc.cpp hook; lever -1 = both), raw -1..1
// MSFS 2020: a throttle key event (sim event name, its data: 0..16383 for the _SET events) - the hardware hook (keys; THROTTLEn_SET from
// outside is an axis) and the module's own kev() of a throttle event (dh8d_core kev) land here; returns false for a name that is not a throttle event
bool key(const char *ev, double v);
bool rev_latched(int lever);                // MSFS 2020: reverse toggled on by a key (ground only)

// dh8d_efb.cfg lines: thr_on, thr_link, thr1, thr2
int cfg_text(char *b, int n);
bool cfg_line(const char *key, const char *val);

}  // namespace thr
}  // namespace dh8d
