#pragma once

namespace dh8d {
namespace clv {

// Condition levers on a hardware propeller / condition lever axis. The lever only has its five detents, so an axis gives a detent, never a value between
// two of them: a jittering axis moves nothing.
enum Pt { C_OFF = 0, C_SF, C_MIN, C_900, C_MAX, C_N };   // FUEL OFF, START & FEATHER, MIN 850, 900, MAX 1020 = L:DH8D_CLn 0..4
struct Cal {
  double pt[C_N];   // raw axis position of each detent, -1..1 (increasing, or decreasing = inverted axis)
  bool fuel;        // FUEL OFF is on the axis; off: the lowest axis position is START & FEATHER
};
extern const Cal kDefault;                  // 0 / 25 / 50 / 75 / 100 %
constexpr double GAP_MIN = 0.04;            // smallest distance between two detents (raw)

int detent(const Cal &c, double raw, int cur);   // cur = detent held now (-1 none): it is left only well past the middle to the next one
void range(const Cal &c, int k, double *lo, double *hi);   // raw band of detent k, lo < hi
bool valid(const Cal &c, const char **why);

struct State { bool on, link; Cal cal[2]; };
State &st();
void defaults();                            // axes on, both levers kDefault, linked
void apply(const Cal &c1, const Cal &c2, bool link, bool on);
const Cal &cal_of(int lever);

bool seen(int lever);                       // the axis has moved since load
double raw(int lever);                      // last raw value (0..1; a "0 TO 100%" axis -1..1), 0 while not seen
bool wide(int lever);                       // the axis runs -1..1: it has been below 0
bool picking(int lever);                    // the hardware has to meet the lever first
void axis(int lever, double raw);           // hardware axis event (lever -1 = both), raw -1..1
enum Key { K_UP, K_DN, K_HI, K_LO };
void key(int lever, int k);                 // one detent up / down, MAX 1020, MIN 850

// dh8d_efb.cfg lines: cond_on, cond_link, cond1, cond2
int cfg_text(char *b, int n);
bool cfg_line(const char *key, const char *val);

}  // namespace clv
}  // namespace dh8d
