#include "fms_pg.h"
#include "../../dh8d-fs/rec.h"

namespace dh8 {
namespace avx {
namespace fms {
static const int PER = 3;                       // flights on one page, two lines each
static const dh8d::FlightRec *FL[dh8d::FLIGHT_MAX];
static int list() { return dh8d::oooi_list(FL, dh8d::FLIGHT_MAX); }
static int oooi_n() { const int p = (list() + PER - 1) / PER; return p < 1 ? 1 : p; }
static void oooi_build(View &v, int sub) {
  v.title = "OOOI REPORT";
  const int n = list();
  if (dh8d::TLOG.loaded) T(v, 2, 1, dh8d::TLOG.reg, C_W, true);
  PL(v, 11, "RETURN");
  if (!n) { T(v, 5, 1, "NO FLIGHTS", C_C); return; }
  TR(v, 2, F(n == 1 ? "%d FLIGHT" : "%d FLIGHTS", n), C_W, true);
  static const char *const H[4] = {"OUT", "OFF", "ON", "IN"};
  for (int k = 0; k < 4; k++) T(v, 3, 1 + 6 * k, H[k], C_W, true);
  for (int i = 0; i < PER; i++) {
    const int k = (sub - 1) * PER + i, r = 4 + 2 * i;
    if (k < 0 || k >= n) break;
    const dh8d::FlightRec &f = *FL[k];
    T(v, r, 1, F("%02d%s%02d", f.d, f.mo >= 1 && f.mo <= 12 ? MON[f.mo - 1] : "---", f.y % 100), C_C, true);
    TR(v, r, F("%s-%s", f.from, f.to), C_C);
    const double z[4] = {f.out, f.off, f.on, f.in};
    for (int j = 0; j < 4; j++) T(v, r + 1, 1 + 6 * j, hhmm(z[j] < 0 ? NIL : z[j]), C_G);
  }
  if (CTX.log_clr_armed) PRI(v, 11, "CLR LOG"); else PR(v, 11, "CLR LOG");
}
static void oooi_open() { CTX.log_clr_armed = false; }
static void oooi_lsk(char s, int r, int) {
  const bool armed = CTX.log_clr_armed;
  CTX.log_clr_armed = false;                    // any other key drops the question
  if (s == 'L' && r == 5) goto_page("DL");
  else if (s == 'R' && r == 5 && list()) { if (armed) { dh8d::oooi_clear(); UI.sub = 1; } else CTX.log_clr_armed = true; }
}
static const Page P_OOOI = {"OOOI", oooi_n, oooi_build, oooi_lsk, oooi_open, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
void oooi_register() { pages_register(&P_OOOI); }
}  // namespace fms
}  // namespace avx
}  // namespace dh8
