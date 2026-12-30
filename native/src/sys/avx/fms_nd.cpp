#include "fms_pg.h"
#include "../../gfx/screens.h"
#include "avx_screens.h"

namespace dh8 {
namespace avx {
namespace fms {

static int nd_k[MAXI], nd_n = 0, nd_id = 1;
static int nd_count() {
  nd_id = fms_nav_id();
  FmsWith w(nd_id);
  nd_n = 0;
  if (!PWR.on) return 0;
  for (int k = 1; k <= FPL.n; k++) if (IT(k).t == IT_WPT) nd_k[nd_n++] = k;
  return nd_n;
}
static bool nd_entry(int i, double *lat, double *lon, const char **name) {
  if (i < 0 || i >= nd_n) return false;
  FmsWith w(nd_id);
  if (nd_k[i] > FPL.n) return false;
  const Wpt &p = IT(nd_k[i]).w;
  *lat = p.lat; *lon = p.lon; *name = p.id.c();   // the item outlives the draw call (static FMS instances)
  return true;
}
static const ::dh8::scr::NdFms kNd = {nd_count, nd_entry};
// pointer store only (no sim / file call): allowed in a static constructor
static struct NdReg { NdReg() { ::dh8::scr::set_nd_fms(&kNd); } } nd_reg;

}  // namespace fms
}  // namespace avx
}  // namespace dh8

namespace dh8 {
namespace avx {
static FmsScreen gUS;
const FmsScreen &fms_screen() {
  for (int u = 0; u < 2; u++) { gUS.cdu[u] = &fms_cdu_view(u + 1); gUS.cdu_serial[u] = fms_cdu_serial(u + 1); }
  gUS.mfd = &mfd_screen();
  gUS.mfd_src = fms::mfd_src_id();
  gUS.nav_src = fms::fms_nav_id();
  return gUS;
}
}  // namespace avx
}  // namespace dh8
