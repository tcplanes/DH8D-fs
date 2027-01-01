#include "dh8d.h"
#include "keep.h"
#include "nav.h"
#include "../sys/avx/fms_pg.h"
#include <cstdio>

namespace dh8d {

NdPlanRef NDPR[2];

static void update() {
  using namespace dh8::avx::fms;
  static int rows[MAXI + 1];
  for (int s = 0; s < 2; s++) {
    NdPlanRef &r = NDPR[s];
    r = NdPlanRef{};
    FmsWith w(s + 1);
    if (!PWR.on || !(UI.page == "FPL") || FPL.n <= 0) continue;
    const int nr = fpl_rows(rows, MAXI + 1);
    const int base = (UI.sub < 1 ? 0 : UI.sub - 1) * 5;
    auto fixed = [](int k) {
      if (k < 1 || k > FPL.n) return false;
      const Item &it = IT(k);
      return it.t == IT_WPT && !is_floating(&it) && has(it.w.lat) && has(it.w.lon) && !(it.w.lat == 0 && it.w.lon == 0);
    };
    int k = 0, how = 0;
    const char *c = UI.cur.c();
    if ((c[0] == 'L' || c[0] == 'R') && c[1] >= '1' && c[1] <= '5' && !c[2]) {
      const int i = base + (c[1] - '0');
      if (i <= nr && fixed(rows[i - 1])) { k = rows[i - 1]; how = 2; }
    }
    for (int i = base + 1; !k && i <= base + 5 && i <= nr; i++) if (fixed(rows[i - 1])) { k = rows[i - 1]; how = 1; }
    if (!k && base < nr) for (int j = rows[base] - 1; j >= 1 && !k; j--) if (fixed(j)) { k = j; how = 1; }
    if (!k) continue;
    const Item &it = IT(k);
    r.k = k; r.how = how; r.lat = it.w.lat; r.lon = it.w.lon;
    std::snprintf(r.id, sizeof r.id, "%s", it.w.id.c());
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(ndplan) { k.block("ref", NDPR, sizeof NDPR); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(ndplan, ::dh8d::O_AFCS + 2, nullptr, ::dh8d::update)
