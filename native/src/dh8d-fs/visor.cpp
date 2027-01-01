#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "dh8d.h"
#include "keep.h"
#include "sound_mech.gen.h"
#include "../core/core_int.h"
#include "../sys/misc/work_file.h"

namespace dh8d {
namespace mech { void click_at(int zone, int kind); }
namespace visor {

static const int NV = 6, N = 8;       // visors, all
static const char *const kName[N] = {"DH8D_VISOR_L_POS", "DH8D_VISOR_L_DN", "DH8D_VISOR_L_TILT", "DH8D_VISOR_R_POS", "DH8D_VISOR_R_DN", "DH8D_VISOR_R_TILT", "DH8D_BLIND_L", "DH8D_BLIND_R"};
static const double kMax[N] = {100, 1, 4, 100, 1, 4, 100, 100};
static const char *kCfg = "dh8d_visor.cfg";
static int id[N];
static double cur[N], filed[N], heard[2];
static double changed_t = 0;

static double ok(int i, double v) { return v == v ? clamp(i % 3 && i < NV ? std::floor(v + 0.5) : v, 0, kMax[i]) : 0; }

static void init() {
  for (int i = 0; i < N; i++) { id[i] = lv(kName[i]); cur[i] = 0; }
  if (FILE *f = dh8::misc::open_work_file(kCfg, "rb")) {
    char l[96];
    while (std::fgets(l, sizeof l, f)) {
      char *e = std::strchr(l, '=');
      if (!e) continue;
      *e++ = 0;
      for (int i = 0; i < N; i++) if (!std::strcmp(l, kName[i])) cur[i] = ok(i, std::strtod(e, nullptr));
    }
    std::fclose(f);
  }
  for (int i = 0; i < N; i++) { filed[i] = cur[i]; lvs(id[i], cur[i]); }
  heard[0] = cur[0]; heard[1] = cur[3];
}

static void update() {
  const double t = now();
  for (int i = 0; i < N; i++) {
    const double v = ok(i, lvg(id[i]));
    if (v == cur[i]) continue;
    if (i >= NV) {                                                 // knurled roller: short click at a small step, longer one for the full way
      mech::click_at(i == NV ? mech::Z_L : mech::Z_R, std::fabs(v - cur[i]) > 25 ? mech::K_GUARD_OPEN : mech::K_CARD);
      cur[i] = v; changed_t = t;
      continue;
    }
    const int s = i / 3, zone = s ? mech::Z_R : mech::Z_L;
    if (i % 3 == 1) mech::click_at(zone, v > cur[i] ? mech::K_GUARD_OPEN : mech::K_GUARD_CLOSE);
    else if (i % 3 == 2) mech::click_at(zone, mech::K_CARD);
    else if (std::fabs(v - heard[s]) >= 5) { heard[s] = v; mech::click_at(zone, mech::K_CARD); }   // about every 5 cm of the rail
    cur[i] = v;
    changed_t = t;
  }
  if (changed_t > t) changed_t = t;
  if (t - changed_t < 3 || !std::memcmp(filed, cur, sizeof cur)) return;
  std::memcpy(filed, cur, sizeof cur);
  if (FILE *f = dh8::misc::open_work_file(kCfg, "wb")) {
    for (int i = 0; i < N; i++) std::fprintf(f, "%s=%.1f\n", kName[i], cur[i]);
    std::fclose(f);
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(visor) { for (int i = 0; i < N; i++) k.lvar(kName[i], id[i]); KEEP(cur); }
// ---- end of state slots

}  // namespace visor
}  // namespace dh8d

DH8D_SYSTEM(visor, ::dh8d::O_LIGHTS + 1, ::dh8d::visor::init, ::dh8d::visor::update)
