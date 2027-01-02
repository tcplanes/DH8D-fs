#pragma once
#include "../../core/dh8.h"
#include <cmath>

namespace dh8 {
namespace avx {

enum {
  ORD_NAVDB = 39,     // navdb.cpp loader (own system)
  ORD_FMS_LOGIC = 40,
  ORD_TCAS = 92,
  ORD_TAWS = 92,      // (taws.cpp links before tcas.cpp: independent, no shared state)
  ORD_NVU = 94,       // ABSU (INST 96) reads NVU outputs of the same frame
  ORD_RADAR = 97,     // after INST 96 (absu, misc_lamps, water_panel) and ANIM vent 95
  ORD_FMSB = 98,
  ORD_ASEL = 98,
  ORD_FMS1 = 98,
  ORD_RADAR_TEST = 99, // after fms1 (with INST misc_fails 99: independent)
};

inline double lua_mod(double a, double b) { return a - std::floor(a / b) * b; }
inline double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline double b2i(bool b) { return b ? 1.0 : 0.0; }
inline double sgn(double x) { return x >= 0 ? 1.0 : -1.0; }
inline double interpolate(const double (*t)[2], int n, double value) {
  double lastA = 0, lastR = 0;
  for (int i = 0; i < n; i++) {
    if (value == t[i][0]) return t[i][1];
    if (value < t[i][0]) {
      double d = t[i][0] - lastA;
      if (d == 0) return t[i][1];
      return lastR + (value - lastA) / d * (t[i][1] - lastR);
    }
    lastA = t[i][0]; lastR = t[i][1];
  }
  return value - lastA + lastR;
}
inline double line(double x, double x1, double y1, double x2, double y2) {
  return (x2 - x1 != 0) ? (x - x1) * (y2 - y1) / (x2 - x1) + y1 : 0;
}

// sim dataref handle: resolves the name once (no string work per frame beyond the core's cached lookup)
struct SimRef {
  const char *name; int idx;
  double get() const { return ::dh8::sim(name, idx); }
  void set(double v) const { ::dh8::sim_set(name, v, idx); }
};

typedef bool (*TerrainFn)(double lat, double lon, double *elev_m);
void set_terrain_probe(TerrainFn f);
bool terrain_msl(double lat, double lon, double *elev_m);
// local x / z offset (m, x east, z south) from the aircraft -> lat / lon (flat earth around the aircraft)
void local_offset_to_latlon(double lat0, double lon0, double dx, double dz, double *lat, double *lon);

// async read of a package data file (fsIO in the wasm module, stdio in the desk twin). Paths are logical:
//   "nav/Custom Data/<file>", "nav/Resources/default data/<file>" (navpack.js layout, PRIVATE nav data), "xp/<file>"
//   (aircraft files: mag_dec.dat, rsbn.dat). The reader calls done() once, later (any frame), data = nullptr when the
//   file does not exist; data is only valid during the call. No reader set = every file missing.
typedef void (*FileDone)(const char *path, const char *data, unsigned len, void *ud);
typedef void (*FileReadFn)(const char *path, FileDone done, void *ud);
void set_file_reader(FileReadFn f);
void read_file(const char *path, FileDone done, void *ud);
// write a package work file (persistence: FMS save files, CDU look). Logical path "work/<file>". false = not
typedef bool (*FileWriteFn)(const char *path, const char *data, unsigned len);
void set_file_writer(FileWriteFn f);
bool write_file(const char *path, const char *data, unsigned len);
typedef void (*HttpDone)(bool ok, const char *body, unsigned len, const char *err, void *ud);
typedef bool (*HttpFn)(const char *url, const char *post, HttpDone done, void *ud);
void set_http(HttpFn f);
bool http_request(const char *url, const char *post, HttpDone done, void *ud);

// gains = balance * 1000 * min(1, 1 / dist / dist_gain), then both played once
void snd_panned_click(int idL, int idR, double panel_x, double panel_z, double dist_gain);

}  // namespace avx
}  // namespace dh8
