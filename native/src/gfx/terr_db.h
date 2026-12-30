// dh8d-fs own terrain database (EGPWS terrain display + weather radar ground returns). MSFS has no terrain query for
// points away from the aircraft, so both read an own grid built from NOAA ETOPO1 (public domain) by build_tdb.js:
#pragma once

namespace dh8 {
namespace terr {

enum { T_PENDING = 0, T_OK = 1, T_NODATA = 2 };
int lookup(double lat, double lon, double *elev_m, bool *water = nullptr, double *relief_m = nullptr);
bool index_state(int *st);
void forget();               // drop every block (tests)

}  // namespace terr
}  // namespace dh8
