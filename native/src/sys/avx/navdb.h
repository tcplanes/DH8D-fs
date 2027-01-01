#pragma once
#include <cstdint>
#include <string>

namespace dh8 {
namespace avx {
namespace navdb {

// navaid type bits
enum { T_AIRPORT = 1, T_NDB = 2, T_VOR = 4, T_ILS = 8, T_LOC = 16, T_GS = 32, T_OM = 64, T_MM = 128, T_IM = 256, T_FIX = 512, T_DME = 1024 };
enum Kind { K_FIX, K_NDB, K_VOR, K_DME, K_APT, K_OTHER };   // FMS kinds ("FIX", "NDB", "VOR", "DME", "APT")

struct Rec {
  double lat, lon;
  float elev_m;          // airports / navaids (height, m)
  float hdg;             // earth_nav column 7 (ILS course / VOR slaved variation)
  int32_t freq;          // earth_nav frequency column (10 kHz units for VOR/ILS, kHz for NDB)
  uint16_t type;         // T_* bit
  uint8_t row;           // earth_nav row code (0 = airport / fix)
  uint8_t kind;          // Kind
  char id[8];
  char region[4];
  char apt[8];           // fix / navaid airport column ("ENRT" for fixes stored as "")
  const char *name;      // navaid name / airport ICAO (pool string, never null)
};

void start();
void tick();             // parse budget per frame (called by fms1 / nvu updates, cheap when idle)
bool all_loaded();        // every file done (loaded or missing)
bool idx_ready();        // NAVDB.idx_ready: fixes + navaids indexed
bool awy_ready();
bool hold_ready();
bool xplm_ready();       // airports + navaids loaded (lookup API usable)
const char *cycle();     // NAVDB.cycle ("----" when unknown)
const char *eff();       // NAVDB.eff "26/NOV/2026 - 23/DEC/2026"
bool set_range(const char *s);   // "NOV26DEC23/26" from the simulator: sets cycle() and eff()

int count();
const Rec *rec(int ref);
const char *navaid_name(int ref);
// (nameFragment, idFragment, lat, lon, freq, typeMask): pointers may be null (= nil)
int find(const char *name, const char *id, const double *lat, const double *lon, const int *freq, int typemask);
int first_of_type(int type);
int last_of_type(int type);
// radio stations that came after the load are outside the ranges above
int late_count();
int late_ref(int i);
int late_version();      // changes with every later addition

// ---- FMS NAVDB ident index: records of ident `id` (fixes first, then NDB / VOR / DME, file order) ----
int lookup(const char *id, const Rec **out, int max);

// ---- holdings (earth_hold.dat) ----
struct Hold { char id[8], region[4], apt[8]; double inbd, leg_min, leg_nm; char turn; double mina, maxa, spd; };
const Hold *published_hold(const char *id, const char *region /* null = any */);

// ---- airways (earth_awy.dat) ----
struct AwySeg { char a[8], ra[4], b[8], rb[4]; char dir; };
// segments of airway `name` in file order; returns count (<= max)
int airway_segments(const char *name, const AwySeg **out, int max);
bool airway_exists(const char *name);
// airway names at fix `id`, sorted; returns count
int airways_at(const char *id, const char **out, int max);
int n_airways();
int n_idents();

// ---- CIFP (CIFP/<ICAO>.dat, parsed on demand, async) ----
enum { CIFP_SID, CIFP_STAR, CIFP_APPCH };
struct CifpLeg {
  int seq; char rtype[4]; char fix[8], region[4], sect[4]; char desc[8]; char turn[4]; char pt[4]; char nav[8], nav_region[4];
  double arc_r, theta, rho, crs;      // NaN = nil
  double dist, time;                  // dist NaN when the leg is timed (time set), time NaN otherwise
  char altd[4]; double alt1, alt2;    // NaN = nil
  double spd; char center[8], center_region[4];
  double vpa;                         // published vertical path angle (deg, positive descending), NaN = none
};
struct CifpTrans { char name[12]; int n; const CifpLeg *const *legs; };
struct CifpProc { char name[12]; int n_trans; const CifpTrans *trans; };   // trans in torder
struct CifpRwy { char id[8]; double lat, lon, elev; double hdg, len; bool hdg_done; };
struct Cifp {
  int n_proc[3]; const CifpProc *proc[3];   // in P.order[kind]
  int n_rwy; CifpRwy *rwy;                  // sorted by id
};
enum CifpState { CIFP_PENDING, CIFP_MISSING, CIFP_READY };
const Cifp *cifp(const char *icao, CifpState *state = nullptr);
const CifpProc *cifp_proc(const Cifp *P, int kind, const char *name);
const CifpTrans *cifp_trans(const CifpProc *p, const char *name);
void cifp_drop_all();
void reload();
CifpRwy *cifp_rwy(const Cifp *P, const char *id);

// ---- on-demand data from the simulator (SimConnect facilities). No provider = the
// files above only (desk / wasm builds). With a provider, airways and holds are not in a file: they are asked for when
// the FMS needs them and arrive a moment later (main thread); awy_ready() is false while an airway is being fetched.
struct Provider {
  void (*fix_routes)(const char *id, const char *region, bool typed);          // place, airways + holds of one fix; typed = the pilot is waiting for it
  void (*airway_walk)(const char *name, const char *id, const char *region);   // the whole airway, starting at this fix
  bool area_only;                                                              // the lists hold only the area around the aircraft (airports: the world)
};
void set_provider(const Provider *p);
bool area_only();
void want_fix(const char *id, const char *region /* "" = any */, bool typed = false);   // once per fix; again later when there was no answer
bool has_place(const char *id, const char *region);                            // a fix or station with this ident (and region) is in the data base
bool has_station(const char *id, const char *region);                          // ... a station with its frequency
bool fix_searching(const char *id, const char *region = "");                   // the simulator is still being asked for it
void fix_search_done(const char *id, const char *region, bool answered);       // provider: search over (found, or not in the simulator)
void airway_failed(const char *name, const char *id, const char *region);      // provider: nothing received, may be asked for again
// places from the simulator, added to the data base (each ident once per place)
void add_proc_fix(const char *id, const char *region, double lat, double lon);
void add_sim_navaid(const char *id, const char *region, char type /* W V N I D */, double lat, double lon, double freq /* MHz, NDB kHz */, const char *name);
// answer of the search in the whole world (page script DH8D-fs/BRIDGE/bridge.js), one record per line:
//   R|<question>                                 the question begins with the ident
//   <T>|<RG>|<lat>|<lon>|<freq>|<name>           T: W fix, V VOR, N NDB, I ILS / LOC, D DME, A airport; no lat / lon = place not known
struct SimHit { char type; char region[4]; bool has_pos; double lat, lon; };
int apply_search_reply(const char *txt, SimHit *hits, int max, int *nhits);    // returns the records with a place
void add_area(std::string &nav, std::string &fix);                             // lines of the navaid and fix lists read again on the way (taken over)
bool area_busy();
void want_airway(const char *name, const char *id, const char *region);        // once per airway + start fix
void add_awy_seg(const AwySeg &s, const char *name);                           // provider results (deduplicated)
void add_hold(const Hold &h);
void awy_busy(int delta);                                                      // fetches in flight
int awy_version();                                                             // bumped by every new segment

// ---- aircraft files ----
bool magvar(double lat, double lon, double *var);   // false when mag_dec.dat missing
bool add_mag_rows(const char *txt);                 // "M|<row>|v,v,...;..." from the simulator: every 2 degrees, tenths, east +; true = the grid has just become complete
bool mag_grid_ready();
struct Rsbn { int chan; char name[40]; char id[4]; double freq, lat, lon, elev; };
int rsbn_count();
const Rsbn *rsbn(int i);

}  // namespace navdb
}  // namespace avx
}  // namespace dh8
