// dh8d-fs displays: shared palette, text helpers, per-frame sensor snapshot and display-unit state. Every screen draws in its own
// unit box (PFD / MFD / ED 760 x 960, ESID 480 x 480, ...), y up, origin bottom left; dh8d_screens.cpp places the boxes on the
// DH8D_PANEL atlas. Colours follow the real EFIS: "white" legends are the pale green-white of the tubes, units / selected values
// cyan, FMS + bugs magenta, cautions amber, warnings red.
#pragma once
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include "../../gfx/screens.h"
#include "../dh8d.h"
#include "../afcs.h"
#include "../nav.h"

namespace dh8 { namespace scr { const NdFms *nd_fms(); } }

namespace dh8d {
namespace gfx {
using dh8::g::Col;

extern int F;

static const Col WHT = {0.945f, 0.996f, 0.988f, 1},   // neutral
                 GRN = {0.10f, 0.90f, 0.10f, 1}, CYN = {0.20f, 0.86f, 1.00f, 1},   // GRN: pure green
                 MAG = {1.00f, 0.40f, 1.00f, 1}, AMB = {1.00f, 0.70f, 0.05f, 1}, YEL = {1.00f, 0.92f, 0.10f, 1},
                 RED = {1.00f, 0.15f, 0.10f, 1}, GRY = {0.50f, 0.53f, 0.50f, 1}, BLK = {0, 0, 0, 1},
                 BG = {0.020f, 0.024f, 0.022f, 1},              // display black
                 SKY = {0.07f, 0.776f, 0.94f, 1}, GND = {0.64f, 0.48f, 0.12f, 1},
                 SKY_E = {0.0f, 0.83f, 0.99f, 1}, GND_E = {0.60f, 0.39f, 0.19f, 1},
                 GRID = {0.54f, 0.54f, 0.54f, 1},
                 TAPE = {0.42f, 0.46f, 0.47f, 1}, TAPE_D = {0.42f, 0.46f, 0.47f, 1},
                 ARC_G = {0.30f, 1.00f, 0.30f, 1}, ARC_Y = {0.96f, 0.92f, 0.12f, 1}, ORG = {1.00f, 0.32f, 0.10f, 1},
                 UBL = {0.16f, 0.70f, 1.00f, 1},   // unit / column legends and navigation data symbols: bluer than the selected values
                 PURE_W = {0.96f, 1.00f, 0.99f, 1};

static const float PI_F = 3.14159265f;
inline float rad(float d) { return d * PI_F / 180.f; }
inline double wrap360(double a) { a = std::fmod(a, 360); return a < 0 ? a + 360 : a; }
inline double wrap180(double a) { a = wrap360(a); return a > 180 ? a - 360 : a; }
inline float fclamp(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
inline double np_readout(double rpm) { return rpm < 15 ? 0 : std::round(rpm / 10) * 10; }
inline double ff_readout(double flow) { return std::round(flow / 10) * 10; }

static const float TX_SQ = 1.00f;
void T(float x, float y, const char *s, float sz, Col c, int al = dh8::g::LEFT);
void TF(float x, float y, float sz, Col c, int al, const char *fmt, ...) __attribute__((format(printf, 6, 7)));
void no_neg_zero(char *s, bool plus);
inline void box(float x, float y, float w, float h, Col c, float lw = 2) { dh8::g::frame(x, y, w, h, c, lw); }
float tw(const char *s, float sz);
// legend in a box (inverted when inv): page titles "FUEL", "ELECTRICAL", "PFCS"
void title_box(float cx, float y, const char *s, float sz, Col c, bool inv = false);
// "unit" (cyan, small) right after value text drawn at x right-aligned
void black_box(float x, float y, float w, float h, Col edge, float lw = 2);
bool blink(double period = 1.0, double duty = 0.5);
// test builds: symbols without a text go into the text record of the page too (dh8d_disp_texts)
#ifdef DH8D_EFB_SMOKE
void mark(const char *name, float x, float y, Col c);
void text_rec(float x, float y, const char *s, float sz, Col c, int al);
#else
inline void mark(const char *, float, float, Col) {}
inline void text_rec(float, float, const char *, float, Col, int) {}
#endif

// ---- per-frame sensor snapshot (read once per draw in dh8d_screens.cpp) -----------------------------------------------
struct NavRx { bool nav, loc, gs, dme, ils; double cdi, gsi, dme_nm, radial, obs, freq; int tofrom; char ident[8]; };
struct AdfRx { bool valid; double rel; double freq; };
struct FD {
  double iasn[3];
  double ias, tas, gs, mach, vs, pitch, bank, hdg, trk, ra, alt[3], baro_mb[3], slip, accel /* airspeed trend, kt / s */, fdp, fdb, wdir, wvel, magvar,
      lat, lon, flaps_deg, flap_handle, gear[3], spl[2], ail[2], elev, rud, weight_kg, sat, tat, aoa, gear_handle;
  bool stall, ovs, on_ground, fd_on, trend_on /* airspeed trend arrow in view */;
  NavRx nav[2]; AdfRx adf[2];
  int marker;           // 0 none, 1 outer, 2 middle, 3 inner
  double zulu_s, local_s;
  int zday, zmon, zyear;   // UTC date (clock lower row)
  bool door[6]; double door_v[6];
  double brake_psi, brake_c;
  double hdg_err;       // heading error of the AHRS shown now (SideAhrs), deg
};
extern FD D;
// the standby instrument has its own sensors
struct SideAhrs { double p, b, h; explicit SideAhrs(int u); ~SideAhrs() { D.pitch = p; D.bank = b; D.hdg = h; D.hdg_err = 0; } };

// ---- display units --------------------------------------------------------------------------------------------------
enum Unit { U_PFD1, U_PFD2, U_MFD1, U_MFD2, U_ED, U_ESID, U_ARCDU1, U_ARCDU2, U_CLK1, U_CLK2, U_COUNT };
struct UnitState { bool pwr = false; double on_t = -1; };   // on_t = run time of the last power-up
extern UnitState U[U_COUNT];
// boot: 0 = black (power-up), 1 = self test, 2 = running
int boot_phase(Unit u);
void draw_selftest(Unit u, float w, float h);

int adc_of(int s);
int att_of(int s);
bool adc_one();
bool att_one();

// shared screen pieces
void hsi_rose(float cx, float cy, float R, double hdg, bool arc, float arc_half_deg, Col tick);
struct BrgSrc { int sel; bool label, valid, parked, adf; double rel; };
BrgSrc brg_src(int s, int p);
int hsi_bearing_ptrs(int s, float cx, float cy, float R, bool hdg_ok);   // PFD HSI, R = rose radius; returns pointers drawn
int nd_bearing_ptrs(int s, float cx, float cy, float R, float half, bool hdg_ok = true);     // MFD ARC heads; returns pointers with a bearing
int mfd_shown(int s);                                                    // what the MFD shows: 0 PFD, 1 NAV, 2 ENG, 3 SYS
int pfd_msg_bits(int s);
void brg_legends(int unit, int s, float yc, float xl, float xr, float sz);   // designators, unit 0 PFD / 1 MFD
extern int pfd_ptr_bits[2];
const char *nav_src_name(int s, Col &c);   // PFD (NS)
bool ils_freq(double hz);                    // localizer channel (dh8d_misc.cpp)
double vmo_kias(double alt);                 // VMO at a pressure altitude (dh8d_pfd.cpp)
bool nav_src_ils(const NavSrc &n);
const char *nd_src_name(int s, Col &c);    // ND (NDS: on-side FMS, or the on-side VOR/ILS with the FORMAT ILS latch)   // "VOR1" / "ILS2" / "FMS1" ..., colour of the designator
int nav_src_col(const NavSrc &n);
Col nav_col(const NavSrc &n);
int nav_lbl_col(int unit, int s, const NavSrc &n);
void navsrc_probe(int unit, int s, int src, double crs, double dev, bool cdi);
bool nav_no_data(const NavSrc &n);
int vbug(int i);
int bleed_legend(int i);                    // ED / MFD ENG page BLEED legend of engine i: 0 off, 1 white (FLOW MIN), 2 yellow (NORM / MAX)
int bug_sel(int s);                         // bug being set on the side-s index panel
double dh_ft(int s);                        // decision height (RA) 0 = not set
double mda_ft(int s);                       // MDA (baro) 0 = not set

// screens
void pfd(int s);
void mfd(int s);
void ed(bool on_mfd);
extern double nd_shown_at[2];   // time the NAV page came back after another MFD page (-9 = not yet)
void eng_page();
void esid();
void arcdu(int u);          // dh8d_arcdu.cpp
float arcdu_brt(int u);     // screen brightness 0.1 .. 1 (DIM / RTN key)
void clock(int s);
void scom_disp();   // standby COM display (SCOM atlas rect)
void readouts();
void brake_gauge();
void sys_bottom(int s, bool combined, bool nav = false);

struct DispLogic {
  double esid_baro = 1013.25; bool esid_std = false; double isi_end = 0, isi_brt = 10;   // standby instrument: end of its alignment, brightness step 1 .. 10
  double et_t0[2] = {-1, -1}, chr_t0[2] = {-1, -1}, chr_hold[2] = {0, 0}; int chr_state[2] = {0, 0};
  double et_acc[2] = {0, 0}, et_press[2] = {-1, -1};   // clock ET: time counted before the last stop, RST hold timer
  int clk_row[2] = {0, 0}, clk_dim[2] = {0, 0}, clk_mode[2] = {0, 0};   // lower row 0 CHR / 1 ET, brightness step, upper row 0 INT (UTC) / 1 LT / 2 DT (date)
  // clock setting: field being set (CLK_*), start of the MODE press, own time against the simulator: UTC with its date / local time of day, s
  int clk_set[2] = {0, 0}; double clk_mt[2] = {-1, -1}, clk_off[2] = {0, 0}, clk_loff[2] = {0, 0};
  // satellite time: shown now, left by the crew for the clock's own time, received since the clock has power; time of its power-up
  bool clk_gps[2] = {false, false}, clk_int[2] = {false, false}, clk_seen[2] = {false, false}; double clk_up[2] = {-1, -1};
  int all_page[2] = {0, 0}; double all_t[2] = {0, 0};
  int sys_page[2] = {0, 0};          // effective page shown (ELEC 0, ENG 1, FUEL 2, DOORS 3)
  double fuel_temp[2] = {15, 15};    // fallback tank temperature (until the fuel system publishes one)
  double tcas_msg_t = 0;
};
extern DispLogic L;
// digital clocks: fields in the order of setting; time and date a clock shows (lt = local time)
enum { CLK_RUN, CLK_MIN, CLK_HOUR, CLK_YEAR, CLK_MONTH, CLK_DAY, CLK_LMIN, CLK_LHOUR, CLK_END };
struct ClkTime { int y, mo, d, h, mi, s; };
ClkTime clk_time(int s, bool lt);

}  // namespace gfx
}  // namespace dh8d
