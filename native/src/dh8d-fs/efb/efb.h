#pragma once
#include <cstdint>
#include <cstdio>
#include "../dh8d.h"
#include "../../gfx/gfx.h"

struct NVGcontext;

namespace dh8d {
namespace efb {

// ---- gauge glue ------------------------------------------------------------------------------------------------------
void gauge_draw(NVGcontext *vg, int w, int h);           // gauge 1 draw (pixel size w x h of the VCockpit02 texture)
void gauge_mouse(float x, float y, unsigned flags);      // gauge 1 mouse (pop-out window / 2024 gauge mouse handler)

constexpr float FW = 1536, FH = 1024;                    
inline float SW = FW, SH = FH;                           // screen in px as the pilot sees it: 1536 x 1024 lying, 1024 x 1536 upright
inline bool upright() { return SH > SW; }
void screen_turn(bool up);                               
void screen_xy(float tx, float ty, float &x, float &y);  // point of the texture -> point of the screen
void shell_turned();
void app_page(float h);                                   // height of the page below y 64
float app_bottom();                                      // lower end of the page that is being drawn: 1024, more on the upright screen
enum { O_EFB = 686 };                                    // system order (after bridge 680, before the CWP 690)

enum Page { P_HOME, P_SB, P_OFP, P_LOAD, P_PERF, P_GROUND, P_STATES, P_FAIL, P_SET, P_SYS, P_CALC, P_KNEE, P_CHARTS,
            P_THR, P_CLIST, P_COUNT };
// Task-bar app slots: one per 62 px button that fits between Task View and the tray. 0 = empty.
enum { TASK_SLOT_N = 13 };
// Settings navigation pages (efb_settings.cpp SET_NAV, 1-based): opened directly by the Throttle calibration app
enum { SET_TAB_SOUND = 3, SET_TAB_UNITS = 5, SET_TAB_CONTROLS = 6, SET_TAB_ABOUT = 9 };
extern int PAGE;                                         // page of the focused window, P_HOME = the desktop
void go(int page);                                       // open / restore / focus that app's window (P_OFP / P_STATES: their tab)
void app_tab(int page, int tab);                         // select tab 1.. of a tabbed app (SimBrief, Ground Services, Settings)
int app_tab_get(int page);
const char *page_title(int p);
#define DH8D_OS_NAME "Q System 4.00"                       // tablet OS name (own brand, no third-party name / logo)

// ---- shell (efb_shell.cpp): desktop, taskbar, Start menu, windows, Task View, toasts --------------------------------------
void shell_input();                                      // after the input of this frame is known: resolve its layers
void shell_draw();                                       // the whole screen except the keyboard overlay
int shell_layer_at(float x, float y);                    // top-most input layer at a screen point
void win_open(int page);
void win_close(int page);
void win_min(int page);
void win_max(int page, bool on);
int win_state(int page);                                 // 0 closed, 1 open, 2 minimised
bool win_maxed(int page);
void draw_app(int page);                                 // page content in its 1536 x 960 design frame (y 64 .. 1024)
const char *app_disabled(int page);
// vector glyphs of the shell (white line art in an s x s box), also used by the Settings app
enum Gl { G_SB, G_OFP, G_LOAD, G_PERF, G_GROUND, G_STATE, G_FAIL, G_SET, G_SYS, G_CALC, G_KNEE, G_CHARTS, G_TABLET,
          G_SEARCH, G_TASK, G_SUN, G_BATT, G_BELL, G_CLOSE, G_MAX, G_RESTORE, G_MIN, G_POWER, G_USER, G_MOON, G_RESTART,
          G_CHEV_R, G_CHECK, G_INFO, G_WARN, G_SHORTCUT, G_PLUG,
          G_THR, G_IMAGE, G_VOLUME, G_MUTE, G_SEND, G_ROTATE, G_PLANE, G_TUG, G_CHEV_D, G_CHEV_U, G_MINUS, G_PLUS, G_TURN_UP, G_TURN_DN,
          G_CLIST };
#ifdef DH8D_EFB_SMOKE
void shell_dump();
void smoke_reply(bool ok, const char *body, unsigned len, int http);   // a SimBrief answer (efb_simbrief.cpp)
#endif

// ---- settings (work file dh8d_efb.cfg) ---------------------------------------------------------------------------------
#if defined(DH8_MSFS2020) || defined(DH8D_EFB_SMOKE)
constexpr int COVERS_LOAD = 0;
#else
constexpr int COVERS_LOAD = 1;           // MSFS 2024: the pilot walks round the aircraft
#endif
struct Settings {
  char sb_id[40];
  int units_lb;            // 0 kg, 1 lb (display only; everything is kept in kg)
  int def_state;           // state applied when the aircraft loads (on the ground, stopped; not on a runway start): -1 none (the simulator
                           // decides), 0 cold & dark, 1 turnaround (APU), 2 ready for taxi (cfg key load_state; the old key
                           // def_state: 0 meant "nothing" and reads as -1)
  int dark;                // 1 dark theme
  double bright;
  int pax_kg;              // standard passenger mass incl. carry-on (kg)
  int bag_kg;              // checked bag per passenger (kg)
  int rnd_fail;            // random failure window: 0 off, 1 30 min, 2 2 h
  int wt_var;              // certified weight variant: 0 basic, 1 intermediate, 2 high (flight model default), 3 enhanced high, 4 low (the numbers are saved: new ones at the end)
  int baro_in;             // PFD baro setting unit: 0 hPa, 1 inches of mercury (published as L:DH8D_BARO_IN1 / 2)
  int yoke_hide[2];
  int bright_auto;
  int wallpaper;           // 1 dusk, 2 night, 3 day, 4 solid colour, 5 blueprint (default)
  int accent;
  double vol_all, vol_eng, vol_env;
  int sync_baro;           // altimeter sync: 0 off, 1 from the captain, 2 from the first officer (PFD baro knobs)
  int sync_mins;
  int sync_lights;         // cockpit light sync: 0 off, 1 from the captain, 2 from the F/O (side panel + map light knobs)
  int rnd_excl;            // bit per failure group: never picked by the random failure
  int rnd_multi;           // 1: several random failures (each one arms the next within the window)
  int fail_instr;          // 1: instructor view (the armed random failure and its time are shown)
  int fail_escal;
  int fd_single;
                           // published as L:DH8D_FD_SINGLE_CUE (efb_core.cpp), read by gfx/dh8d_pfd.cpp
  int steep;
                           // knob), 1 installed (FLAP 35 APPROACH switchlight STD / STEEP); L:DH8D_OPT_STEEP -> cockpit model + gpws.cpp
  int fms_apu;             // APU line on the FMS page FUEL 5/5: 0 engines only (default), 1 with the APU -> sys/avx/fms_pages2b.cpp
  int mtop;                // MTOP key on the engine control panel: 0 not fitted (default: blank plate), 1 fitted; L:DH8D_OPT_MTOP -> cockpit model + fadec.cpp
  int plate;               // registration placard on the guidance panel: 0 by registration (default), 1 label strip, 2 engraved plate
                           // (gfx/dh8d_regplate.cpp publishes L:DH8D_OPT_PLATE 1 / 2 -> cockpit model)
  int spd_hide = 1;        // AIRSPEED LIMITATIONS placards on the hood: 0 shown, 1 hidden (default); L:DH8D_OPT_SPDPLAC 1 / 0 -> cockpit model
  int card_hide;           // speed booklet in the holder under the standby instrument: 0 shown (default), 1 taken out; L:DH8D_OPT_SPDCARD 1 / 0 -> cockpit model, dh8d_card.cpp
  int clip_hide = 0;       // clipboards on the control wheels: 0 shown (default), 1 taken off; L:DH8D_OPT_YOKECLIP 1 / 0 -> cockpit model
  int tab_hide = 0;        // tablet and arm of its mount: 0 shown (default), 1 hidden, the base on the window stays; L:DH8D_EFB_HIDE, clicked on the base
  int tab_up = 0;          // tablet: 0 lying (default), 1 upright; L:DH8D_EFB_TURN moves the tablet, turned with the button beside the sound icon
  int hub_blk = 0;         // covers on the hubs of the control wheels: 0 silver (default), 1 black; L:DH8D_OPT_YOKEHUB -> cockpit model
  int cab_enable = 1;      // passenger cabin: 1 on (default), 0 never drawn, its lamps and bins off; L:DH8D_CAB_ENABLE (cabin.cpp, dark plane behind the flight deck door)
  int cab_cover = 0;       // head rest covers: 0 match the livery (default), 1 none, 2..9 fixed covers, 10 cab_pack; L:DH8D_CAB_COVER (covers.cpp)
  char cab_pack[96] = ""; // cover of an installed set: "set name|cover name"
  int cab_warm = 0;        // light of the passenger cabin: 0 white, 1 warm orange; L:DH8D_CAB_NIGHT
  char cab_accent[160] = "";   // accent light: colour of each livery (cab_audio.cpp)
  double cab_acc_lvl = 0.7;
  int cab_mus_auto = 1;    // boarding music by itself
  int cab_mus = 1;         // 0 all in turn, 1.. one piece; default: the first
  double cab_mus_vol = 0.5;
  int cab_always = 0;      // passenger cabin drawn also with the flight deck door closed; L:DH8D_CAB_ALWAYS (cabin.cpp)
  int ext_hal = 0;         // landing and taxi lamps: 0 LED (default), 1 halogen; L:DH8D_OPT_LDG_HAL and L:DH8D_OPT_TAXI_HAL (lampfx.cpp)
  int covers = COVERS_LOAD;    // covers of a parked aircraft fitted when it loads cold and dark (walkaround.cpp)
  int pos_sec = 0;         // position lights: 0 primary (default), 1 secondary lamps; L:DH8D_OPT_POS_SEC (lights.cpp)
  int gnd_stby = 0;        
  int nws_yaw = 0;         // axis that turns the nose wheel: 0 tiller axis (default; pedals 8 deg), 1 yaw axis (70 deg); L:DH8D_OPT_NWS_YAW (airframe.cpp, fcs.cpp)
  int yoke_wear = 1;
  int charts_night = 0;    // Charts view: 0 Day (default), 1 Night. Saved as charts_night.
  int sb_hide = 0;         // Accounts: 1 masks the SimBrief ID on the tablet. Saved as sb_hide.
  int fp_src = 1;          // Flight Planner: 0 Sim, 1 SimBrief (default). Saved as fp_src.
  int task_slot[TASK_SLOT_N] = {P_SET, P_THR, P_FAIL, P_SYS, P_CALC, P_GROUND, P_SB, P_LOAD, P_PERF, P_KNEE, P_CLIST, P_CHARTS, 0};
                           // task-bar slots left to right; 0 empty. Saved as task1 .. task13.
  char chk_prov[200] = ""; // checklist provider of each livery: "livery=provider;..." Saved as chk_prov.
};
extern Settings SET;
void save_settings();
int settings_text(char *b, int n);                       // the dh8d_efb.cfg text (key=value lines)
int settings_line(char *l);                              // one "key=value" line of dh8d_efb.cfg (modified in place): 0 unknown,
                                                         // 1 a setting, 2 sb_id
void settings_boot(const char *t, int n);                // the file text (nullptr: none) -> SET + sb_publish + load log lines
void settings_defaults();                                // SET = the built-in defaults (smoke: a first start)
void sb_publish();                                       // the SimBrief ID to the FMS (avx::fms::sb_set_efb_id)
void yokes_restart();                                    // apply the saved yoke choice again (start of a flight; smoke)
double bright_eff();                                      // screen brightness in use (the slider or the light sensor)
void wallpaper_draw(int k);                               // wallpaper k (1..5) in the 1536 x 1024 frame through the current view
const char *wallpaper_name(int k);

// ---- shared helpers ----------------------------------------------------------------------------------------------------
enum ToastKind { T_INFO, T_OK, T_WARN };
void toast(ToastKind k, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
const char *wtx(const char *s);
bool toast_recall();                                     // show the last message again (taskbar bell); false = none yet
const char *wfmt(double kg);                              // weight in the display unit ("12 345 kg"), rotating buffers
double wdisp(double kg);                                  // kg -> display unit
const char *wunit();
int lvid(const char *name);                               // cached L:var id (string looked up once per call site)
double lget(const char *name);
void lset(const char *name, double v);
bool stopped_on_ground();
double utc_sec();

// ---- SimBrief (efb_simbrief.cpp) ---------------------------------------------------------------------------------------
struct Ofp {
  char orig[8], dest[8], altn[8], orig_rwy[8], dest_rwy[8], flt[16], callsign[16], ac[40];
  char route[1024], metar_o[256], metar_d[256];
  double dist_nm, crz_ft, ete_s, ci;
  double pax, bags, cargo, payload, zfw, tow, ldw;                         // kg (NAN = not in the OFP)
  double f_taxi, f_trip, f_cont, f_altn, f_res, f_extra, f_block, f_to, f_ldg;
  double orig_elev, dest_elev;                                              // ft
};
extern Ofp OFP;
extern bool OFP_ok, OFP_busy;
extern char OFP_err[120];
extern const char *OFP_text;
bool ofp_fetch();
void ofp_to_load(bool quiet = false); // passengers / cargo / block fuel to the load planner
void ofp_load_now();                  // the same, then into the aircraft at once
void metar_live();                    
bool metar_live_busy();
void ofp_to_perf();                   // weights, elevations, METAR OAT / QNH / wind to the performance inputs
bool fms_uplink(int unit = 0);  // unit 1 / 2 = that FMS (independent units), 0 = both (SYNC) or FMS 1
                                                     // route into the FMS (its own SimBrief fetch + FPL load)
const char *fms_status();             // "" idle
void simbrief_update();
void route_listen();
bool route_import();
bool route_have();
const char *route_status();
bool plan_sim();
bool route_pull();
void route_atc_begin(int fms);
void route_atc_update();
void dispatch_update();
bool metar_parse(const char *m, double *oat, double *qnh_hpa, double *wdir, double *wspd, double *gust);

// ---- load & balance (efb_lb.cpp) ---------------------------------------------------------------------------------------
enum { Z_FWD, Z_MID, Z_AFT, Z_N };
extern const int kZoneSeats[Z_N];
extern const char *const kZoneName[Z_N];
// structural weight limits by certified variant (kg); usable fuel 2 x 2659 kg; 78 seats fitted
struct WtVar { const char *name; double ramp, tow, ldw, zfw; };
constexpr int kWtVarN = 5;
extern const WtVar kWtVar[kWtVarN];
const WtVar &wtv();
inline double MTOW() { return wtv().tow; }
inline double MZFW() { return wtv().zfw; }
inline double MLW() { return wtv().ldw; }
inline double MRW() { return wtv().ramp; }
constexpr double FUEL_MAX = 5318, FUEL_TANK = 2659, FUEL_IMBAL = 272, HOLD_FWD = 413, HOLD_AFT = 1588;
constexpr double PAX_MAX = 78;
double cg_fwd_limit(double kg);        // % MAC, forward limit by weight (13.8 % up to 24 040 kg .. 17.7 % at 29 574 kg)
double cg_aft_limit();                 // % MAC: 36, with a stall warning or the stick pusher system failed 20
struct Plan { int pax; double cargo, fuel; double trip; };   // planned passengers, extra cargo (kg), block fuel, trip burn
extern Plan PLAN;
struct LbOut {
  double oew, crew, pax_kg, bags, hold_fwd, hold_aft, zfw, fuel, tow, lw;
  double cg_zfw, cg_tow, cg_lw;       // % MAC
  int zone[Z_N];
  double trim;                         // takeoff pitch trim (deg nose up, approx.)
  double cg_fwd_zfw, cg_fwd_tow, cg_fwd_lw;   // forward limits at those weights
  bool over_mtow, over_mzfw, over_mlw, over_mrw, cg_bad, hold_over;
};
void lb_compute(const Plan &p, LbOut &o);
struct LbLive { double zfw, tow, fuel, payload, cg; int pax; };
void lb_live(LbLive &o);
void lb_load_now();                    // instant: stations + fuel
void lb_board_start();                 // progressive boarding + refuel (ground services)
void lb_deboard_start();
int lb_zone_live(int k);               // passengers now in cabin zone k, baggage kg now in the forward (0) / aft (1) hold: the services map
double lb_hold_live(int k);
int lb_boarding();                     // 0 idle, 1 boarding, 2 deboarding
double lb_board_progress();
void lb_update();
double lb_cg_pct(double arm_ft);
void lb_own_stop();
void lb_plan_aboard(double frac_pax, double frac_cargo);   // that share of the load plan in the payload stations (whole passengers)
void lb_unload_begin();                // remember the stations now aboard ...
void lb_unload(double frac_pax, double frac_cargo);        // ... and leave that share of them

bool gsx_active();                     // it runs and publishes its service states
int gsx_state(int k);
bool gsx_pushing();                    // its tug is connected or moves the aircraft

// ---- performance (efb_perf.cpp) -----------------------------------------------------------------------------------------
enum RwyCond { RC_DRY, RC_WET, RC_CONT3, RC_CONT6, RC_CONT9, RC_CONT12, RC_CONT15, RC_SNOW, RC_ICE, RC_N };   // dry, wet, water / slush / loose snow by water depth, compacted snow, wet ice
extern const char *const kRwyCond[RC_N];
struct LdgCfg { const char *name; unsigned flaps; float add[5], addi[5], ldf[5], ldfi[5]; };
extern const LdgCfg kLdgCfg[];
extern const int kLdgCfgN;
int flap_idx(int flap);
enum ApprKind { AP_NORMAL, AP_CAT2, AP_CAT2_MAN, AP_STEEP, AP_NP850, AP_N };       // approach: normal, CAT II autopilot / flown by hand, steep, landing with 850 rpm
enum SurfKind { SF_PAVED, SF_UNPAVED, SF_RESTR, SF_N };                            // runway surface: paved, unpaved, unpaved with the stricter limits
enum { MEL_NWS = 1, MEL_SPLR = 2, MEL_ASKID = 4, MEL_GEAR = 8, MEL_BRK = 7 };       // inoperative: nose wheel steering, flight spoilers on the ground, anti-skid; flight with the landing gear down
enum { CDL_BOOT = 1, CDL_NDOOR = 2, CDL_SEAL = 4, CDL_STAIR = 8 };                 // missing: de-ice boot, nose gear aft door, flap to aileron seal, aft stair
struct Contam { const char *name; double lo, hi; };                                // specific gravity range
constexpr int kContamN = 6;
extern const Contam kContam[kContamN];                                             // 0 = the class is chosen by hand
struct PerfCond {                                                                  // the "Conditions" panel; all zero = nothing special
  int line = 0, steer = 70;                                                        // line-up: 0 no loss, 1 entry at 90 deg, 2 turn of 180 deg; nose wheel angle
  int surf[2] = {0, 0};                                                            // SurfKind, [0] take-off [1] landing, as below
  int kind[2] = {0, 0}; double depth[2] = {0, 0}, sg[2] = {0, 0};                  // kContam index, depth (mm), specific gravity
  int appr = 0, mel = 0, cdl = 0, fair = 0;                                        // ApprKind, MEL_ and CDL_ bits, main gear fairings 0 all there / 1 upper / 2 lower / 3 none
  bool tw20 = false, maxp = false;                                                 // approved for tailwinds up to 20 kt; take-off at maximum power, uptrim off
  double slope[2] = {0, 0};                                                        // runway slope by hand (%, uphill +), 0 = from the runway data
};
struct PerfIn {
  double tow, elev_ft, oat, qnh, wind_hw;   // kg, ft, deg C, hPa, kt headwind component (negative = tailwind)
  int to_flap;                              // 5 / 10 / 15
  int to_ice;                               // 0 no, 1 icing from 400 ft, 2 icing below 1000 ft with the normal speeds
  bool to_reduced, bleeds_off;
  double lw, l_elev_ft, l_oat, l_wind, l_gust;
  int ldg_flap;                             // 0 / 5 / 10 / 15 / 35 (0 and 5 only with a non-normal configuration)
  bool ldg_ice;
  double xw, l_xw;                          // crosswind components (kt)
  int to_rwy, l_rwy;                        // RwyCond
  bool to_deiced;                           // de-/anti-icing fluid applied
  int l_cfg;                                // kLdgCfg index (0 normal)
  double slope, l_slope;                    // runway slope (%, uphill +), from the threshold elevations
  double ob_h, ob_d;                        // obstacle in the take-off path: height above the runway (ft, 0 = none), distance from the runway end (m)
  PerfCond c;
};
struct PerfOut {
  double v1, vr, v2, vfri, vclb, tq_to, tq_mtop, tq_mcl, trim; double vref, vapp, vga, ldr_m, ldf;
  double tod_m;                             // take-off / accelerate-stop distance needed (m, the longer one), against PRW[0].len. 0 = no data, landing too
  double asd_m, lda_m;                      // accelerate-stop distance needed; landing distance without operational factor (m). ldr_m = runway needed
  double mto_clb, mto_rwy, mld_clb, mld_rwy;   // climb and runway limited masses (kg), runway 0 = no runway known
  double gr_to, gr_ga;                      // climb gradient with one engine: take-off (net), go-around (gross) (%)
  double gr_obs, mto_obs;                   // gradient needed over the obstacle (%), mass that still reaches it (kg); 0 = no obstacle
  double be_to, be_ldg, turn_min;           // brake energy of a rejected take-off and of the landing (% of the limit, 0 = no data), shortest turn-around (min)
  double wed[2];                            // water equivalent depth (mm), 0 = not from a contaminant
  int nhard_to, nhard_ldg;                  // the first lines of the messages are operating limits: not permitted
  int nwarn_to, nwarn_ldg; char warn_to[10][72], warn_ldg[10][72];
};
// fuel and cruise level check of the load page
struct FuelPlan {
  double trip, cont, altn, hold, taxi, need, extra;   // kg: trip, 5 % of it, alternate (400 unless planned), 30 min of holding, start and taxi, sum, block fuel above it
  double nm, dt, kg_lo, kg_hi, min_lo, min_hi;        // distance (0 = not known), ISA deviation, usual trip fuel and time: long range .. high speed (gear down: one figure)
  double fl, fl_plan; bool gear;                      // highest first cruise level, the level of the plan (0 = none)
};
void fuel_check(FuelPlan &o, double trip, double altn, double taxi, double block, double tow, double lw, double nm, double dt, double fl_plan, bool gear);
void fuel_check_plan(FuelPlan &o, const LbOut &w);    // the same for the plan on the tablet
extern PerfIn PIN;
extern PerfOut POUT;
extern bool PERF_TO_SENT, PERF_LDG_SENT;
void perf_compute(const PerfIn &in, PerfOut &o);
int perf_rwy_cond(const PerfIn &in, int side);                 // RwyCond in use: the class of the contaminant, else the chosen one
void perf_cond_default(int side, int kind);                    // a contaminant was chosen: depth and specific gravity to start from
void perf_cond_text(int side, char *b, int n, float maxw);     // what is active, one line that fits maxw ("" = nothing)
// runway of the FMS plan (else of the OFP) for take-off [0] and landing [1]; the other runways of the airport can be chosen
struct PerfRwy { char icao[8]; char id[8]; int k, n; bool manual; double len, hdg, elev; double wdir, wspd; double slope; };   // slope % uphill; len m, hdg / wdir deg true (NAN = not known), k -1 = no runway
extern PerfRwy PRW[2];
void perf_rwy_update();                    // follows the plan (about once per second while the page is open)
void perf_rwy_step(int side, int d);       // next / previous runway of the airport
void perf_wind(int side, double wdir_true, double wspd);   // wind -> head / cross component on the chosen runway
void perf_send_to();
void perf_send_ldg();
void perf_ref_follow();
void perf_publish();                       // L:DH8D_PERF_* every frame
int perf_bug_state(int kind);              // kind 1 takeoff / 2 landing: 0 not on the PFD, 1 PFD bugs = sent data, 2 changed since
double perf_bug(int i);

// ---- aircraft states (efb_states.cpp) ----------------------------------------------------------------------------------
enum StateKind { ST_COLD, ST_TURN, ST_TAXI, ST_TAKEOFF, ST_N };
extern const char *const kStateName[ST_N];
extern const char *const kStateDesc[ST_N];
bool state_can_apply(int which, const char **why);
void spawn_rearm();   // smoke: the load-time state runs again (a new flight)
int state_last(double *t, int *kind);                      // last job outcome: 0 none, 1 done, 2 incomplete, 3 cancelled
const char *state_last_note();                             // what did not come up (incomplete)
void state_apply(int which);
void state_cancel();
bool state_busy();
int state_kind();
const char *state_step();
float state_progress();
void states_update();

// ---- saved aircraft states (efb_slots.cpp) ------------------------------------------------------------------------------
constexpr int SLOT_N = 6, SLOT_NAME = 25;
constexpr int LOAD_SLOT = 100;          // SET.def_state 100.. = slot 1.. when the aircraft loads
struct SlotInfo { bool used, pos, gnd, apu, chocks, bat; int eng, gpu, pax, flaps; double fuel, ias, alt, lat, lon; char name[SLOT_NAME], apt[8]; };   // gpu: 1 DC, 2 AC, 3 both
const SlotInfo &slot_info(int n);
const char *slot_name(int n);
const char *slot_text(int n);
bool slot_can_save(const char **why);
bool slot_save(int n, const char *name = nullptr);
bool slot_can_load(int n, const char **why);
bool slot_load(int n);
void slot_rename(int n, const char *name);
void slot_pos_set(int n, bool on);
void slot_clear(int n);
bool slot_running();
int slot_run_n();
float slot_progress();
const char *slot_note(double *ago);

// ---- ground services (efb_ground.cpp) ----------------------------------------------------------------------------------
constexpr int N_DOOR_ROWS = 7;          // one row each on the Ground Services page; 7..10 = nose compartments, one common row
constexpr int N_DOORS = 11;
const char *door_label(int i);
double door_pos(int i);                  // 0..1
bool door_unlocked(int i);               // open, or its door-unlocked failure active
bool door_failed(int i);
bool door_toggle(int i);                 // open a closed door / close (secure) an open or unlocked one; false = refused (toast says why)
// own pushback tug: state 0 none / 1 connected; v kt (+ forward); steer -1 tail left .. +1 tail right
struct Tug { int state; bool moving, fwd, slow, pedals; double v, steer, steer_set; };
extern Tug TUG;
bool tug_connect(bool on);
void tug_start();
void tug_stop();
bool fueling_panel();                    // refuel panel open (FUELING ON)
bool gpu_on(int k = -1);                 // ground power unit: 0 DC, 1 AC, -1 either
void gpu_set(int k, bool on);            // -1 both
bool chocks_on();
void chocks_set(bool on);
bool nose_lock_on();                     // nose gear ground lock (handle outside, airframe.cpp)
void nose_lock_set(bool on);
extern double FUEL_TGT;                  // refuel target (kg)
void refuel_start(bool instant);
bool refueling();
void pushback_toggle();
void ground_update();
double fuel_now();

// ---- failures (efb_fail.cpp) -------------------------------------------------------------------------------------------
struct FailItem { const char *name; const char *key; int cat; bool sim; };   // sim: key = MSFS toggle event
extern const FailItem kFail[];
extern const int kFailN;
extern const char *const kFailCat[];
extern const int kFailCatN;
bool fail_is(int k);
void fail_set(int k, bool on);
void fail_repair_all();
int fail_active();
struct LockItem { const char *name, *what, *hand1, *hand2, *done; };   // hand1 / hand2: how to reset it by hand
int lock_count();
const LockItem *lock_get(int n, int *id);  // the n-th one now present, nullptr = no more
void lock_clear(int id);
double fail_rnd_at();                    // run time of the armed random failure, < 0 none
int fail_rnd_pick();
int fail_rnd_choose();                   // a weighted pick over the allowed groups, -1 none allowed
bool fail_rnd_cat_on(int cat);           // the group may fail at random (Failures > Options)
void fail_update();
extern const char *const kFailAta[];       // number shown per group
extern const char *const kFailCatLong[];   // group title
const char *fail_cue(int k);               // cockpit cue / reset hint of item k
bool fail_ind_only(int k);                 // item only lights its legend
const char *fail_phase_name(int p);
double fail_v1();                          // V1 used by the "At V1" trigger (PFD bug, else TOLD), 0 none
int fail_trig(int k);                      // armed trigger of item k (0 none)
double fail_trig_val(int k);
int fail_armed();                          // number of armed failures (also L:DH8D_FAIL_ARMED)
const char *fail_trig_text(int k);
const char *fail_trig_preview(int trig, double val);
bool fail_arm(int k, int trig, double val);
void fail_disarm(int k);
void fail_disarm_all();

// ---- UI toolkit (efb_ui.cpp), y down ----------------------------------------------------------------------------------
namespace ui {
struct Col { float r, g, b, a; operator dh8::g::Col() const { return dh8::g::Col{r, g, b, a}; } };
struct Pal { Col bg, card, card2, text, sub, accent, accent_txt, line, ok, warn, bad, mid; };
const Pal &P();
Col rgb(unsigned hex, float a = 1);
void rect(float x, float y, float w, float h, Col c);
void rrect(float x, float y, float w, float h, float r, Col c);
void rframe(float x, float y, float w, float h, float r, Col c, float lw = 2);
extern unsigned pictures;   // drawn so far (a page that was not in the last one has just been opened)
bool picture(const char *rel, float x, float y, float w, float h, bool covers = false);   // a file below assets/ (covers: of the head rest cover sets); false = not there (yet): draw a stand-in
void line(float x1, float y1, float x2, float y2, Col c, float lw = 2);
void circle(float x, float y, float r, Col c, bool fill = true, float lw = 2);
void tri(float x1, float y1, float x2, float y2, float x3, float y3, Col c);
void arc(float x, float y, float r, float a0, float sweep, Col c, float lw);   // screen degrees, 0 = +x, + = clockwise
enum { L = 1, C = 2, R = 3 };
void text(float x, float y, const char *s, float size, Col c, int align = L, bool bold = false);
void textf(float x, float y, float size, Col c, int align, const char *fmt, ...) __attribute__((format(printf, 6, 7)));
void mono(float x, float y, const char *s, float size, Col c, int align = L);
float text_w(const char *s, float size);
float text_wb(const char *s, float size);              // bold face
void clip(float x, float y, float w, float h);            // scissor in page units (y down)
void scissor(NVGcontext *vg, float x, float y, float w, float h, bool inside);   // scissor in screen px (y down) for own NanoVG calls, inside: cut with the one in force
void unclip();
// widgets: true when tapped this frame
enum BtnStyle { B_NORMAL, B_ACCENT, B_GHOST, B_WARN, B_ON };
bool button(float x, float y, float w, float h, const char *label, int style = B_NORMAL, bool enabled = true, float size = 30);
bool button_t(float x, float y, float w, float h, const char *label, const char *tag, int style = B_NORMAL, bool enabled = true, float size = 30);
bool hit(float x, float y, float w, float h, const char *tag);   // invisible tap area
bool toggle(float x, float y, float w, const char *label, bool on, bool enabled = true, float size = 30);
bool stepper(float x, float y, float w, const char *label, const char *value, int *delta, bool big = false);   // -/+ (delta -1/+1, big -10/+10)
bool slider(float x, float y, float w, double *v, double lo, double hi);
void card(float x, float y, float w, float h, const char *title = nullptr);
void kv(float x, float y, float w, const char *k, const char *v, Col vc, float size = 28);
void bar(float x, float y, float w, float h, double frac, Col c);
int wheel(float x, float y, float w, float h);                   // wheel clicks over the area this frame (+ up)
void keyboard_open(char *buf, int cap, const char *title);
bool keyboard_active();
void keyboard_draw();
// shell support: input layers (a tap / wheel / hold only reaches widgets of the layer under it, so a covered window
// never takes a click) and the view transform (local design px -> screen px: X = ox + x s, Y = oy + y s)
enum { LY_DESK = 0, LY_WIN = 1 /* + page */, LY_TASKBAR = 100, LY_START, LY_FLY, LY_TASKVIEW, LY_TOAST, LY_KB, LY_DISMISS, LY_OFF, LY_BOOT, LY_POWER };
void layer(int l);
int cur_layer();
extern int TAP_LAYER, HELD_LAYER, WHEEL_LAYER;
void view(float ox, float oy, float s);
void view_reset();
float view_s();
void view_get(float &ox, float &oy, float &s);
void base_clip(float x, float y, float w, float h);
bool pressing(float x, float y, float w, float h);       // the held press of this layer is over that local rect
void shadow(float x, float y, float w, float h, float r, float strength = 1);
void poly(const float *xy, int n, Col c);                // convex, local px
void grad_rect(float x, float y, float w, float h, Col top, Col bot);   // vertical gradient (one render call)
// batches: shapes added between batch_begin and batch_end are drawn with one fill call (fill colour) + one stroke call
// (stroke colour, width lw); any other primitive / text / clip change flushes an open batch first
void batch_begin(Col stroke, float lw, Col fill);
void batch_end();
bool batch_open();
bool batch_is(Col stroke, Col fill);
void b_line(float x1, float y1, float x2, float y2);
void b_circle(float x, float y, float r);
void b_arc(float x, float y, float r, float a0, float sweep);
void b_rframe(float x, float y, float w, float h, float r);
void b_dot(float x, float y, float r);
void b_rrect(float x, float y, float w, float h, float r);
void b_poly(const float *xy, int n);
void b_quad_line(float x1, float y1, float x2, float y2, float w);
}  // namespace ui
void shell_glyph(int g, float x, float y, float s, ui::Col c);   // Gl glyph (shared with the Settings app)
void shell_q_logo(float x, float y, float s, ui::Col c);         // the letter-Q logo
float tu_begin(float *h);
int app_tabs(int page, const char *const *labels, int n, unsigned off_mask, const char *const *why);
void below_tabs();
void draw_state_tab();
void app_client(float &x, float &y, float &w, float &h);   // client area of the window being drawn (screen px)
float settings_scroll();   // smoke dump
float state_scroll();

void draw_home();
void draw_simbrief();
void draw_ofp();
void draw_load();
void draw_perf();
void draw_ground();
void draw_refuel();                  // Ground Services > Refuel panel (efb_refuel.cpp)
void refuel_notes();
int draw_ac_map();
void draw_failures();
void draw_maint();
void maint_sections(float strip_w);  // its section switch (kMaintSec list) in the tab strip, before below_tabs()
void maint_update();                 // tech log: the "open items" note once the airframe log is loaded
void draw_settings();
void draw_load_sheet();              // SimBrief "Load sheet" tab (efb_pages.cpp)
void draw_systems();                 // Systems study app (efb_study*.cpp)
void draw_calc();                    // Calculations app (efb_apps2.cpp)
void draw_kneeboard();               // Kneeboard app (efb_apps2.cpp)
void draw_charts();                  // Charts app (efb_charts.cpp, MSFS 2024 Charts API)
void charts_context(NVGcontext *vg);  // the tablet's context, nullptr when it goes away
void draw_checklist();               // Checklist app (efb_checklist.cpp)
void checklist_update();
void checklist_reload();
int checklist_provider_n();
const char *checklist_provider_name(int i);
int checklist_provider_cur();
void checklist_provider_choose(int i);
void draw_thrcal();
void draw_clcal();                   // its tab CONDITION LEVERS (efb_clcal.cpp)
const char *clcal_status();
const char *thrcal_status();         // one line for Settings > Controls (efb_thrcal.cpp)
bool charts_available();

// input state of the current frame (efb_ui.cpp)
struct Input { bool tap; float tx, ty; bool held; float hx, hy; int wheel; float wx, wy; };   // screen px, y down
void touch_clear();
extern Input INP;
void push_tap(float x, float y);
void push_wheel(float x, float y, int n);
void set_held(bool h, float x, float y);
extern bool SCREEN_ON;

}  // namespace efb
}  // namespace dh8d
