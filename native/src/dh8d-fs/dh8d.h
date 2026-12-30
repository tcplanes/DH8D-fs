// dh8d-fs native module: DH8D-fs systems layer on top of the native core (state, L:vars, MSFS I/O)
// and the FMS. Every cockpit control is a spec/cockpit.json row (controls.gen.h); the systems read the
// switch positions, own all logic and push the minimum MSFS needs (engines, lights, autopilot, radios, electrics).
#pragma once
#include <cmath>
#include <cstdint>
#include "../core/dh8.h"
#include "controls.gen.h"

namespace dh8d {

// ---- controls ---------------------------------------------------------------------------------------------------------
double ctl(Ctl c);                 // switch / knob / lever position (L:DH8D_<ID>)
void ctl_set(Ctl c, double v);
bool on(Ctl c);                    // position >= 1
bool edge(Ctl c);                  // momentary / key / PBM / latching: changed 0 -> >0 this frame
bool changed(Ctl c);               // position changed this frame
void lamp(Ctl c, double v);        // lamp L:DH8D_LT_<ID> 0..1 (dimmed / tested by cwp.cpp: write the raw state here)
double lamp_raw(Ctl c);
double cover(Ctl c);               // GT2 guard 0/1
bool ctl_moved(Ctl c); double ctl_raw(Ctl c); bool ctl_rawedge(Ctl c);   // the part itself, also on a panel without power (sounds)
void ctl_dead(Ctl c, bool dead);
int enc(Ctl c);                    // ENC: consume clicks since last frame (+ CW)
int enc_fast(Ctl c, int m2, int m3, int *mult = nullptr);
double enc_snap(double v, double step, int n, int mult);
bool enc_push(Ctl c);              // ENC push (consumed)
void enc_even(Ctl c, bool even);
const int BRT_N = 20;              // top step of the brightness knobs (0 = OFF)
double du_dim(double pos);
void enc_turned(int inc_lvar, int n);   // knob animation for an ENC row whose L:<inc> was consumed outside enc()
double rot(Ctl c);                 // HANDLE rotation 0/1/2

// ---- MSFS ------------------------------------------------------------------------------------------------------------
struct AV {                        // A:var bound on first use
  const char *name, *unit; int idx;
  int id = -2, u = -1;
  double get();
  void set(double v);
};
void kev(const char *ev, double v = 0);                 // (>K:EV)
void kev2(const char *ev, double a, double b);          // a b (>K:2:EV)
void kev_once(const char *ev, double v, double &last);  // send only on change
double dt();
double now();
int lv(const char *name);          // raw L:var id
double lvg(int id);
double lvg_raw(int id);              // without lv_force
void lv_force(int id, double v);
void lvs(int id, double v);
void state_load_mark(const char *why);
int state_load_seq();

// ---- shared aircraft state (written by the owner system, read by everyone) --------------------------------------------
struct Elec {
  double v_l_ess, v_r_ess, v_l_main, v_r_main, v_l_sec, v_r_sec, v_stby, v_bat_bus;   // DC buses (V)
  double v_ac_l, v_ac_r, f_ac_l, f_ac_r;            // AC variable frequency (V / Hz)
  double v_inv1, v_inv2, v_inv3;                     // 115 V 400 Hz
  double soc_main, soc_aux, soc_stby;                // 0..1
  double a_main, a_aux, a_stby, a_gen1, a_gen2;      // A (+ discharge)
  double load_ac1, load_ac2;                         // 0..1
  bool dc_gen_on[2], ac_gen_on[2], dc_ext, ac_ext, tied;
  double v_hot_main, v_hot_aux, v_hot_stby, v_ac115[2], v_ac26, a_tru[2], a_apu_gen, a_ext;
  bool apu_gen_on, tru_on[2], ac_tied;
  bool shed_dc, shed_ac;
  bool dc_any() const { return v_l_ess > 18 || v_r_ess > 18; }
};
struct Eng {
  double nh[2], nl[2], np[2], trq[2], itt[2], ff[2], oil_t[2], oil_p[2], pla[2], cl[2];
  bool running[2], starting[2], feathered[2], fire[2], fire_handle[2], ign_on[2];
  double apu_rpm, apu_egt; bool apu_run, apu_gen, apu_bleed, apu_fire;
  // PWR (ED): rating 0 -,1 MCR,2 MCL,3 NTOP,4 RTOP,5 MTOP; torque bug %, Np target rpm; more in dh8d-fs/pwr.h (PW / W2)
  int rating[2]; double trq_bug[2], np_bug[2]; bool uptrim[2], af_select, af_arm, mtop, rdc_np_ldg;
};
struct Fuel { double tank_kg[2], ff_total, used_kg; bool aux_pump[2], lo_press[2], xfer;
  double temp_c[2], apu_kg_h; bool xfer_run, apu_valve; int xfer_dir; };
struct Hyd { double p[3], qty[3]; bool ptu, stby, iso;
  double park_acc; bool edp[2], stby_auto;
  double temp[3], brk_p[2], emer_brk_p;   // SYS: fluid temp (C), normal brake pressure L/R (#1, psi), emergency brake (psi)
  double gear[3], door[3]; bool gear_locked[3], wow, nws;   // SYS gear: leg / door 0 up..1 down (N, L, R), locks, WOW, NWS active
  int gear_seq;                           // SYS gear: 0 idle, 1 doors opening, 2 legs moving, 3 doors closing, 4 alternate free-fall
};
struct Air {
  double cab_alt, cab_rate, diff, ldg_alt, duct_t[2], cab_t, fd_t;
  bool bleed[2], packs, recirc, hot[2], pressure_warn;
  double outflow, flow; bool apu_bleed_open, dump, man; int pack_mode;
};
struct Ice { bool af_on, prop_on, ice_det, pitot_on[3], wshld[2]; int af_phase;
  unsigned boot_mask; double boot_psi; bool prop_heat[2], intake_htr[2], aoa_heat, side_wdo, ref_spd; double wiper[2];
  bool oil_t_low[2]; };
struct Afcs {
  bool ap, yd, fd, hdg, nav, nav_arm, appr, appr_arm, gs, gs_arm, bc, alt, altsel, altsel_arm, vs, ias, bank_half, cpl_right;
  bool lnav;
  double hdg_bug, alt_sel, vs_tgt, ias_tgt, crs[2], baro[2];
  bool baro_std[2]; int nav_src[2];   // 0 VOR/ILS 1, 1 VOR/ILS 2, 2 FMS 1, 3 FMS 2
  bool ap_disc_warn;
  double fd_pitch, fd_bank;       // FD command = target attitude (deg, + nose up / right wing down), valid while fd
  bool vnav, ga, tcs;             // VNAV active, GA active, TCS held
  double alt_tgt;                 // altitude the ALT / ALT* mode holds (ft)
};
struct Disp {
  int pfd_fmt[2], mfd_fmt[2], mfd_sys[2], range[2], brg[2][2], efis_brt[2], mfd_brt[2], wx_brt[2];
  bool arc[2], wx[2], terr[2], tcas[2]; int data[2];   // data: 0 none, 1 navaids, 2 airports, 3 both
  bool terr_auto[2];
  bool nd_ils[2];
  bool pfd_pwr[2], mfd_pwr[2], ed_pwr, isis_pwr, cdu_pwr[2], arcdu_pwr[2];
  int ed_sys;
};
struct Warn { bool master_warn, master_caution, cwp[64], test; int panel_lt;
  bool gear_horn, fire_bell, emer_lt; int doors_open; };
struct DH8D { Elec el; Eng en; Fuel fu; Hyd hy; Air ai; Ice ic; Afcs ap; Disp di; Warn wa; bool on_ground; double ias, alt, ra, vs, gs, hdg_m, trk_m, pitch, bank, oat, tat, mach; };
extern DH8D S;

enum Order { O_INPUT = 600, O_ELEC = 610, O_ENG = 620, O_FUEL = 625, O_HYD = 630, O_AIR = 640, O_ICE = 645, O_LIGHTS = 650,
             O_AFCS = 660, O_RADIO = 670, O_GEAR = 675, O_BRIDGE = 680, O_CWP = 690, O_OUTPUT = 990 };
#define DH8D_SYSTEM(NAME, ORDER, INIT, UPDATE) DH8_SYSTEM(dh8d_##NAME, ORDER, INIT, UPDATE)

inline double clamp(double v, double a, double b) { return v < a ? a : v > b ? b : v; }
inline double approach(double cur, double tgt, double rate, double dtt) { double d = tgt - cur, m = rate * dtt; return cur + (d > m ? m : d < -m ? -m : d); }
inline double lag(double cur, double tgt, double tc, double dtt) { return tc <= 0 ? tgt : cur + (tgt - cur) * (1 - std::exp(-dtt / tc)); }

}  // namespace dh8d
