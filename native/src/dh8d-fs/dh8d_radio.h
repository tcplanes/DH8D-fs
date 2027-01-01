#pragma once
namespace dh8d {

// radio sections (index of chan[] / chan_mode[] / chan_idx[]); 7 = ATC on the section level
enum RadSec { RS_VHF1, RS_VHF2, RS_VOR1, RS_VOR2, RS_ADF1, RS_ADF2, RS_VHF3, RS_NSEC, RS_ATC = RS_NSEC };
enum VolSrc { VS_VHF1, VS_VHF2, VS_VHF3, VS_VOR1, VS_VOR2, VS_ADF1, VS_ADF2, VS_MKR, VS_INT, VS_PA, VS_SPKR, VS_DME1, VS_DME2, VS_AUX2, VS_N };
// MIC selector values (the first five keep their numbers; the knob order is VHF1 VHF2 VHF3 AUX1 AUX2 SERV/INT PA)
enum MicSel { MIC_VHF1, MIC_VHF2, MIC_VHF3, MIC_INT, MIC_PA, MIC_AUX1, MIC_AUX2, MIC_N };
// ARCDU pages
enum ArPage { PG_MAIN1, PG_MAIN2, PG_EXP_VHF, PG_EXP_VOR, PG_EXP_ADF, PG_EXP_ATC, PG_CHAN, PG_CDS };

struct RadioUnit {
  // legacy: row 0 COM 1 NAV 2 ADF 3 ATC, right = #2 column (main page 1 selection); page 0 main 1 / 1 main 2
  int row = 0; bool right = false; int page = 0; bool on = false;
  int pg = PG_MAIN1;      // ArPage now shown
  int sel = -1;           // selected section (standby line inverted): RadSec or RS_ATC, -1 none
  double sel_t = 0;       // the selection lapses after 5 s without a side key or a knob (s left)
  int exp = -1;           // section of the expanded / channels page (RadSec or RS_ATC)
  int exp_line = -1;      // highlighted line on an expanded / channels page (channels: 0..7), -1 none
  int mode = 1;           // mode selector: 0 OFF, 1 ON (own side), 2 BOTH, 3 FMS (own side + FMS auto tune)
  bool emer = false;      // EMER mode (VHF1 / VHF2 direct, red "EMER" in the INT section)
  int mic = 0;            // MIC / INPH selector: MicSel (EMER overrides)
  int pacis = 0;          // cabin interphone mode of this unit: 0 none, 1 PA, 2 CALL, 3 EMER (MIC selector on PA)
  bool pa = false;        // pacis == PA
  bool int_tx = false, pa_tx = false;   // microphone open to the interphone / the PA
  bool mask_mic = false;  // MIC switch at MASK: the oxygen-mask microphone is the live one (BOOM: headset boom)
  bool hot_mic = false;   // HOT MIC on: the live microphone is open to the flight interphone without the PTT
  double brt = 1;
  double dim_t = 0;       // > 0: DIM/BRT shown beside INT, the tune knobs set the brightness (s left)
};

// observer's audio panel and jack plate (radios.cpp; L:DH8D_OBS_*): 13 volume knobs (0 = full left = off), six transmitter keys of which one is in,
// INT / RAD switch (springs back), BOOM / MASK switch of the jack plate. HF and AUX 2 have nothing behind them here, AUX 1 is VHF 3.
enum ObsVol { OV_VHF1, OV_VHF2, OV_HF, OV_AUX1, OV_AUX2, OV_INT, OV_VOR1, OV_VOR2, OV_DME1, OV_DME2, OV_ADF1, OV_ADF2, OV_MKR, OV_N };
struct ObsPanel {
  double vol[OV_N] = {0};
  int key = OV_VHF1;                    // OV_VHF1 .. OV_INT
  int sw = 0;                           // -1 INT, 0 centre, 1 RAD
  bool mask = false, pwr = false, tx = false, int_tx = false;   // mask microphone; panel has power; transmitting on the selected radio; talking on the interphone
};
extern const char *const kObsVol[OV_N];

struct RadioView {
  double com_a[2], com_s[2], nav_a[2], nav_s[2], adf_a[2], adf_s[2];   // Hz (COM = 8.33 channel name in Hz)
  int xpdr = 2000, xpdr_mode = 0, tcas_range = 1;   // xpdr_mode 0 STBY 1 ON 2 ALT 3 TA 4 TA/RA (PWR tcas.cpp reads it)
  RadioUnit u[2];
  double com3_a = 0, com3_s = 0;        // VHF3 (MSFS COM3), Hz
  // channels: 8 presets per section (Hz; 0 = empty), channel mode + preset index shown in the standby line
  double chan[RS_NSEC][8];
  bool chan_mode[RS_NSEC];
  int chan_idx[RS_NSEC];
  // volumes per ARCDU (0..1) and enable (green bar = on)
  double vol[2][VS_N];
  bool vol_on[2][VS_N];
  // expanded-page parameters
  double sql_t[3];                      // > 0: VHF1..3 TEST running, squelch open (s left)
  bool call_aux = false;                // CALL AUX 1 on both units: a datalink message waits for its acknowledgement in the FMS
  double flash_t[RS_NSEC + 1];          // > 0: the title of that section flashes: key not allowed (s left; last = ATC)
  bool flash_off = false;               // dark half of the flash
  bool dme_hold[2];                     // mirrors NAUX (nav.cpp)
  double dme_hold_hz[2];
  bool mkr_hi;
  int adf_mode[2];                      // 0 ADF, 1 ANT
  bool rad_ok[RS_NSEC];                 // the receiver answers (power, breaker); false = white active digits + red FAIL
  bool tx[3];                           // VHF1..3 transmitting
  bool fms_tune[2] = {true, true};      // VOR1 / 2: FMS AUTO TUNE allowed (expanded VOR page, L2)
  double auto_t[2];                     // > 0: the FMS has just tuned VOR1 / 2 (green AUTO, s left)
  bool adf_bfo[2], adf_half[2];
  double adf_test_t[2], adf_ok_t[2];    // > 0: ADF test running / its OK shown (s left)
  // ATC transponders
  int xpdr_sby = 2000;                  // standby code (octal digits written as decimal)
  int atc_unit = 1;                     // active transponder 1 / 2
  bool xpdr_on = true;                  // ON ALT / SBY
  int alt_src = 1;
  bool ident = false;                   // IDENT replying (17 s)
  double atc_test_t = 0, atc_ok_t = 0;  // > 0: transponder test running (4 s) / OK shown (5 s)
  int atc_res[2] = {0, 0};              // result of the last test per transponder: 0 none, 1 OK, 2 FAIL
  double r4_hold[2];                    // R4 held time per ARCDU (SBY <-> ON ALT after 2 s)
  // TCAS control
  int tcas_mode = 2;                    // 0 STBY, 1 TA, 2 TA/RA
  bool tcas_abs = false;                // ABS altitude tags (goes back to REL by itself)
  double tcas_abs_t = 0;
  int tcas_vert = 1;                    // 0 ABOVE, 1 NORM, 2 BELOW
  // standby COM panel: mode 0 OFF 1 ON 2 TEST; while ON it tunes VHF1 (ARCDUs show "SBY CTL")
  int scom_mode = 0;
  double scom_s = 121500000;
  bool scom_direct = false;             // transfer key held 2 s: no preset, the knobs set the active frequency
  // PA / cabin
  bool pa_emer = false;                 // PA EMER mode
  bool alt_rep_fail = false;
  bool atc_fail = false;                // the selected transponder has failed or has no power (xpdr.cpp)
  bool bad_conf[2];
  ObsPanel obs;
  bool aux_jack[2] = {false, false};    // headphone plug of the pilot in the AUX jack: hears the audio channel of the other side (L:DH8D_AUX_JACK1 / 2)
  bool spk_mute = false;                // a transmit or interphone switch is held: the loudspeakers are 6 dB lower
  double mic_t = 0;                     // hand microphone of the copilot keyed, s; after 180 s its key line is cut until it is released
};
extern RadioView RV;

void rad_tune(int sec, int outer, int inner);   // standby line of a section (channel mode: next / previous preset)
void rad_swap(int sec);                         // standby <-> active
double rad_stby(int sec);                       // standby frequency of a section (Hz)
void rad_set_stby(int sec, double hz);
void rad_set_adf(int r, double hz);              // active ADF 1 / 2 frequency
void rad_defaults();                            // active frequencies of a fresh ground start (dh8d_core ready_start)
void rad_step_hz(int sec, double *hz, int outer, int inner);   // step a frequency of that radio type (channels page)
void xpdr_tune(int outer, int inner);           // standby code
void xpdr_swap();                               // standby -> active code
void xpdr_toggle_on();                          // SBY <-> ON ALT
void xpdr_ident();
void xpdr_tcas_test();                          // ATC page TEST (ground only)
void xpdr_atc_step();                           // ATC page R3: ATC1 -> SBY -> ATC2 -> ATC1
void xpdr_alt_step();                           // ATC page R2: ALT1 -> OFF -> ALT2 -> ALT1
double rad_low_hz(int sec);                     // lower end of the band (factory setting of the channels)

// central diagnostic system on ARCDU u (cds.cpp)
enum CdsState : signed char { CS_TEXT, CS_OK, CS_ACTIVE, CS_LOGGED, CS_DATA };
struct CdsLine { char l[26], r[12]; signed char st; };
struct CdsView { bool menu; char title[26]; int n, page, pages; CdsLine ln[10]; };   // menu: ln[i] at line key i (0..3 L1..L4, 4..7 R1..R4)
bool cds_allowed();                             // CDS access: parked on the ground (cds.cpp)
void cds_open(int u);                           // MAINT: main menu
void cds_line(int u, int k);                    // line key
void cds_prev(int u); void cds_next(int u);
const CdsView &cds_view(int u);
}  // namespace dh8d
