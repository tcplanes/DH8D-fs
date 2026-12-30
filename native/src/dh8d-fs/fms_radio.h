#pragma once
// Radio tuning by the FMS (TUNE page). The mode selector of the ARCDU on the side of the FMS decides: FMS = the FMS tunes the radios of both
// sides; OFF or a dead ARCDU = its own side as a backup; ON / BOTH = the ARCDU has them.
namespace dh8d {
enum FmsRadKey { FK_AUTO1, FK_AUTO2, FK_DMEH1, FK_DMEH2, FK_ADF1, FK_ADF2, FK_BFO1, FK_BFO2, FK_MKR, FK_ATC, FK_ALT, FK_TCAS, FK_VERT, FK_ABS, FK_TEST, FK_IDENT };
enum FmsRadState { FR_OK, FR_ARCDU, FR_FAIL, FR_SBY };      // the FMS may tune; the ARCDU has it; receiver dead; standby COM panel has VHF 1
FmsRadState frad_state(int fms, int sec);                   // sec: RadSec or RS_ATC; -1 = common to both sides
double frad_get(int sec);                                   // active frequency (Hz; COM = channel name), ATC: code
void frad_set(int sec, double v);
double frad_chan(int sec, int i);                           // stored channel i (0..7) of the ARCDU, 0 = as from the factory
void frad_set_chan(int sec, int i, double hz);
bool frad_auto(int nav);                                    // FMS TUNE of VOR 1 / 2 is on
int frad_sec(FmsRadKey k);
const char *frad_val(FmsRadKey k, bool *lit);               // text of the present choice; lit = shown green
const char *frad_press(int fms, FmsRadKey k);               // next choice; null = done, else why not
const char *frad_test_result();
}  // namespace dh8d
