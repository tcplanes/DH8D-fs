// dh8d-fs cabin attendant's panel (cabin.cpp) <-> air conditioning (air.cpp)
#pragma once

namespace dh8d {

struct CabAir {
  bool fa_ctl;      // CABIN temperature selector at F/A and its control channel powered: the attendant has the cabin temperature (air.cpp)
  double fa_pos;    // the attendant's setting, 0 cool .. 1 warm (cabin.cpp)
  bool nvs;         // noise and vibration suppression works now (cabin.cpp)
  bool view;        // the ear is in the passenger cabin (cabin.cpp)
};
extern CabAir CA;
enum Ctl : int;
namespace cabaud {                 // cabin loudspeakers and accent light, set on the tablet (cab_audio.cpp)
int pieces(); const char *piece(int k);
void play(int k); void stop();         // music: k 0 = all in turn, 1.. = one piece
int playing();                         // piece 0.., -1 none
enum { MUS_OFF, MUS_AUTO, MUS_ON };     // BOARDING MUSIC key of the attendant panel, same choice on the tablet
int mode();
void mode_set(int m);
bool powered();
void accent(double rgb[3]);            // light of the three colours, 0..1
int accent_choice(); void accent_choose(int v); void accent_rgb(int v, double c[3]);   // colour kept for the loaded livery
}  // namespace cabaud
namespace cabin { bool opens(Ctl c); }   // a part of the cabin that opens by hand: moves and sounds in cabin_open.cpp

}  // namespace dh8d
