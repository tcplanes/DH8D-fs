// dh8d-fs: what the visual effect models (lampfx.cpp, firefx.cpp, winfx.cpp) take from the systems
#pragma once

namespace dh8d {

struct FxIn {
  bool burn[2] = {false, false}, agent[2] = {false, false};
  int shots[2] = {0, 0};                                      // bottles this fire has had so far
  bool apu_burn = false, apu_agent = false;
};
extern FxIn FXI;

bool hal_lamp(int k, bool on);
// true while a landing (0) or taxi (1) bulb still glows: the light of the simulator stays on until it is dark
bool hal_hot(int taxi);

}  // namespace dh8d
