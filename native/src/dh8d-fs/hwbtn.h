#pragma once
namespace dh8d {
namespace hwb {
void own_off();        // the module itself sends AUTOPILOT_OFF now (dh8d_core.cpp kev): not a disconnect button of the crew
bool master_edge();
}  // namespace hwb
}  // namespace dh8d
