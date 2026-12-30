#pragma once
namespace dh8d {
struct EngRaw {
  double nh, np, trq, ff;   // MSFS TURB ENG N1 %, PROP RPM, torque of the gauge % (blade losses included), fuel flow kg/h
  double shaft;             // torque the MSFS engine really gives, %
  bool comb, failed;        // GENERAL ENG COMBUSTION, GENERAL ENG FAILED (EFB / MSFS failure)
  bool latched;             // our engine runs unfeathered and the MSFS combustion is held for thrust
};
extern EngRaw ER[2];
}  // namespace dh8d
