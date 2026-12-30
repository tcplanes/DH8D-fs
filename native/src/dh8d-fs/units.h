#pragma once
#include "dh8d.h"

namespace dh8d {
constexpr double KG_TO_LB = 1 / 0.45359237;   // 2.20462
inline bool units_lb() { static int id = -1; if (id < 0) id = lv("DH8D_UNITS_LB"); return id >= 0 && lvg(id) > 0.5; }
inline double wt_disp(double kg) { return units_lb() ? kg * KG_TO_LB : kg; }   // kg (or kg/h) -> the display unit
}  // namespace dh8d
