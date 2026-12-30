// Engine laws without any state: fuel flow, airstart envelope.
// steady fuel flow of one engine, kg/h, bleed on, ice protection off: torque (%), propeller speed (rpm), OAT (C), pressure altitude (ft), true airspeed (kt).
// Fitted: cruise, climb and one engine within about 1.5 %, holding about 2 %, descent power about 3 %, down to 0 % torque. Below 24 % torque (at 0 C, 0.13 % per degree)
// a bleed valve of the compressor is open: 6..10 % more fuel.
#pragma once
#include <cmath>
namespace dh8d {
inline double ff_model(double trq, double np, double oat, double palt, double ktas) {
  const double th = (oat + 273.15) / 288.15, de = std::pow(1 - 6.8756e-6 * (palt < 36000 ? palt : 36000), 5.2559);
  const double m = (ktas > 0 ? ktas : 0) / 661.47 / std::sqrt(th), r = 1 + 0.2 * m * m, tt = th * r, k = de * std::pow(r, 3.5) * std::sqrt(tt), mm = m > 0.19 ? m : 0.19;
  const double q = trq > 0 ? trq : 0, p = q * np / 850 / k, e = std::exp(-p / 10), s = 1 / (1 + std::exp((q - 24.06 - 0.1282 * oat) / 0.5));
  return k * (325.6 + 5.468 * p + 0.0075 * p * p - 178.8 * mm + 64.5 * tt - 58.87 * de + (163.7 - 252 * tt + 120.7 * mm) * e + (2.26 * p - 31.56) * s + (np > 850 ? (np - 850) / 170 : 0) * 0.1448 * p);
}
constexpr double FF_ICE = 3.5;   // more with the ice protection on
// ---- torque of the gauge and torque the simulator turns into thrust --------------------------------------------------------------------------
// The propeller of the simulator has less blade drag than the real one: with the same shaft torque the aircraft would climb 5..10 % better, cruise 10 kt faster and come
// down too slowly at low torque. The torque reading therefore contains these losses: gauge = shaft + loss (advance ratio J, power coefficient C, air density).
// FADEC, fuel flow, ITT, displays and limits work with the gauge, the N1 of the MSFS engine with the shaft. Flight idle reads 0.3 %: the propeller drives the
// engine then, the shaft is at -7 % at 200 KIAS and -11 % from 235 KIAS on (never below), -1 % at 110 KIAS for the flare.
// With the other propeller stopped MSFS 2024 has too much drag at high speed: there the shaft gives more than the gauge shows.
struct PropLaw { double b[10], h0, h1; };   // loss polynomial; shaft / gauge at 1020 rpm and high power, its growth with the advance ratio on one engine
constexpr PropLaw PROP_LAW[2] = {{{0.03641, -0.01878, 0.01427, -0.31247, 0.28951, -0.1065, 0.13664, 0.04847, -0.08942, -0.0964}, 0.98967, 0.18702},   // MSFS 2024
                                 {{0.02502, -0.00951, 0.01094, 0.17332, -0.24688, 0.00982, 0.26815, 0.01677, -0.09068, -0.11081}, 1.0, 0.0}};   // MSFS 2020: its propeller fits at high power, only the losses at low power are missing
#ifdef DH8_MSFS2020
constexpr bool PROP_20 = true;
#else
constexpr bool PROP_20 = false;
#endif
struct PropPt { double np = 850, rho = 0.002377, v = 0, ias = 0, one = 0; bool gnd = true, s20 = PROP_20; };   // rpm, slug/ft3, true airspeed ft/s, KIAS, 0..1 = other propeller stopped, law of MSFS 2020
constexpr double TQ_FI_AIR = 0.3, SHAFT_FI = -11.0, PROP_LO = 4.0;   // %: gauge at flight idle in the air, lowest shaft torque, shaft torque from which on the plain law holds
inline double prop_u(const PropPt &p) { const double n = p.np / 60; return 5071.0 / 1020 / 100 * p.np * 550 / (p.rho * n * n * n * 448403.3); }   // power coefficient of 1 % torque
inline double prop_lim(double v, double a, double b) { return v < a ? a : v > b ? b : v; }
inline double prop_loss(const PropLaw &L, double j, double c, double sg) {   // power coefficient of the blade losses; sg = density / sea level
  const double j2 = j * j, *b = L.b;
  return b[0] + b[1] * j2 + b[2] * j2 * j + c * (b[3] + b[4] * j + b[5] * j2 + b[9] * (sg - 0.6)) + c * c * (b[6] + b[7] * j + b[8] * c);
}
inline double prop_law(const PropPt &p, double shaft) {
  const double jr = p.v / (p.np / 60 * 13.5), f = prop_lim((jr - 0.6) / 0.25, 0, 1) * prop_lim((p.np - 700) / 100, 0, 1);
  if (f <= 0) return shaft;
  const PropLaw &L = PROP_LAW[p.s20];
  const double u = prop_u(p), c = prop_lim(shaft * u, 0, 1.2), w = prop_lim((p.np - 900) / 120, 0, 1), d = prop_lim(jr, 1.16, 2.2) - 1.16, lo = prop_loss(L, prop_lim(jr, 1.05, 3.4), c, p.rho / 0.0023769) / u;
  const double hi = shaft / (L.h0 + p.one * L.h1 * d * d) - shaft, x = shaft > 0 ? prop_lim((c - 0.15) / 0.2, 0, 1) : 0;   // 1020 rpm: blade drag at low power, plain ratio at high power
  return shaft + f * (lo + w * x * (hi - lo));
}
inline double prop_idle(const PropPt &p) {   // shaft torque at flight idle
  if (p.gnd) return 0.0;
  const double a = std::fmax(SHAFT_FI, TQ_FI_AIR - prop_law(p, 0)), k = prop_lim((160 - p.ias) / 50, 0, 1);
  return a + k * (std::fmax(a, -1.0) - a);
}
inline double prop_gauge(const PropPt &p, double shaft) {
  if (shaft >= PROP_LO) return prop_law(p, shaft);
  if (p.gnd) return prop_law(p, PROP_LO) * shaft / PROP_LO;
  const double r0 = prop_idle(p), rl = TQ_FI_AIR - prop_law(p, 0);   // the same reading at flight idle where the shaft may not go as low as the law
  return prop_law(p, rl + (shaft - r0) * (PROP_LO - rl) / (PROP_LO - r0));
}
inline double prop_shaft(const PropPt &p, double gauge) {   // the other way round
  double lo = p.gnd ? -6 : SHAFT_FI - 5, hi = 150;
  if (gauge >= hi) return gauge;
  for (int k = 0; k < 26; k++) { const double m = (lo + hi) / 2; if (prop_gauge(p, m) < gauge) lo = m; else hi = m; }
  return (lo + hi) / 2;
}
// airstart envelope: airspeed (KIAS), pressure altitude (ft), static air temperature (C, -40 or warmer). Least speed 100 kt up to 15000 ft, then 110 kt rising to
// 130 kt at 20000 ft (top); highest speed 245 kt up to 8000 ft, 282 kt at 10000 ft, 286 kt at 18000 ft, 255 kt at 20000 ft, straight lines between.
inline double airstart_vmin(double palt) { return palt <= 15000 ? 100 : 110 + (palt - 15000) * 0.004; }
inline double airstart_vmax(double palt) {
  return palt <= 8000 ? 245 : palt <= 10000 ? 245 + (palt - 8000) * 0.0185 : palt <= 18000 ? 282 + (palt - 10000) * 0.0005 : 286 - (palt - 18000) * 0.0155;
}
inline bool airstart_ok(double ias, double palt, double sat) { return palt <= 20000 && sat >= -40 && ias >= airstart_vmin(palt) && ias <= airstart_vmax(palt); }
}  // namespace dh8d
