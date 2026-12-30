// dh8d-fs: performance laws of the aircraft as own fitted formulas: take-off and landing speeds, climb-limited masses, field lengths.
// W mass in t, palt pressure altitude in ft, oat in deg C, flap index 0 / 1 / 2 / 3 / 4 = 0 / 5 / 10 / 15 / 35.
#pragma once
#include <cmath>
#include "pwr.h"

namespace dh8d {
namespace law {

// ln(density ratio)
inline double ln_sigma(double oat, double palt) { return 5.2559 * std::log(1 - 6.8756e-6 * palt) + std::log(288.15 / (oat + 273.15)); }
inline double pow_w(double at24, double n, double W, double floor) { return std::fmax(at24 * std::pow(W / 24, n), floor); }

// rotation speed = V1 on a dry runway: control limits at light weight, density and temperature above them
inline double vr(int fi, double W, double oat, double palt) {
  static constexpr double C[3][7] = {{4.76957, .62935, -.04175, -.07166, .09670, .09273, .00165}, {4.69429, .63788, -.02994, -.06954, .07219, .08261, .00096}, {4.66018, .63460, -.09196, -.07903, .20207, .03585, .00139}}, F[3] = {108, 104, 100};
  const int k = fi <= 1 ? 0 : fi == 2 ? 1 : 2;
  const double w = std::log(W / 24), s = ln_sigma(oat, palt), *c = C[k];
  return std::fmax(std::exp(c[0] + c[1] * w + c[2] * w * w + c[3] * s + c[4] * s * w + c[5] * s * s + c[6] * oat / 10), F[k]);
}
// take-off safety speed: stall margin at high weight, control margin at light weight
inline double v2(int fi, double W, double oat, double palt) {
  static constexpr double A[3][3] = {{4.80657, .49131, .0775}, {4.72927, .50224, .03759}, {4.69044, .50483, -.01139}}, F[3] = {100, 105, 102},
    B[3][6] = {{4.72047, -.1206, -.03864, .08991, -.10081, -.00145}, {4.68222, -.12682, -.08425, .1005, -.05869, -.00148}, {4.63792, -.07845, .04575, .09825, -.0461, -.0009}};
  const int k = fi <= 1 ? 0 : fi == 2 ? 1 : 2;
  const double w = std::log(W / 24), s = ln_sigma(oat, palt), *a = A[k], *b = B[k];
  return std::fmax(std::fmax(std::exp(a[0] + a[1] * w + a[2] * w * w), std::exp(b[0] + b[1] * w + b[2] * w * w + b[3] * s + b[4] * s * s + b[5] * oat / 10)), F[k]);
}
// lowest V1 on a wet runway
inline double v1_min(int fi) { return fi <= 1 ? 97 : 96; }
inline double vsr(int fi, double W) {
  static constexpr double V[5] = {116.62, 107.56, 100.36, 95.545, 90.541}, N[5] = {.5043, .5022, .5028, .5005, .4912};
  return V[fi] * std::pow(W / 24, N[fi]);
}
inline double vsr123(int fi, double W) {
  static constexpr double V[5] = {143.46, 131.51, 122.50, 116.73, 111.64}, N[5] = {.4947, .4997, .5032, .5017, .4904};
  return V[fi] * std::pow(W / 24, N[fi]);
}
// flap retraction initiation and final climb speed
inline double vfr(int fi, double W) { return fi <= 1 ? pow_w(131.85, .4830, W, 116) : fi == 2 ? pow_w(123.33, .5208, W, 110) : pow_w(119.94, .5238, W, 107); }
inline double vfto(double W) { return pow_w(142.96, .4842, W, 130); }
inline double vref(int fi, double W) { return fi <= 1 ? vsr123(fi, W) : fi == 2 ? pow_w(122.49, .5064, W, 108) : fi == 3 ? pow_w(116.64, .4953, W, 105) : pow_w(111.57, .4976, W, 101); }
// approach flap of a landing flap = go-around flap: 10 -> 5, 15 -> 10, 35 -> 15
inline int appr_flap(int landing_fi) { return landing_fi >= 4 ? 3 : landing_fi == 3 ? 2 : landing_fi >= 1 ? 1 : 0; }
inline double vgo(int ga_fi, double W) { return ga_fi <= 0 ? vsr123(0, W) : ga_fi == 1 ? pow_w(120.49, .5143, W, 109) : ga_fi == 2 ? pow_w(112.29, .5199, W, 108) : pow_w(106.78, .5319, W, 105); }

// ---- runway laws -----------------------------------------------------------------------------------------------------
// runway condition: 0 dry, 1 wet, 2 .. 6 up to 3 / 6 / 9 / 12 / 15 mm water / slush / loose snow, 7 compact snow, 8 wet ice.
// hw headwind + / tailwind - (kt), slope uphill + (%)
// field length (m), dry, no wind, level: ln D of [1, w, w2, s, q, ws, wq, s2, q2, sq, w3, w2q, w2s, t]; w = ln(W / 24), s = ln(density ratio), q = ln(NTOP ratio)
static constexpr double kField[2][3][14] = {{{7.0077, 2.1718, 1.41, -1.3085, -1.0228, -0.52669, -0.5368, 0.38635, 1.1402, -1.1402, -2.0394, 1.8509, -0.567, 0.0056512},
    {6.8943, 2.056, 2.0723, -1.2094, -1.0907, -0.68939, -0.59066, 0.63716, 1.1828, -1.5525, -5.773, 0.52507, 1.3215, 0.0014812}, {6.8137, 1.927, 2.0464, -1.1496, -0.90192,
    -0.55155, -0.96581, 0.71508, 1.0608, -1.0352, -4.9627, -0.025719, 0.49842, 0.0047703}},
  {{7.0658, 1.6853, 1.2326, -1.2341, -0.72705, -0.88226, -0.41946, 0.62843, 0.75853, -1.2494, -3.6785, 1.4553, 0.31171, 0.0042893}, {6.9621, 1.5534, 2.064, -1.2006,
    -0.67522, -0.75459, -0.72886, 0.76444, 1.0271, -1.4689, -4.1761, -0.67512, 2.0075, 0.0033168}, {6.9294, 1.4471, 2.1003, -1.0339, -0.6283, -1.0154, -0.59742, 0.99941,
    0.63211, -1.1299, -3.2488, 0.40859, -0.65531, 0.0038132}}};
// wind and slope: ln(available distance needed / distance in still air and level); rows take-off 5 / 10 / 15, accelerate-stop, landing dispatch, actual landing
static constexpr double kWs[6][19] = {{-0.06586, 0.0008519, 0.2371, 0.06719, -0.06956, -0.01495, 0.01742, 0.0558, -0.05675, -0.007195, 0.002887, 0.01803, -0.015, 0.03528,
    0.005956, 0.06325, -0.00427, 0.021, 0.00471},
  {-0.07152, 0.001214, 0.2564, 0.0638, -0.07085, -0.01948, 0.02306, 0.06694, -0.05951, -0.00822, 0.001656, 0.01912, -0.02267, 0.04368, 0.006829, 0.04908, -0.007744, 0.01664,
    0.005364},
  {-0.07585, 0.001066, 0.2733, 0.09053, -0.07528, -0.02425, 0.03143, 0.08389, -0.06424, -0.008841, 0.002828, 0.01914, -0.0266, 0.02186, 0.009721, 0.04885, -0.01245,
    0.007561, 0.004172},
  {-0.06373, 0.00121, 0.1647, 0.02063, -0.008824, 0.02419, -0.06176, 0.02334, -0.02927, -0.002268, 0.001142, 0.003312, -0.002989, 0.002633, 0.0001359, 0.01055, 0.005249,
    -0.002115, 0.001127},
  {-0.04737, 0.0001803, 0.1336, -0.06856, 0.06808, 0.02313, -0.05926, 0.0138, -0.01207, -0.001432, -0.001086, 0.001874, 0.001307, 0.006077, 0.02116, -0.006795, 0.002417,
    0.0003017, 0.01169},
  {-0.03933, 0.000383, 0.1155, -0.06732, 0.05565, 0.02433, -0.05814, 0.01353, -0.03952, -0.002285, 0.002036, 0.001686, -0.006997, 0.008661, 0.02414, 0.006475, -0.02114,
    0.00315, 0.009673}};
// contaminated runway: ln(distance needed / dry distance), [1, x, x2] + the wind / slope terms, x = ln(dry distance / 1500); flap 5 / 15 of: take-off 3, 6, 9, 12, 15 mm, compact snow, wet ice, accelerate-stop water, compact snow, wet ice
static constexpr double kCont[20][22] = {{-0.005948, 0.03873, 0.001433, -0.05578, -0.001091, 0.2242, 0.1865, -0.03515, -0.0002371, -0.07624, 0.09951, -0.01649, -0.005853, 0.0009408, 0.01748, -0.004358, -0.01429, -0.001109, -0.01498, -0.0002453, -0.007402, -0.0006777},
  {0.049, 0.09608, 0.01148, -0.05942, -0.001414, 0.2317, 0.1999, -0.03551, -0.005842, -0.04666, 0.08563, -0.02358, -0.004425, 0.001158, 0.01458, -0.005942, -0.0159, -0.0009365, -0.02979, 0.0008808, -0.009306, -0.0002484},
  {0.1042, 0.08865, 0.01257, -0.07857, 0.002035, 0.2261, 0.2487, -0.04317, 0.01127, -0.1225, 0.1705, -0.01661, -0.01091, 0.003351, 0.03318, -0.003696, -0.01893, -0.002063, 0.002059, -0.01903, -0.007758, -0.0008169},
  {0.1177, 0.1475, -0.005841, -0.05763, -0.00212, 0.2395, 0.2768, -0.04623, -0.01191, -0.08599, 0.1753, -0.0258, -0.009467, 0.001534, 0.02973, -0.006764, -0.02702, -0.001508, -0.04038, 0.001229, -0.02291, -0.001786},
  {0.3092, 0.2769, -0.01225, -0.07956, 0.0004008, 0.2655, 0.3154, -0.08251, 0.01017, -0.2175, 0.1608, -0.05479, -0.01029, 0.005308, 0.03782, -0.02281, -0.02211, -0.007397, 0.1159, 0.02788, 0.01563, -0.008603},
  {0.2661, 0.2727, -0.0665, -0.07527, -0.00206, 0.2748, 0.4027, -0.05287, -0.007818, -0.1782, 0.2863, -0.01916, -0.02494, 0.001077, 0.08945, -0.006624, -0.02796, -0.002017, -0.02592, 0.02056, 0.0187, -0.002315},
  {0.5393, 0.5702, -0.03886, -0.08014, 0.001482, 0.222, 0.3537, -0.0886, 0.007953, -0.2847, 0.3563, -0.06572, -0.01553, 0.006676, 0.05028, -0.02506, -0.01405, -0.01041, 0.2203, 0.01997, 0.01983, -0.0173},
  {0.3969, 0.2923, -0.05165, -0.08159, 0.002902, 0.2497, 0.3273, -0.08184, 0.007961, -0.2358, 0.2774, -0.06108, -0.01636, 0.00578, 0.04848, -0.02654, -0.01629, -0.008741, 0.1886, 0.0128, 0.01852, -0.01297},
  {0.9764, 1.485, 0.7064, -0.07905, -0.0001666, 0.1582, 0.4459, -0.1136, 0.008317, -0.3409, 0.6303, -0.07353, -0.01416, 0.00893, 0.05294, -0.02195, -0.01078, -0.009235, 0.4571, 0.05906, 0.02331, -0.01126},
  {0.7701, 0.6402, -0.08178, -0.08317, 0.002596, 0.1751, 0.422, -0.1031, 0.007632, -0.3072, 0.5075, -0.07135, -0.01472, 0.007666, 0.05273, -0.0233, -0.01073, -0.01086, 0.3154, 0.02261, 0.02288, -0.01406},
  {-0.05448, -0.07007, 0.044, -0.067, -0.001314, 0.2157, 0.1294, -0.05366, -0.002119, 0.005445, 0.1482, -0.02334, -0.008366, 0.002987, 0.02365, -0.01349, -0.007609, -0.001199, 0.02263, -0.01523, -0.02034, -0.005932},
  {-0.04283, 0.1423, -0.05398, -0.07084, -0.0009025, 0.2543, 0.1743, -0.04672, -0.0003225, -0.04738, 0.1477, -0.06074, -0.006734, 0.005362, 0.02224, -0.01838, -0.01334, -0.002926, 0.01445, -0.02929, -0.01833, -0.00201},
  {-0.05434, -0.0733, 0.04822, -0.06671, -0.001301, 0.2157, 0.08201, -0.07087, -0.002366, 0.006083, 0.1446, -0.03556, -0.008448, 0.002894, 0.02384, -0.01361, 0.01594, 0.007376, 0.02248, -0.01672, -0.01771, 0.0007743},
  {-0.02734, 0.1368, -0.1982, -0.05986, -0.003544, 0.2364, 0.05856, -0.07786, -0.004845, 0.05197, 0.06049, -0.1234, -0.007832, -0.001398, 0.01482, -0.04833, 0.03641, 0.01416, 0.1424, 0.3889, 0.01732, -0.0369},
  {0.4205, 0.03071, 0.04223, -0.06265, -0.0002645, 0.2294, 0.01758, 0.02877, 0.004009, -0.0842, 0.0006404, -0.03781, 0.0001351, 0.001621, -0.001159, -0.01097, -0.0009364, 0.0002399, 0.001206, -0.001929, -0.002155, 0.002071},
  {0.4106, 0.07828, 0.04322, -0.07001, -0.0005076, 0.2358, 0.01557, 0.02387, 0.006847, -0.06864, 0.001395, -0.03534, 3.355e-06, 0.001792, 2.598e-05, -0.009337, -0.0005344, 0.0003866, -0.001461, -0.001708, -0.001173, 0.002281},
  {0.2154, -0.05989, 0.0428, -0.06461, -0.0004737, 0.1842, 0.009578, 1.53e-05, 0.02655, -0.07599, -0.003022, 7.944e-06, 0.0005129, -1.217e-05, -0.001242, -7.523e-06, 0.008474, -3.671e-07, -0.00266, -3.034e-05, -0.002227, -4.334e-07},
  {0.2261, -0.0487, 0.04412, -0.06555, 8.961e-05, 0.2673, 0.005112, -6.157e-05, 0.01321, -0.03476, 0.007947, -0.0002664, -0.001277, -0.0001393, 0.003599, 0.0001594, 0.007155, -2.755e-05, 0.004744, -0.0004302, 0.004764, -5.219e-05},
  {0.5386, -0.09806, 0.08688, -0.07356, -0.001237, 0.2191, -0.02643, 0.01654, 0.02269, -0.1075, 0.02391, -0.04131, -0.001684, 0.00152, 0.003925, -0.009357, 0.003681, 0.0315, 0.000941, -0.00392, -0.005556, 0.01274},
  {0.4997, -0.1149, 0.09522, -0.07764, -0.002373, 0.2306, -0.02741, 0.01316, 0.03031, -0.09583, 0.03611, -0.04461, -0.003085, 0.001076, 0.005838, -0.006743, 0.004197, 0.03277, 0.006434, -0.004003, -0.007641, 0.01444}};
// climb limited mass (t): ln W of [1, s, q, s2, sq, q2], q = ln(MTOP ratio); take-off flap 5 / 10 / 15, go-around with approach flap 5 / 10 / 15, low approach 10 / 15
static constexpr double kWat[8][6] = {{3.5581, 0.40528, 0.68563, 0.29284, -0.59799, 0.66679},
  {3.5123, 0.39879, 0.74067, 0.23376, -0.47973, 0.73163},
  {3.4585, 0.39323, 0.76906, 0.16663, -0.36918, 0.76318},
  {3.5831, 0.057936, 0.95696, -2.409, 4.5372, -2.0439},
  {3.5344, 0.35121, 0.59195, -0.019077, 0.089143, -0.31257},
  {3.4849, 0.36958, 0.63339, -0.061745, 0.25477, -0.30205},
  {3.5063, 0.36292, 0.61335, -0.018813, 0.13742, -0.30061},
  {3.4595, 0.34716, 0.74888, -0.225, 0.61772, -0.23944}};
// climb gradient (%) of [1, w, w2, s, q, ws, wq, s2, q2, sq, w2q, w3]: one engine net after take-off flap 5 / 10 / 15, go-around gross with approach flap 5 / 10 / 15 (q
//   MTOP), both engines (q NTOP)
static constexpr double kGrad[7][12] = {{7.4663, -15.748, 4.6623, 8.3507, 11.797, -3.1249, -12.26, 9.0277, 17.44, -8.3112, -8.5199, -18.225},
  {6.6987, -16.651, 13.252, 7.2562, 11.725, -6.0629, -10.311, 4.5305, 13.733, -1.7556, 16.677, -7.9015},
  {5.97, -16.21, 12.482, 6.5961, 11.502, -7.4425, -8.821, -1.0016, -0.5527, 13.087, 22.692, -22.65},
  {7.8793, -16.102, 9.3771, 6.4186, 12.757, -5.4438, -7.0679, 3.0866, 18.887, 1.3415, 12.498, 6.286},
  {7.3989, -15.844, 10.088, 8.9204, 9.5449, -5.6727, -7.3274, 10.656, 38.012, -21.672, 12.352, -14.213},
  {6.5109, -15.923, 10.651, 6.2585, 15.369, -7.124, -7.3975, -1.879, 42.758, 15.958, 9.478, -14.335},
  {21.334, -33.675, 19.668, 20.404, 35.812, -16.969, -30.625, 39.959, 57.569, -23.368, 44.278, 0.5623}};
template <int N> inline double dot(const double (&c)[N], const double *x, int from = 0) { double r = 0; for (int i = from; i < N; i++) r += c[i] * x[i - from]; return r; }
inline double ln_ntop(double oat, double palt) { return std::log(std::fmin(1, to_core(oat, palt, 0) / TQ_NTOP_ISA)); }
inline double ln_mtop(double oat, double palt) { return std::log(std::fmin(1, to_limit(oat, palt, 120) / TQ_MTOP_ISA)); }
// wind and slope terms, x = ln(distance / 1500 m)
inline void ws_terms(double hw, double slope, double d, double *t) {
  const double h = std::fmax(hw, 0) / 10, w = std::fmax(-hw, 0) / 10, u = std::fmax(slope, 0), n = std::fmax(-slope, 0), x = std::log(d / 1500);
  const double v[19] = {h, h * h, w, u, n, h * x, w * x, u * x, n * x, h * u, h * n, w * u, w * n, u * u, n * n, u * x * x, n * x * x, u * u * x, n * n * x};
  for (int i = 0; i < 19; i++) t[i] = v[i];
}
// distance in still air on a level dry runway: 0 take-off distance (one engine out), 1 accelerate-stop. q = ln(torque ratio)
inline double field_m(int what, int fi, double W, double oat, double palt, double q) {
  const double s = ln_sigma(oat, palt);
  const auto at = [&](double m) {
    const double w = std::log(m / 24), x[14] = {1, w, w * w, s, q, w * s, w * q, s * s, q * q, s * q, w * w * w, w * w * q, w * w * s, oat / 10};
    return std::exp(dot(kField[what][fi <= 1 ? 0 : fi == 2 ? 1 : 2], x));
  };
  double d = at(W);
  for (double m = W + 0.25, e; m <= 23 && (e = at(m)) < d; m += 0.25) d = e;    // light aircraft: never longer than for a heavier one
  return d;
}
// with wind, slope and runway condition; v1_short = kt by which the wet V1 lies below its minimum
inline double runway_m(int what, int fi, double d, double hw, double slope, int rwy, double v1_short = 0) {
  double t[22];
  const int f15 = fi >= 3 ? 1 : 0;
  if (rwy >= 2) {
    const int r = (what == 0 ? 2 * (rwy - 2) : rwy <= 6 ? 14 : rwy == 7 ? 16 : 18) + f15;
    const double x = std::log(d / 1500);
    t[0] = 1; t[1] = x; t[2] = x * x; ws_terms(hw, slope, d, t + 3);
    return d * std::exp(dot(kCont[r], t));
  }
  if (what == 1 && rwy == 1 && v1_short > 0) d /= 1 - 0.024 * std::fmin(v1_short, 20);
  ws_terms(hw, slope, d, t);
  return d * std::exp(dot(kWs[what == 1 ? 3 : fi <= 1 ? 0 : fi == 2 ? 1 : 2], t));
}
inline double lineup_m(bool turn, double steer, bool stop) {
  constexpr double base = 13.94;
  const double r = base / std::tan(std::fmin(std::fmax(steer, 30), 70) * 0.017453292519943295);
  return (turn ? 15.80 + r * (.3996 + r * .00982) : 8 + r) + (stop ? base : 0);
}
// water equivalent depth (mm) of a contaminant: depth x specific gravity for the landing, more for the take-off (spray)
inline double wed_mm(double depth, double sg, bool takeoff) {
  return depth * (!takeoff ? sg : sg <= .5 ? sg / .6 : 1 - (1 - sg) / 3 - .13 * (sg - .5) * (1 - sg));
}
// landing distance from 50 ft without operational factor, dry, level, still air
inline double landing_m(int fi, double W, double palt) {
  static constexpr double C[3][4] = {{6.69, .6898, -.7111, -.2194}, {6.6203, .6792, -.6893, -.1986}, {6.5457, .6532, -.6647, -.1807}}, W0[3] = {18.4, 19.5, 19.7};
  const int k = fi <= 2 ? 0 : fi == 3 ? 1 : 2;
  const double s = 4.2559 * std::log(1 - 6.8756e-6 * palt), w = std::log(std::fmax(W, W0[k]) / 24);
  return std::exp(C[k][0] + C[k][1] * w + C[k][2] * s + C[k][3] * w * s);
}
inline double landing_ws(double d, double hw, double slope) { double t[19]; ws_terms(hw, slope, d, t); return d * std::exp(dot(kWs[5], t)); }
// extra distance on a slippery runway, over = kt above VREF (0..10), depth = water depth (mm), < 0: the lower end of the class (less water brakes less)
inline double landing_add(int fi, double d, int rwy, double over = 0, double depth = -1) {
  static constexpr double A[4][3][2] = {{{-428.6, 1.278}, {-385.1, 1.348}, {-340.4, 1.416}}, {{-320.8, 1.020}, {-273.7, 1.081}, {-224.8, 1.140}},
    {{-226.3, .812}, {-172.9, .864}, {-124.2, .920}}, {{-516.6, 1.867}, {-474.2, 1.953}, {-431, 2.038}}};
  if (rwy <= 0) return 0;
  if (rwy == 1) return 2.2 + 0.150 * d;
  const double o = std::fmin(std::fmax(over, 0), 10) / 5;
  const int i = o >= 1 ? 1 : 0;
  const auto at = [&](int r) { const double a = A[r][i][0] + A[r][i][1] * d, b = A[r][i + 1][0] + A[r][i + 1][1] * d; return a + (b - a) * (o - i); };
  const double mm = std::fmin(depth < 0 ? 3 * (rwy - 2) : depth, 15), add = rwy <= 6 ? at(0) + (at(1) - at(0)) * mm / 15 : rwy == 7 ? at(2) : at(3);
  return add + (fi >= 4 ? 122 : 0);
}
// runway length needed for dispatch (landing within 70 %, wet + 15 %)
inline double dispatch_m(double d, double hw, double slope, bool wet) { double t[19]; d /= 0.70; ws_terms(hw, slope, d, t); return d * std::exp(dot(kWs[4], t)) * (wet ? 1.15 : 1); }

// ---- climb limits ----------------------------------------------------------------------------------------------------
inline double wat_t(int row, double oat, double palt) {
  const double s = ln_sigma(oat, palt), q = ln_mtop(oat, palt), x[6] = {1, s, q, s * s, s * q, q * q};
  return std::exp(dot(kWat[row], x));
}
// climb limited take-off mass (t) and landing mass (go-around with one engine) for the landing flap
inline double wat_to(int fi, double oat, double palt, bool ice) {
  const int k = fi <= 1 ? 0 : fi == 2 ? 1 : 2;
  static constexpr double I[3] = {1.540, 0.225, 0.160}, H[3] = {7500, 7500, 5500};
  return wat_t(k, oat, palt) - (ice && palt > H[k] ? I[k] : 0);
}
inline double wat_ice(int fi, double oat, double palt) {
  const int k = fi <= 1 ? 0 : fi == 2 ? 1 : 2;
  static constexpr double A[3] = {.8535, .8487, .8426}, B[3] = {.32e-6, .40e-6, .70e-6};
  return wat_t(k, oat, palt) * (A[k] - B[k] * std::fmax(palt, 0));
}
inline double wat_ldg(int fi, double oat, double palt, bool ice) {
  const int k = fi <= 2 ? 0 : fi == 3 ? 1 : 2;
  static constexpr double I[3] = {2.765, 1.475, 1.520}, H[3] = {7500, 7500, 5500};
  return wat_t(3 + k, oat, palt) - (ice && palt > H[k] ? I[k] : 0);
}
// CAT II landing with flap 10 or 15: the approach is flown with the landing flap (2.5 % missed approach gradient)
inline double wat_cat2(int fi, double oat, double palt, bool ice) { return wat_t(fi <= 2 ? 6 : 7, oat, palt) - (!ice ? 0 : fi <= 2 ? 1.475 : 1.520); }
inline double grad(int row, double W, double oat, double palt) {
  const double w = std::log(W / 24), s = ln_sigma(oat, palt), q = row == 6 ? ln_ntop(oat, palt) : ln_mtop(oat, palt);
  const double x[12] = {1, w, w * w, s, q, w * s, w * q, s * s, q * q, s * q, w * w * q, w * w * w};
  return dot(kGrad[row], x);
}
inline double grad_to(int fi, double W, double oat, double palt) { return grad(fi <= 1 ? 0 : fi == 2 ? 1 : 2, W, oat, palt); }                       // one engine, net (%)
// net gradient (%) needed over an obstacle of h ft above the runway, d m behind the end of the take-off distance, no wind
// [1, H, X, HX, H2, X2, H2X, HX2, sqrt H, H / X], H = h / 1000, X = d / 5000
inline double grad_need(int fi, double h_ft, double d_m) {
  static constexpr double C[3][10] = {{0.02861, 0.9154, -0.02224, 0.07241, 0.08725, -0.002677, -0.07179, 0.02466, 0.03924, 0.01077},
    {0.01904, 0.8983, 0.009851, 0.04376, 0.1277, -0.02092, -0.1027, 0.05948, 0.01953, 0.02092},
    {0.01432, 0.9739, -0.002692, 0.1393, -0.02262, -0.02169, -0.003622, -0.01003, 0.009039, 0.01394}};
  if (h_ft <= 0) return 0;
  const double H = std::fmin(std::fmax(h_ft, 5), 1800) / 1000, d = std::fmin(std::fmax(d_m, 500), 10000), X = d / 5000;
  const double x[10] = {1, H, X, H * X, H * H, X * X, H * H * X, H * X * X, std::sqrt(H), H / X};
  double g = 0;
  for (int i = 0; i < 10; i++) g += C[fi <= 1 ? 0 : fi == 2 ? 1 : 2][i] * x[i];
  return std::fmax(g * 1e5 / (d * 3.28084), 0);
}
inline double grad_ga(int landing_fi, double W, double oat, double palt) { return grad(2 + (landing_fi <= 2 ? 1 : landing_fi == 3 ? 2 : 3), W, oat, palt); }   // go-around, one engine, gross (%)
inline double grad_all(double W, double oat, double palt) { return grad(6, W, oat, palt); }                                                         // both engines, flap 5 (%)

// ---- brake energy (million ft lb) of a stop from V1 (kind 0, flap 5 / 10 / 15) and of a landing (kind 1, flap 10 / 15 / 35), no wind, level runway
constexpr double kBrakeMax[2] = {57.7, 39.9};
inline double brake_e(int kind, int fi, double W, double oat, double palt) {
  static constexpr double C[2][3][8] = {{{3.2, 1.929, -.06437, -.9405, .3179, -.8229, -.002016, -.01446}, {3.084, 1.888, .5174, -.9023, .3335, -.7376, -.007616, -.03682},
    {3.052, 1.926, -.0614, -.6809, .69, -.7299, -.003679, -.02216}}, {{3.155, 2.044, -.02133, -1.035, .02646, -.1005, .000291, .002056},
    {3.102, 2.087, -.06034, -1.049, .04753, -.08866, -.0001673, -.0009263}, {2.866, 2.046, .03901, -1.039, .02371, -.112, .0008291, .004626}}};
  const double w = std::log(W / 24), s = ln_sigma(oat, palt), o = oat / 10, x[8] = {1, w, w * w, s, s * s, w * s, o, o * s};
  const int k = kind ? (fi <= 2 ? 0 : fi == 3 ? 1 : 2) : fi <= 1 ? 0 : fi == 2 ? 1 : 2;
  return std::exp(dot(C[kind ? 1 : 0][k], x));
}
// the same with wind (headwind +, kt) and slope (uphill +, %)
inline double brake_ws(int kind, double e, double hw, double slope) {
  static constexpr double C[2][11] = {{.2066, -.0166, -.06352, -.0009314, -.02884, .0002176, .002882, -.0008814, -.08617, .03355, -.001273},
    {.2102, -.02046, -.06472, -.001093, -.02094, .0002751, .001927, -.0008149, -.11, .03925, .0003669}};
  const double t = hw < 0 ? std::fmin(-hw, 10) / 10 : 0, h = hw > 0 ? std::fmin(hw, 20) / 10 : 0, s = std::fmin(std::fmax(slope, -2), 2), x = std::fmax(e / 45 - 1, -.5);
  const double v[11] = {t, t * t, h, h * h, s, s * s, t * s, h * s, x * t, x * h, x * s};
  return e * std::exp(dot(C[kind ? 1 : 0], v));
}
// shortest time (min) between a landing and the next take-off, from the brake energy of both
inline double brake_turn(double ldg, double to) {
  const double l = (std::fmin(std::fmax(ldg, 10), 40) - 26) / 10, a = (std::fmin(std::fmax(to, 28), 58) - 50) / 10;
  const double x[10] = {1, l, a, l * l, l * a, a * a, l * l * l, l * l * a, l * a * a, a * a * a};
  static constexpr double C[10] = {27.58, 17.09, 33.0, -3.942, -.1991, 14.52, .9648, -.008052, .1672, 5.03};
  return std::fmax(10, dot(C, x));
}

// ---- flight planning: d distance (nm, still air), dt ISA deviation, W mass (t)
// usual fuel (kg) and time (min) of the trip from take-off to landing: long range cruise (0), high speed cruise (1)
inline double trip_kg(int fast, double d, double dt) {
  static constexpr double C[2][8] = {{178.391, 2.87062, -4.00042, .0725482, .00197462, .00184329, 4.95981e-6, -6.37009e-5}, {51.6795, 3.05087, 9.45387, 1.58894, -.0126251, -.0172031, -1.12027e-4, 9.2034e-5}};
  d = std::fmin(std::fmax(d, 100), 1500); dt = std::fmin(std::fmax(dt, -20), 20);
  const double x[8] = {1, d, std::sqrt(d), dt, dt * d, dt * dt, dt * dt * d, d * d};
  return dot(C[fast ? 1 : 0], x);
}
inline double trip_min(int fast, double d, double dt) {
  static constexpr double C[2][8] = {{.856417, .160638, 1.17835, -.0160334, -2.17734e-4, -.00133062, 7.86471e-6, 9.57891e-6}, {9.47115, .185647, -.398667, -.044099, 3.53971e-4, -.00117116, 1.56615e-5, -4.18569e-6}};
  d = std::fmin(std::fmax(d, 100), 1500); dt = std::fmin(std::fmax(dt, -20), 20);
  const double x[8] = {1, d, std::sqrt(d), dt, dt * d, dt * dt, dt * dt * d, d * d};
  return dot(C[fast ? 1 : 0], x);
}
// 30 min of holding at 1500 ft; above 27 t the bleed valve stays closed
inline double hold30_kg(double W) { return W < 27 ? 196 + 9.4 * W : 422 + 5 * (W - 28); }
// highest first cruise level: by the distance, by the take-off mass
inline double level_dist(double d, double dt) {
  const double x = std::log(std::fmax(d, 50) / 200), f = 205.803 + 101.113 * x - 19.5798 * x * x + .05 * x * x * x - 1.19563 * dt - .74206 * dt * x;
  return std::fmin(std::fmax(std::round(f / 10) * 10, 50), 250);
}
inline double level_mass(double W, double dt) { return 250 - 10 * std::ceil(std::fmax(4 * (W - 26.5) + 1.3 * (dt - 35), 0) / 10); }
// landing gear down all the way (215 KIAS, fl at most 200): fuel and time of the trip
inline double trip_gear_kg(double d, double fl, double W, double dt) { const double h = fl / 10; return 45 + d * (5.87 - .1515 * h + .0036 * h * h) * (1 + .011 * (W - 24)) * (1 + .001 * dt); }
inline double trip_gear_min(double d, double fl) { return 5 + 60 * d / (213.5 + .37 * fl); }

inline double stby_alt_err(double flap_deg, double v, double alt) {
  static constexpr double F[5] = {0, 5, 10, 15, 35}, V[6][2] = {{125, 300}, {110, 200}, {110, 190}, {110, 180}, {110, 160}, {125, 300}};
  static constexpr double C[6][4] = {{-45.78, -2.924, 8.486, -.9421}, {8.477, 38.54, 31.99, 6.556}, {35.64, 59.86, 37.15, 8.944}, {73.42, 78.45, 34.71, 8.523},
    {199.2, 194.4, 87.5, 23.15}, {-18.2, 15.28, 3.923, -.09618}};                 // last row: flap 0 above 15000 ft
  const auto at = [&](int i) { const double x = (std::fmin(std::fmax(v, V[i][0]), V[i][1]) - 180) / 50; return C[i][0] + x * (C[i][1] + x * (C[i][2] + x * C[i][3])); };
  const double f = std::fmin(std::fmax(flap_deg, 0), 35), h = std::fmin(std::fmax((alt - 14000) / 1000, 0), 1);
  int k = 0; while (k < 3 && f > F[k + 1]) k++;
  const double u = (f - F[k]) / (F[k + 1] - F[k]), a = k ? at(k) : at(0) + (at(5) - at(0)) * h;
  return (a + (at(k + 1) - a) * u) * std::fmin(std::fmax((v - 60) / 40, 0), 1);   // nothing at rest
}

}  // namespace law
}  // namespace dh8d
