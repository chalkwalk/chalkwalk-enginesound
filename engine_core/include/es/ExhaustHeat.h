#pragma once
#include <algorithm>

namespace es {

// Exhaust gas temperature in the manifold (K) against engine speed and charge, measured:
// US patent 5,303,168 (Ford, 1994), Fig. 1A, stoichiometric, MBT spark, no EGR, read off
// the plot (about ±10 K). Its "aircharge" 0.15-0.85 is taken as the load, 1 = a full cylinder
// at 1 atm (the patent does not give its unit). Held constant beyond the plot's edges:
// under 750 and over 5000 rpm, under 0.15 and over 0.85 load.
inline float exhaustGasK(float rpm, float load) {
  constexpr int kR = 6, kL = 8;
  constexpr float rpms[kR] = {750.f, 1000.f, 2000.f, 3000.f, 4000.f, 5000.f};
  constexpr float t[kL][kR] = {
      {528.f, 589.f, 778.f, 872.f, 939.f, 969.f},
      {572.f, 639.f, 819.f, 911.f, 983.f, 1011.f},
      {644.f, 700.f, 875.f, 958.f, 1028.f, 1050.f},
      {678.f, 733.f, 916.f, 1005.f, 1058.f, 1083.f},
      {716.f, 775.f, 947.f, 1039.f, 1089.f, 1119.f},
      {744.f, 811.f, 980.f, 1072.f, 1122.f, 1147.f},
      {783.f, 844.f, 1005.f, 1089.f, 1136.f, 1161.f},
      {816.f, 883.f, 1025.f, 1105.f, 1150.f, 1178.f}};
  rpm = std::clamp(rpm, rpms[0], rpms[kR - 1]);
  int i = 0;
  while (i < kR - 2 && rpm > rpms[i + 1]) ++i;
  const float x = (rpm - rpms[i]) / (rpms[i + 1] - rpms[i]);
  const float y = std::clamp((load - 0.15f) / 0.1f, 0.f, float(kL - 1));
  const int j = std::min(int(y), kL - 2);
  const float v = y - float(j);
  const float a = t[j][i] + x * (t[j][i + 1] - t[j][i]), b = t[j + 1][i] + x * (t[j + 1][i + 1] - t[j + 1][i]);
  return a + v * (b - a);
}
// On a fuel cut only air passes, warmed by the walls (prior)
constexpr float kFuelCutExhaustK = 550.f;
constexpr float kAntiLagK = 1350.f;  // before the turbine, with anti-lag burning in the manifold ("over 1100 degrees", a magazine's figure)

}  // namespace es
