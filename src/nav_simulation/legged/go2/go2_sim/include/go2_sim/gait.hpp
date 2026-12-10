// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#pragma once
#include <array>
#include <algorithm>
#include <cmath>

namespace go2_sim {
// Go2: hip lateral offset 0.0955 m; thigh and calf each 0.213 m.
inline std::array<double, 3> inverseLeg(double x, double y, double z, double side) {
  const double d = std::sqrt(std::max(1e-8, y * y + z * z - .0955 * .0955));
  double hip = std::atan2(z, y) + std::atan2(d, side * .0955);
  hip = std::remainder(hip, 2 * M_PI);
  const double calf =
      -std::acos(std::clamp((x * x + d * d - 2 * .213 * .213) / (2 * .213 * .213), -1., 1.));
  const double thigh =
      std::atan2(-x, d) - std::atan2(.213 * std::sin(calf), .213 * (1 + std::cos(calf)));
  return {hip, thigh, calf};
}

inline std::array<double, 3> gaitLeg(int leg, double phase, double vx, double vy, double wz,
                                     double height) {
  const double side = leg % 2 == 0 ? 1. : -1.;
  const double hipx = leg < 2 ? .1934 : -.1934;
  const double footy = side * (.0465 + .0955);
  // Rigid-body twist gives each foot a different velocity during turning.
  const double ux = vx - wz * footy, uy = vy + wz * hipx;
  const double speed = std::hypot(ux, uy);
  const double u = std::fmod(phase + ((leg == 1 || leg == 2) ? .5 : 0.), 1.);
  double offset, lift = 0;
  if (u < .5) {
    offset = (.25 - u) / 2.2;
  } else {
    const double v = 2 * u - 1;
    offset = (-.25 + .5 * (v - std::sin(2 * M_PI * v) / (2 * M_PI))) / 2.2;
    lift = .045 * std::clamp(speed / .15, 0., 1.) * std::sin(M_PI * v);
  }
  return inverseLeg(ux * offset, side * .0955 + uy * offset, -(height - .02) + lift, side);
}
} // namespace go2_sim
