// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <algorithm>
#include <cmath>
namespace limelight {

namespace detail {

// Not constexpr: std::isnan is constexpr only from C++23 and MSVC does not
// implement that yet.
inline double ClampArg(double value, double min, double max,
                       double nanFallback) {
  if (std::isnan(value)) {
    return nanFallback;
  }
  return std::max(min, std::min(max, value));
}

inline double ClampArg(double value, double min, double max) {
  return ClampArg(value, min, max, min);
}

}  // namespace detail

}  // namespace limelight
