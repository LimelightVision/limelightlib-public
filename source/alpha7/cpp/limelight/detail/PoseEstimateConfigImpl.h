// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>

#include "limelight/PoseEstimateConfig.h"
#include "limelight/detail/Math.h"
#include "limelight/detail/RejectionFlags.h"

namespace limelight {

inline PoseEstimateConfig& PoseEstimateConfig::WithMinTagCount(
    int minTagCount) {
  m_minTagCount = std::max(1, minTagCount);
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithMaxSingleTagAmbiguity(
    double maxSingleTagAmbiguity) {
  m_maxSingleTagAmbiguity = detail::ClampArg(maxSingleTagAmbiguity, 0, 1, 1);
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithMaxSingleTagDistance(
    wpi::units::meter_t maxSingleTagDistance) {
  m_maxSingleTagDistance = detail::ClampArg(maxSingleTagDistance.value(), 0,
                                            std::numeric_limits<double>::max());
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithMaxAvgTagDistance(
    wpi::units::meter_t maxAvgTagDistance) {
  m_maxAvgTagDistance = detail::ClampArg(maxAvgTagDistance.value(), 0,
                                         std::numeric_limits<double>::max());
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithMinAvgTagArea(
    double minAvgTagArea) {
  m_minAvgTagArea = detail::ClampArg(minAvgTagArea, 0, 100);
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithFieldBounds(
    wpi::units::meter_t fieldLength, wpi::units::meter_t fieldWidth) {
  m_fieldLengthMeters = detail::ClampArg(fieldLength.value(), 0,
                                         std::numeric_limits<double>::max());
  m_fieldWidthMeters = detail::ClampArg(fieldWidth.value(), 0,
                                        std::numeric_limits<double>::max());
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithFieldBoundsMargin(
    wpi::units::meter_t margin) {
  m_fieldBoundsMarginMeters =
      std::isnan(margin.value())
          ? 0
          : std::clamp(margin.value(), -std::numeric_limits<double>::max(),
                       std::numeric_limits<double>::max());
  return *this;
}

inline PoseEstimateConfig PoseEstimateConfig::DefaultMT1() {
  PoseEstimateConfig config;
  config.WithMaxSingleTagAmbiguity(0.7)
      .WithMaxSingleTagDistance(wpi::units::meter_t{3.0})
      .WithStdDevXY(wpi::units::meter_t{0.5});
  return config;
}

inline PoseEstimateConfig PoseEstimateConfig::DefaultMT2() {
  PoseEstimateConfig config;
  config.WithStdDevXY(wpi::units::meter_t{0.3});
  return config;
}

inline PoseEstimateConfig PoseEstimateConfig::NoFiltering() {
  return NoFiltering(wpi::units::meter_t{0.5}, UNTRUSTED_THETA);
}

inline PoseEstimateConfig PoseEstimateConfig::NoFiltering(
    wpi::units::meter_t xyStdDev, wpi::units::radian_t thetaStdDev) {
  PoseEstimateConfig config;
  config.WithStdDevXY(xyStdDev)
      .WithStdDevTheta(thetaStdDev)
      .WithStdDevDistanceScaling(0)
      .WithStdDevTagCountDivision(0);
  return config;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithStdDevXY(
    wpi::units::meter_t base) {
  m_xyStdDev = detail::ClampArg(base.value(), kMinXYStdDev,
                                UNTRUSTED_XY.value(), UNTRUSTED_XY.value());
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithStdDevXY(
    wpi::units::meter_t base, wpi::units::meter_t min,
    wpi::units::meter_t max) {
  WithStdDevXY(base);
  double lo = detail::ClampArg(min.value(), kMinXYStdDev, UNTRUSTED_XY.value(),
                               kMinXYStdDev);
  double hi = detail::ClampArg(max.value(), kMinXYStdDev, UNTRUSTED_XY.value(),
                               UNTRUSTED_XY.value());
  m_minXYStdDev = std::min(lo, hi);
  m_maxXYStdDev = std::max(lo, hi);
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithStdDevTheta(
    wpi::units::radian_t base) {
  m_thetaStdDev =
      detail::ClampArg(base.value(), MIN_THETA_STD_DEV.value(),
                       UNTRUSTED_THETA.value(), UNTRUSTED_THETA.value());
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithStdDevTheta(
    wpi::units::radian_t base, wpi::units::radian_t min,
    wpi::units::radian_t max) {
  WithStdDevTheta(base);
  double lo =
      detail::ClampArg(min.value(), MIN_THETA_STD_DEV.value(),
                       UNTRUSTED_THETA.value(), MIN_THETA_STD_DEV.value());
  double hi =
      detail::ClampArg(max.value(), MIN_THETA_STD_DEV.value(),
                       UNTRUSTED_THETA.value(), UNTRUSTED_THETA.value());
  m_minThetaStdDev = std::min(lo, hi);
  m_maxThetaStdDev = std::max(lo, hi);
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithStdDevDistanceScaling(
    double exponent) {
  m_distanceExponent = detail::ClampArg(exponent, 0, 10, 1);
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithStdDevDistanceScaling(
    double exponent, wpi::units::meter_t min, wpi::units::meter_t max) {
  WithStdDevDistanceScaling(exponent);
  double lo =
      detail::ClampArg(min.value(), 0, std::numeric_limits<double>::max(), 0);
  double hi =
      detail::ClampArg(max.value(), 0, std::numeric_limits<double>::max(),
                       std::numeric_limits<double>::max());
  m_minScalingDistance = std::min(lo, hi);
  m_maxScalingDistance = std::max(lo, hi);
  return *this;
}

inline PoseEstimateConfig& PoseEstimateConfig::WithStdDevTagCountDivision(
    double exponent) {
  m_tagCountExponent = detail::ClampArg(exponent, 0, 10, 0.5);
  return *this;
}

inline double PoseEstimateConfig::Clamp(double value, double min, double max) {
  if (std::isnan(value)) {
    return value;
  }
  return std::max(min, std::min(max, value));
}

inline std::string PoseEstimateConfig::DescribeRejection(int flags) {
  if (flags == 0) {
    return "";
  }
  std::string out;
  for (size_t i = 0; i < detail::kRejectionFlags.size(); i++) {
    if ((flags & detail::kRejectionFlags[i]) != 0) {
      if (!out.empty()) {
        out.push_back('|');
      }
      out.append(detail::kRejectionNames[i]);
    }
  }
  return out;
}

}  // namespace limelight
