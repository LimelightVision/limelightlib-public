// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

#include "limelight/PoseEstimate.h"

namespace limelight {

inline std::vector<FiducialTarget> PoseEstimate::GetFieldedFiducials() const {
  std::vector<FiducialTarget> out;
  for (const FiducialTarget& fiducial : rawFiducials) {
    if (fiducial.fielded) {
      out.push_back(fiducial);
    }
  }
  return out;
}

inline std::string PoseEstimate::ToString() const {
  std::string rejection;
  if (rejectionFlags != 0) {
    rejection =
        " REJECTED:" + PoseEstimateConfig::DescribeRejection(rejectionFlags);
  }
  constexpr const char* kFmt =
      "PoseEstimate(%.*s x=%.2f y=%.2f deg=%.1f fieldedTags=%d "
      "reportedTags=%d avgDist=%.2f ts=%.3f%s)";
  std::string_view typeName = detail::PoseEstimateTypeName(type);
  int needed = std::snprintf(
      nullptr, 0, kFmt, static_cast<int>(typeName.size()), typeName.data(),
      pose.X().value(), pose.Y().value(), pose.Rotation().Degrees().value(),
      fieldedTagCount, reportedTagCount, avgTagDistance.value(),
      timestamp.value(), rejection.c_str());
  if (needed <= 0) {
    return {};
  }
  std::string out(static_cast<size_t>(needed), '\0');
  std::snprintf(
      out.data(), out.size() + 1, kFmt, static_cast<int>(typeName.size()),
      typeName.data(), pose.X().value(), pose.Y().value(),
      pose.Rotation().Degrees().value(), fieldedTagCount, reportedTagCount,
      avgTagDistance.value(), timestamp.value(), rejection.c_str());
  return out;
}

inline void PoseEstimateConfig::ApplyTo(PoseEstimate& estimate) const {
  estimate.stdDevs = Compute(estimate);
  estimate.rejectionFlags |= Evaluate(estimate);
}

inline int PoseEstimateConfig::Evaluate(const PoseEstimate& estimate) const {
  int flags = 0;
  double maxFieldedAmbiguity = 0;
  bool nonfiniteAmbiguity = false;
  for (const FiducialTarget& fiducial : estimate.rawFiducials) {
    if (fiducial.fielded) {
      if (!std::isfinite(fiducial.ambiguity)) {
        nonfiniteAmbiguity = true;
      } else {
        maxFieldedAmbiguity = std::max(maxFieldedAmbiguity, fiducial.ambiguity);
      }
    }
  }
  int contributingTags = estimate.fieldedTagCount;

  if (contributingTags < m_minTagCount) {
    flags |= REJECT_TAG_COUNT;
  }
  if (m_maxSingleTagAmbiguity < 1.0 && contributingTags == 1) {
    if (nonfiniteAmbiguity || maxFieldedAmbiguity > m_maxSingleTagAmbiguity) {
      flags |= REJECT_AMBIGUITY;
    }
  }
  if (m_maxSingleTagDistance > 0 && contributingTags == 1 &&
      estimate.avgTagDistance.value() > m_maxSingleTagDistance) {
    flags |= REJECT_TAG_DISTANCE;
  }
  if (m_maxAvgTagDistance > 0 &&
      estimate.avgTagDistance.value() > m_maxAvgTagDistance) {
    flags |= REJECT_TAG_DISTANCE;
  }
  if (m_minAvgTagArea > 0 && (!std::isfinite(estimate.avgTagAreaPercent) ||
                              estimate.avgTagAreaPercent < m_minAvgTagArea)) {
    flags |= REJECT_TAG_AREA;
  }
  if (m_fieldLengthMeters > 0 && m_fieldWidthMeters > 0) {
    double x = estimate.pose.X().value();
    double y = estimate.pose.Y().value();
    bool outOfBounds = x < -m_fieldBoundsMarginMeters ||
                       x > m_fieldLengthMeters + m_fieldBoundsMarginMeters ||
                       y < -m_fieldBoundsMarginMeters ||
                       y > m_fieldWidthMeters + m_fieldBoundsMarginMeters;
    if (outOfBounds) {
      flags |= REJECT_FIELD_BOUNDS;
    }
  }
  return flags;
}

inline wpi::util::array<double, 3> PoseEstimateConfig::Compute(
    const PoseEstimate& estimate) const {
  double scale = 1.0;
  if (m_distanceExponent != 0) {
    if (!std::isfinite(estimate.avgTagDistance.value()) ||
        estimate.avgTagDistance.value() <= 0) {
      return {UNTRUSTED, UNTRUSTED, UNTRUSTED};
    }
    double distance = Clamp(estimate.avgTagDistance.value(),
                            m_minScalingDistance, m_maxScalingDistance);
    scale *= std::pow(distance, m_distanceExponent);
  }
  if (m_tagCountExponent != 0 && estimate.fieldedTagCount > 1) {
    scale /= std::pow(estimate.fieldedTagCount, m_tagCountExponent);
  }
  double xy = Clamp(m_xyStdDev * scale, m_minXYStdDev, m_maxXYStdDev);
  double theta =
      m_thetaStdDev >= UNTRUSTED
          ? UNTRUSTED
          : Clamp(m_thetaStdDev * scale, m_minThetaStdDev, m_maxThetaStdDev);
  return {xy, xy, theta};
}

}  // namespace limelight
