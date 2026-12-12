// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "limelight/FiducialTarget.h"
#include "limelight/Geometry.h"
#include "limelight/PoseEstimateConfig.h"
#include "limelight/PoseEstimateType.h"
#include "wpi/math/geometry/Pose2d.hpp"
#include "wpi/units/length.hpp"
#include "wpi/units/time.hpp"
#include "wpi/util/array.hpp"

namespace limelight {

/**
 * A robot pose estimate with the metadata needed for pose-estimator fusion.
 */
class PoseEstimate {
 public:
  wpi::math::Pose2d pose;
  /**
   * Latency-compensated capture timestamp in the local NetworkTables timebase.
   * Pass this value directly to AddVisionMeasurement in WPILib.
   */
  wpi::units::second_t timestamp{0.0};
  /** Total latency (capture + targeting) in milliseconds */
  wpi::units::millisecond_t latency{0.0};
  /** Camera-reported botpose tag count, telemetry only */
  int reportedTagCount = 0;
  /** Number of fielded tags. Used for validity, filtering, and standard
   *  deviation scaling */
  int fieldedTagCount = 0;
  /** Max distance between contributing tags in meters */
  wpi::units::meter_t tagSpan{0.0};
  /** Average distance to contributing tags in meters */
  wpi::units::meter_t avgTagDistance{0.0};
  /** Average area of contributing tags (percentage of image) */
  double avgTagAreaPercent = 0;
  /**
   * Fusion-ready standard deviations [x meters, y meters, theta radians]. The
   * PoseEstimateConfig of this camera computes them from tag distance and tag
   * count. Pass this value as the third argument to AddVisionMeasurement.
   */
  wpi::util::array<double, 3> stdDevs{
      PoseEstimateConfig::UNTRUSTED_XY.value(),
      PoseEstimateConfig::UNTRUSTED_XY.value(),
      PoseEstimateConfig::UNTRUSTED_THETA.value()};
  /**
   * Standard deviations [x, y, z, roll, pitch, yaw] reported by the camera. The
   * camera averages them over a long window. Use them for telemetry only. Do
   * not give them to a pose estimator. Use stdDevs instead.
   */
  std::array<double, kPoseArrayLength> reportedStdDevs{};
  /** The fiducials visible in this frame */
  std::vector<FiducialTarget> rawFiducials;
  /** Which pose estimate output this is (origin + algorithm) */
  PoseEstimateType type = PoseEstimateType::MT1_WPIBLUE;
  /**
   * Frame index reported by the source camera. Resets if the camera restarts.
   */
  int64_t frameIndex = -1;
  /**
   * OR of the PoseEstimateConfig REJECT_* flags for every check this estimate
   * failed. 0 = accepted. Decode with PoseEstimateConfig::DescribeRejection.
   * The flags reflect the filter configured for the algorithm of this estimate.
   */
  int rejectionFlags = 0;

  /**
   * @return The visible fiducials that contributed to pose estimation. These
   *         have FiducialTarget::fielded set
   */
  std::vector<FiducialTarget> GetFieldedFiducials() const;

  /** @return True if this estimate was produced by the MegaTag2 algorithm */
  bool IsMT2() const {
    return type == PoseEstimateType::MT2_WPIBLUE ||
           type == PoseEstimateType::MT2_WPIRED ||
           type == PoseEstimateType::MT2_CENTERED;
  }

  /** @return True if at least one fielded tag produced this estimate and no
   *          check rejected it. This does not show current camera health. It
   *          does not show whether the frame was already read. */
  bool IsValid() const { return fieldedTagCount > 0 && rejectionFlags == 0; }

  std::string ToString() const;
};

}  // namespace limelight

#include "limelight/detail/PoseEstimateImpl.h"
