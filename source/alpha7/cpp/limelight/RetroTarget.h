// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <array>

#include "limelight/Geometry.h"
#include "limelight/LimelightTarget.h"
#include "wpi/math/geometry/Pose3d.hpp"
namespace limelight {

/**
 * A color/retroreflective target.
 */
struct RetroTarget : public LimelightTarget {
  /** Camera pose in target space [x, y, z, roll, pitch, yaw] (meters,
   *  degrees) */
  std::array<double, kPoseArrayLength> cameraPoseTargetSpace{};
  /** Target pose in camera space */
  std::array<double, kPoseArrayLength> targetPoseCameraSpace{};
  /** Target pose in robot space */
  std::array<double, kPoseArrayLength> targetPoseRobotSpace{};
  /** Robot pose in target space */
  std::array<double, kPoseArrayLength> robotPoseTargetSpace{};
  /** Robot pose in field space */
  std::array<double, kPoseArrayLength> robotPoseFieldSpace{};

  /** @return Camera pose in target space as a Pose3d */
  wpi::math::Pose3d GetCameraPoseTargetSpace() const {
    return ToPose3d(cameraPoseTargetSpace);
  }

  /** @return Target pose in camera space as a Pose3d */
  wpi::math::Pose3d GetTargetPoseCameraSpace() const {
    return ToPose3d(targetPoseCameraSpace);
  }

  /** @return Target pose in robot space as a Pose3d */
  wpi::math::Pose3d GetTargetPoseRobotSpace() const {
    return ToPose3d(targetPoseRobotSpace);
  }

  /** @return Robot pose in target space as a Pose3d */
  wpi::math::Pose3d GetRobotPoseTargetSpace() const {
    return ToPose3d(robotPoseTargetSpace);
  }

  /** @return Robot pose in field space as a Pose3d */
  wpi::math::Pose3d GetRobotPoseFieldSpace() const {
    return ToPose3d(robotPoseFieldSpace);
  }
};

}  // namespace limelight
