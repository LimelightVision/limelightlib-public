// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include "limelight/LimelightTarget.h"
#include "wpi/math/geometry/Pose3d.hpp"

namespace limelight {

/**
 * A color/retroreflective target.
 */
struct RetroTarget : public LimelightTarget {
  /** Camera pose in target space. */
  wpi::math::Pose3d cameraPoseTargetSpace;
  /** Target pose in camera space. */
  wpi::math::Pose3d targetPoseCameraSpace;
  /** Target pose in robot space. */
  wpi::math::Pose3d targetPoseRobotSpace;
  /** Robot pose in target space. */
  wpi::math::Pose3d robotPoseTargetSpace;
  /** Robot pose in field space. */
  wpi::math::Pose3d robotPoseFieldSpace;
};

}  // namespace limelight
