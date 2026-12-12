// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <array>
#include <cmath>
#include <span>
#include <string>
#include <vector>

#include "limelight/Geometry.h"
#include "limelight/LimelightTarget.h"
#include "wpi/math/geometry/Pose3d.hpp"
#include "wpi/units/angle.hpp"
#include "wpi/units/length.hpp"
namespace limelight {

/**
 * An AprilTag/fiducial target.
 */
struct FiducialTarget : public LimelightTarget {
  /** Fiducial/AprilTag ID */
  int fiducialId = 0;
  /** Fiducial family (e.g. "36h11") */
  std::string family;
  /** Target skew values */
  std::vector<double> skew;
  /** Pose ambiguity. Lower is better. Values above 0.7 are usually not
   *  reliable */
  double ambiguity = 0;
  /** True if this tag contributed to pose estimation. The tag matched the
   *  field map and the ID filters did not exclude it. */
  bool fielded = false;

  /** Camera pose in target space [x, y, z, roll, pitch, yaw] (meters,
   *  degrees) */
  std::array<double, kPoseArrayLength> cameraPoseTargetSpace{};
  /** Target pose in camera space */
  std::array<double, kPoseArrayLength> targetPoseCameraSpace{};
  /** Target pose in robot space */
  std::array<double, kPoseArrayLength> targetPoseRobotSpace{};
  /** Robot pose in target space */
  std::array<double, kPoseArrayLength> robotPoseTargetSpace{};
  /** Robot pose in field space (MegaTag1, this tag only) */
  std::array<double, kPoseArrayLength> robotPoseFieldSpace{};
  /** Robot pose in field space (MegaTag2, this tag only) */
  std::array<double, kPoseArrayLength> robotPoseFieldSpaceMT2{};

  /** Corner noise of this tag in pixels: the standard deviation of the
   *  frame-to-frame scatter of its corners, per axis, while the tag holds
   *  still in the image. -1 until the estimate settles. Image motion restarts
   *  it. */
  double cornerNoisePixels = -1;
  /** Number of frames behind cornerNoisePixels. 0 when there is no estimate */
  int cornerNoiseFrameCount = 0;
  /** Tilt uncertainty of this tag (one standard deviation) that the corner
   *  noise implies for the tag's size in the image. -1 degrees if unknown */
  wpi::units::degree_t tiltSigma{-1.0};

  /** @return 3D distance from the camera to this tag in meters */
  wpi::units::meter_t GetDistanceToCamera() const {
    return wpi::units::meter_t{Distance3d(targetPoseCameraSpace)};
  }

  /** @return 3D distance from the robot center to this tag in meters */
  wpi::units::meter_t GetDistanceToRobot() const {
    return wpi::units::meter_t{Distance3d(targetPoseRobotSpace)};
  }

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

  /** @return MegaTag1 robot pose in field space from this tag only, as a Pose3d
   */
  wpi::math::Pose3d GetRobotPoseFieldSpace() const {
    return ToPose3d(robotPoseFieldSpace);
  }

  /** @return MegaTag2 robot pose in field space from this tag only, as a Pose3d
   */
  wpi::math::Pose3d GetRobotPoseFieldSpaceMT2() const {
    return ToPose3d(robotPoseFieldSpaceMT2);
  }

 private:
  static double Distance3d(std::span<const double> pose) {
    if (pose.size() < 3) {
      return 0;
    }
    return std::sqrt(pose[0] * pose[0] + pose[1] * pose[1] + pose[2] * pose[2]);
  }
};

}  // namespace limelight
