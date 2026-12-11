// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

package com.limelightvision;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructArrayPublisher;

final class PoseTelemetry {
  private final StructArrayPublisher<Pose2d> accepted;
  private final StructArrayPublisher<Pose2d> rejected;

  /**
   * The camera on the field: the accepted estimate composed with the camera pose in robot space.
   */
  private final StructArrayPublisher<Pose3d> cameraPoseField;

  private final StringPublisher rejectionReasons;
  private final DoubleArrayPublisher fieldAccepted;
  private final DoubleArrayPublisher fieldRejected;

  PoseTelemetry(
      NetworkTable telemetryTable,
      NetworkTable fieldTable,
      String cameraName,
      PoseEstimateType type) {
    String prefix = type.name() + "/";
    accepted = telemetryTable.getStructArrayTopic(prefix + "accepted", Pose2d.struct).publish();
    rejected = telemetryTable.getStructArrayTopic(prefix + "rejected", Pose2d.struct).publish();
    cameraPoseField =
        telemetryTable
            .getStructArrayTopic(prefix + "cameraPose_fieldspace", Pose3d.struct)
            .publish();
    rejectionReasons = telemetryTable.getStringTopic(prefix + "rejectionReasons").publish();
    fieldAccepted = fieldTable.getDoubleArrayTopic(cameraName + "-" + type.name()).publish();
    fieldRejected =
        fieldTable.getDoubleArrayTopic(cameraName + "-" + type.name() + "-rejected").publish();
  }

  void publish(PoseEstimate estimate, double[] cameraPoseRobotSpace) {
    boolean drawRejected =
        estimate.fieldedTagCount > 0
            && estimate.rejectionFlags != 0
            && (estimate.rejectionFlags & PoseEstimateConfig.REJECT_MISSING_POSE) == 0
            && Double.isFinite(estimate.pose.getX())
            && Double.isFinite(estimate.pose.getY())
            && Double.isFinite(estimate.pose.getRotation().getRadians());
    accepted.set(estimate.isValid() ? new Pose2d[] {estimate.pose} : Limelight.EMPTY_POSES);
    if (estimate.isValid() && isFinitePoseArray(cameraPoseRobotSpace)) {
      Pose3d cameraRobot = Limelight.toPose3D(cameraPoseRobotSpace);
      cameraPoseField.set(
          new Pose3d[] {
            new Pose3d(estimate.pose)
                .transformBy(
                    new Transform3d(cameraRobot.getTranslation(), cameraRobot.getRotation()))
          });
    } else {
      cameraPoseField.set(Limelight.EMPTY_POSES_3D);
    }
    rejected.set(drawRejected ? new Pose2d[] {estimate.pose} : Limelight.EMPTY_POSES);
    rejectionReasons.set(PoseEstimateConfig.describeRejection(estimate.rejectionFlags));
    fieldAccepted.set(estimate.isValid() ? Limelight.fieldPose(estimate.pose) : Limelight.EMPTY);
    fieldRejected.set(drawRejected ? Limelight.fieldPose(estimate.pose) : Limelight.EMPTY);
  }

  private static boolean isFinitePoseArray(double[] pose) {
    if (pose == null || pose.length < Limelight.POSE_ARRAY_LENGTH) {
      return false;
    }
    for (int i = 0; i < Limelight.POSE_ARRAY_LENGTH; i++) {
      if (!Double.isFinite(pose[i])) {
        return false;
      }
    }
    return true;
  }

  void clear() {
    accepted.set(Limelight.EMPTY_POSES);
    cameraPoseField.set(Limelight.EMPTY_POSES_3D);
    rejected.set(Limelight.EMPTY_POSES);
    rejectionReasons.set("");
    fieldAccepted.set(Limelight.EMPTY);
    fieldRejected.set(Limelight.EMPTY);
  }

  void unpublish() {
    accepted.close();
    cameraPoseField.close();
    rejected.close();
    rejectionReasons.close();
    fieldAccepted.close();
    fieldRejected.close();
  }
}
