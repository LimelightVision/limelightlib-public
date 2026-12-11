// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "limelight/Timebase.h"
#include "limelight/sim/LimelightSim.h"
#include "limelight/sim/detail/MsgPackWriter.h"
#include "limelight/sim/detail/SimCamera.h"
#include "limelight/sim/detail/SimFieldGeometry.h"
#include "limelight/sim/detail/SimFieldMap.h"
#include "limelight/sim/detail/SimPipeline.h"
#include "wpi/math/geometry/Rotation3d.hpp"
#include "wpi/math/geometry/Transform3d.hpp"
#include "wpi/math/geometry/Translation3d.hpp"
#include "wpi/math/linalg/EigenCore.hpp"
#include "wpi/nt/DoubleArrayTopic.hpp"
#include "wpi/nt/IntegerArrayTopic.hpp"
#include "wpi/nt/IntegerTopic.hpp"
#include "wpi/nt/NetworkTable.hpp"
#include "wpi/nt/NetworkTableInstance.hpp"
#include "wpi/nt/RawTopic.hpp"
#include "wpi/nt/StructArrayTopic.hpp"
#include "wpi/nt/StructTopic.hpp"
#include "wpi/nt/ntcore_cpp.hpp"
#include "wpi/system/Errors.hpp"

namespace limelight::sim {

struct LimelightSim::Impl {
  static constexpr double kTagHalfSizeFallback = 0.1651 / 2.0;
  static constexpr double kAmbiguityGain = 0.35;
  static constexpr double kFlipThreshold = 0.2;
  static constexpr int kFlipHoldMinFrames = 5;
  static constexpr int kFlipHoldMaxFrames = 25;
  static constexpr double kAngleNoisePerPixel = 0.05;
  static constexpr double kRangeGain = std::numbers::sqrt2;
  static constexpr double kMt2NoiseFactor = 0.5;
  static constexpr double kPoseHistoryWindowSeconds = 0.5;
  static constexpr size_t kMaxPoseHistory = 100;
  static constexpr double kWheelRayStartMeters = 0.0508;
  static constexpr double kWheelSpawnRayStartMeters = 0.35;
  static constexpr double kTeleportThresholdMeters = 0.25;
  static constexpr double kRadToDeg = 180.0 / std::numbers::pi;
  static constexpr double kDegToRad = std::numbers::pi / 180.0;

  struct PoseSample {
    double timeSeconds = 0.0;
    wpi::math::Pose3d pose;
  };

  struct FlipState {
    bool flipped = false;
    int64_t nextDrawFrame = 0;
  };

  struct Observation {
    detail::SimTag tag;
    wpi::math::Pose3d tagCamera;
    wpi::math::Pose3d tagRobot;
    wpi::math::Pose3d robotFieldMt1;
    wpi::math::Pose3d robotFieldMt2;
    std::array<std::array<double, 2>, 4> corners{};
    double tx = 0.0;
    double ty = 0.0;
    double txnc = 0.0;
    double tync = 0.0;
    double area = 0.0;
    double distance = 0.0;
    double ambiguity = 0.0;
    double sizePixels = 0.0;
    wpi::math::Translation3d poiTag;
    double poiDistance = 0.0;
    bool flipped = false;
    wpi::math::Pose3d tagCameraEstimate;
    wpi::math::Pose3d cameraTagEstimate;
    wpi::math::Pose3d tagRobotEstimate;
    wpi::math::Pose3d robotTagEstimate;
  };

  struct Frame {
    wpi::math::Pose3d robotPoseBlue;
    wpi::math::Pose3d cameraPoseRobot;
    int pipelineIndex = 0;
    std::string pipelineType;
    bool sendCorners = false;
    std::array<double, 4> crosshairs{0.0, 0.0, 0.0, 0.0};
    double captureLatencyMs = 0.0;
    double targetingLatencyMs = 0.0;
    bool priorityMissing = false;
    std::vector<Observation> observations;
    wpi::math::Pose3d mt1PoseBlue;
    wpi::math::Pose3d mt2PoseBlue;
    std::array<double, 6> mt1StdDevs{};
    std::array<double, 6> mt2StdDevs{};
    double avgDistance = 0.0;
    double avgArea = 0.0;
    double span = 0.0;

    std::vector<int> VisibleIds() const {
      std::vector<int> ids;
      ids.reserve(observations.size());
      for (const Observation& o : observations) {
        ids.push_back(o.tag.id);
      }
      return ids;
    }
  };

  Impl(std::string_view name, const Hardware& hardware)
      : m_name(name.empty() ? "limelight" : name),
        m_hardware(hardware),
        m_cameraModel(hardware),
        m_random(std::random_device{}()),
        m_frameRateHz(hardware.GetFrameRate().value()) {
    wpi::nt::NetworkTableInstance instance =
        wpi::nt::NetworkTableInstance::GetDefault();
    m_table = instance.GetTable(m_name);
    m_sharedTable = instance.GetTable("limelightshared");
    wpi::nt::PubSubOptions sendAll;
    sendAll.sendAll = true;
    m_resultsPublisher =
        m_table->GetRawTopic("results_msgpack").Publish("msgpack", sendAll);
    m_protocolPublisher = m_table->GetIntegerTopic("protover").Publish();
    m_protocolPublisher.Set(Limelight::SUPPORTED_PROTOCOL_VERSION);
    m_payloadsPublisher = m_table->GetDoubleArrayTopic("payloads").Publish();
    m_codePipelineEnabledPublisher =
        m_table->GetIntegerTopic("getcodepipeline_enabled").Publish();
  }

  void Update(const wpi::math::Pose2d& robotPose) {
    RefreshFieldMap();
    Update(GroundContact(robotPose));
  }

  void Update(const wpi::math::Pose3d& robotPose) {
    int64_t nowTicks = wpi::nt::Now();
    double nowSeconds = static_cast<double>(nowTicks) / NT_TICKS_PER_SECOND;
    if (nowSeconds < m_lastFrameSeconds) {
      m_lastFrameSeconds = -std::numeric_limits<double>::infinity();
      m_disconnectedUntilSeconds = -std::numeric_limits<double>::infinity();
      m_poseHistory.clear();
    }
    RecordPoseSample(nowSeconds, robotPose);
    int throttle = static_cast<int>(
        std::max(0.0, m_table->GetEntry("throttle_set").GetDouble(0.0)));
    double period =
        static_cast<double>(throttle + 1) / std::max(1.0, m_frameRateHz);
    if (nowSeconds - m_lastFrameSeconds < period) {
      return;
    }
    double dt = std::isfinite(m_lastFrameSeconds)
                    ? (nowSeconds - m_lastFrameSeconds)
                    : period;
    m_lastFrameSeconds = nowSeconds;
    if (nowSeconds < m_disconnectedUntilSeconds) {
      return;
    }
    if (m_disconnectsPerSecond > 0.0 &&
        NextDouble() < 1.0 - std::exp(-m_disconnectsPerSecond * dt)) {
      m_disconnectedUntilSeconds = nowSeconds + m_reconnectSeconds;
      return;
    }
    ++m_frameIndex;

    RefreshFieldMap();
    wpi::math::Pose3d cameraRobot = CurrentCameraPose();
    detail::SimPipeline pipeline = CurrentPipeline();
    int pipelineIndex = static_cast<int>(
        std::clamp(m_table->GetEntry("pipeline").GetDouble(0.0), 0.0, 9.0));

    Frame frame;
    frame.captureLatencyMs =
        Uniform(m_captureLatencyMinMs, m_captureLatencyMaxMs);
    frame.targetingLatencyMs =
        Uniform(m_targetingLatencyMinMs, m_targetingLatencyMaxMs);
    double captureSeconds =
        nowSeconds -
        (frame.captureLatencyMs + frame.targetingLatencyMs) / 1000.0;
    frame.robotPoseBlue = SamplePoseAt(captureSeconds, robotPose);
    frame.cameraPoseRobot = cameraRobot;
    frame.pipelineIndex = pipelineIndex;
    frame.pipelineType = pipeline.type;
    frame.sendCorners = pipeline.sendCorners;
    frame.crosshairs = {pipeline.crossAx, pipeline.crossAy, pipeline.crossBx,
                        pipeline.crossBy};

    if (m_fieldMap && pipeline.IsAprilTag()) {
      Observe(frame, pipeline);
    }
    m_visibleTagIds = frame.VisibleIds();

    if (m_visualization) {
      PublishVisualization(frame);
    }
    std::vector<uint8_t> envelope = Encode(frame, nowSeconds);
    m_resultsPublisher.Set(envelope, nowTicks);
    std::array<double, 2> payloads{0.0, static_cast<double>(envelope.size())};
    m_payloadsPublisher.Set(payloads);
    m_codePipelineEnabledPublisher.Set(m_overrideActive ? 1 : 0);
    PublishClassic(frame, pipeline);
  }

  wpi::math::Pose3d GroundContact(const wpi::math::Pose2d& robotPose) {
    if (m_wheelbaseMeters <= 0.0 || m_trackWidthMeters <= 0.0 || !m_fieldMap ||
        m_fieldMap->geometry.meshes.empty()) {
      return wpi::math::Pose3d{robotPose};
    }
    bool resetRayStart = std::isnan(m_lastGroundX) ||
                         std::hypot(robotPose.X().value() - m_lastGroundX,
                                    robotPose.Y().value() - m_lastGroundY) >
                             kTeleportThresholdMeters;
    m_lastGroundX = robotPose.X().value();
    m_lastGroundY = robotPose.Y().value();
    wpi::math::Pose3d center = BlueToCenter(wpi::math::Pose3d{robotPose});
    double yaw = robotPose.Rotation().Radians().value();
    double cosYaw = std::cos(yaw);
    double sinYaw = std::sin(yaw);
    double halfL = m_wheelbaseMeters / 2.0;
    double halfW = m_trackWidthMeters / 2.0;
    const std::array<std::array<double, 2>, 4> wheels{
        {{halfL, halfW}, {halfL, -halfW}, {-halfL, halfW}, {-halfL, -halfW}}};
    for (size_t i = 0; i < 4; ++i) {
      double fx =
          center.X().value() + wheels[i][0] * cosYaw - wheels[i][1] * sinYaw;
      double fy =
          center.Y().value() + wheels[i][0] * sinYaw + wheels[i][1] * cosYaw;
      double fromZ = resetRayStart ? kWheelSpawnRayStartMeters
                                   : m_wheelHeights[i] + kWheelRayStartMeters;
      m_wheelHeights[i] = m_fieldMap->geometry.GroundHeight(fx, fy, fromZ);
    }
    double a = (m_wheelHeights[0] + m_wheelHeights[1] - m_wheelHeights[2] -
                m_wheelHeights[3]) /
               (4.0 * halfL);
    double b = (m_wheelHeights[0] + m_wheelHeights[2] - m_wheelHeights[1] -
                m_wheelHeights[3]) /
               (4.0 * halfW);
    double c = (m_wheelHeights[0] + m_wheelHeights[1] + m_wheelHeights[2] +
                m_wheelHeights[3]) /
               4.0;
    wpi::math::Rotation3d tilt{wpi::units::radian_t{std::atan(b)},
                               wpi::units::radian_t{-std::atan(a)},
                               wpi::units::radian_t{0.0}};
    return wpi::math::Pose3d{
        wpi::math::Translation3d{robotPose.X(), robotPose.Y(),
                                 wpi::units::meter_t{c}},
        tilt.RotateBy(wpi::math::Rotation3d{wpi::units::radian_t{0.0},
                                            wpi::units::radian_t{0.0},
                                            wpi::units::radian_t{yaw}})};
  }

  void RecordPoseSample(double timeSeconds, const wpi::math::Pose3d& pose) {
    if (!m_poseHistory.empty() &&
        timeSeconds < m_poseHistory.back().timeSeconds) {
      m_poseHistory.clear();
    }
    m_poseHistory.push_back(PoseSample{timeSeconds, pose});
    double cutoff = timeSeconds - kPoseHistoryWindowSeconds;
    while (
        m_poseHistory.size() > kMaxPoseHistory ||
        (m_poseHistory.size() > 2 && m_poseHistory[1].timeSeconds < cutoff)) {
      m_poseHistory.erase(m_poseHistory.begin());
    }
  }

  static wpi::math::Pose3d InterpolatePose(const wpi::math::Pose3d& before,
                                           const wpi::math::Pose3d& after,
                                           double t) {
    wpi::math::Translation3d trans{before.X() + (after.X() - before.X()) * t,
                                   before.Y() + (after.Y() - before.Y()) * t,
                                   before.Z() + (after.Z() - before.Z()) * t};
    wpi::math::Rotation3d rot =
        before.Rotation().Interpolate(after.Rotation(), t);
    return wpi::math::Pose3d{trans, rot};
  }

  wpi::math::Pose3d SamplePoseAt(double targetSeconds,
                                 const wpi::math::Pose3d& fallback) const {
    if (m_poseHistory.empty()) {
      return fallback;
    }
    if (targetSeconds <= m_poseHistory.front().timeSeconds) {
      return m_poseHistory.front().pose;
    }
    if (targetSeconds >= m_poseHistory.back().timeSeconds) {
      return m_poseHistory.back().pose;
    }
    for (size_t i = m_poseHistory.size() - 1; i > 0; --i) {
      const PoseSample& after = m_poseHistory[i];
      const PoseSample& before = m_poseHistory[i - 1];
      if (targetSeconds >= before.timeSeconds) {
        double span = after.timeSeconds - before.timeSeconds;
        if (span <= 1e-12) {
          return after.pose;
        }
        return InterpolatePose(before.pose, after.pose,
                               (targetSeconds - before.timeSeconds) / span);
      }
    }
    return fallback;
  }

  void RefreshFieldMap() {
    std::string shared = m_sharedTable->GetEntry("map_set").GetString("");
    if (!shared.empty()) {
      if (shared != m_lastSharedMapRaw) {
        m_lastSharedMapRaw = shared;
        std::shared_ptr<const detail::SimFieldMap> parsed =
            ParseFieldMap(shared, "shared map");
        if (parsed) {
          m_fieldMap = parsed;
          m_sharedMapActive = true;
          m_sharedMapState = "active";
        } else {
          m_sharedMapActive = false;
          m_sharedMapState = "parseError";
        }
      }
      return;
    }
    if (!m_lastSharedMapRaw.empty()) {
      m_lastSharedMapRaw.clear();
      m_sharedMapActive = false;
      m_sharedMapState = "off";
      m_fieldMap = m_explicitFieldMap;
    }
    if (!m_fieldMap && !m_warnedNoMap) {
      m_warnedNoMap = true;
      WPILIB_ReportWarning(
          "LimelightSim - {}: no field map. Publish one with "
          "Limelight::SetSharedMap or call SetFieldMap. The sim will see no "
          "tags until then.",
          m_name);
    }
  }

  std::shared_ptr<const detail::SimFieldMap> ParseFieldMap(
      std::string_view contents, std::string_view source) const {
    try {
      auto parsed = std::make_shared<detail::SimFieldMap>(
          detail::SimFieldMap::Parse(contents));
      for (const std::string& warning : parsed->geometry.warnings) {
        WPILIB_ReportWarning("LimelightSim - {}: field mesh in the {}: {}",
                             m_name, source, warning);
      }
      for (const std::string& problem :
           parsed->geometry.TagsHiddenByMeshes(parsed->tags)) {
        WPILIB_ReportWarning("LimelightSim - {}: field mesh in the {}: {}",
                             m_name, source, problem);
      }
      return parsed;
    } catch (const std::exception& ex) {
      WPILIB_ReportWarning("LimelightSim - {}: could not parse the {}: {}",
                           m_name, source, ex.what());
      return nullptr;
    }
  }

  wpi::math::Pose3d CurrentCameraPose() {
    std::vector<double> published =
        m_table->GetEntry("camerapose_robotspace_set").GetDoubleArray({});
    bool allZero =
        std::ranges::all_of(published, [](double v) { return v == 0.0; });
    if (published.size() >= 6 && !allZero) {
      return wpi::math::Pose3d{
          wpi::math::Translation3d{wpi::units::meter_t{published[0]},
                                   wpi::units::meter_t{published[1]},
                                   wpi::units::meter_t{published[2]}},
          wpi::math::Rotation3d{wpi::units::degree_t{published[3]},
                                wpi::units::degree_t{published[4]},
                                wpi::units::degree_t{published[5]}}};
    }
    if (m_cameraPoseRobotSpace.has_value()) {
      return *m_cameraPoseRobotSpace;
    }
    if (!m_warnedNoCameraPose) {
      m_warnedNoCameraPose = true;
      WPILIB_ReportWarning(
          "LimelightSim - {}: no camera pose. Pass one to the Limelight "
          "constructor or call SetCameraPose. Using the robot center.",
          m_name);
    }
    return wpi::math::Pose3d{};
  }

  detail::SimPipeline CurrentPipeline() {
    bool enabled =
        m_table->GetEntry("codepipeline_enable_set").GetInteger(0) != 0;
    if (enabled) {
      std::string overrideRaw =
          m_table->GetEntry("codepipeline_set").GetString("");
      if (overrideRaw.empty()) {
        m_overrideActive = false;
        m_overrideState = "noString";
      } else {
        if (overrideRaw != m_lastOverrideRaw) {
          m_lastOverrideRaw = overrideRaw;
          detail::SimPipeline parsed;
          if (detail::SimPipeline::TryParse(overrideRaw, parsed)) {
            m_cachedOverridePipeline = std::move(parsed);
            m_overrideParseError = false;
          } else {
            m_cachedOverridePipeline.reset();
            m_overrideParseError = true;
          }
        }
        if (m_overrideParseError) {
          m_overrideActive = false;
          m_overrideState = "parseError";
        } else {
          m_overrideActive = true;
          m_overrideState = "active";
          return *m_cachedOverridePipeline;
        }
      }
    } else {
      m_overrideActive = false;
      m_overrideState = "off";
    }
    int index = static_cast<int>(
        std::clamp(m_table->GetEntry("pipeline").GetDouble(0.0), 0.0, 9.0));
    auto it = m_pipelines.find(index);
    return it != m_pipelines.end() ? it->second
                                   : detail::SimPipeline::DefaultAprilTag();
  }

  std::vector<double> PublishedRobotOrientation() const {
    bool ignoreShared =
        m_table->GetEntry("robot_orientation_ignoreshared_set").GetInteger(0) !=
        0;
    std::vector<double> own =
        m_table->GetEntry("robot_orientation_set").GetDoubleArray({});
    if (ignoreShared) {
      return own;
    }
    std::vector<double> shared =
        m_sharedTable->GetEntry("robot_orientation_set").GetDoubleArray({});
    return !shared.empty() ? shared : own;
  }

  void Observe(Frame& frame, const detail::SimPipeline& pipeline) {
    wpi::math::Pose3d robotCenter = BlueToCenter(frame.robotPoseBlue);
    wpi::math::Transform3d robotToCamera{frame.cameraPoseRobot.Translation(),
                                         frame.cameraPoseRobot.Rotation()};
    wpi::math::Pose3d cameraCenter = robotCenter.TransformBy(robotToCamera);
    std::vector<double> idFilterOverride =
        m_table->GetEntry("fiducial_id_filters_set").GetDoubleArray({});
    std::vector<double> poiOverride =
        m_table->GetEntry("fiducial_offset_set").GetDoubleArray({});
    std::array<std::array<double, 2>, 4> cropQuad = CropQuad(pipeline);

    for (const detail::SimTag& tag : m_fieldMap->tags) {
      bool allowed = !idFilterOverride.empty()
                         ? AllowedByOverride(idFilterOverride, tag.id)
                         : pipeline.AllowsId(tag.id);
      if (!allowed) {
        continue;
      }
      wpi::math::Pose3d tagCamera =
          tag.poseFieldCenter.RelativeTo(cameraCenter);
      double distance = tagCamera.Translation().Norm().value();
      if (tagCamera.X().value() <= 0.05 || distance > m_maxRangeMeters) {
        continue;
      }
      wpi::math::Translation3d normal =
          wpi::math::Translation3d{wpi::units::meter_t{1.0},
                                   wpi::units::meter_t{0.0},
                                   wpi::units::meter_t{0.0}}
              .RotateBy(tag.poseFieldCenter.Rotation());
      wpi::math::Translation3d toCamera =
          cameraCenter.Translation() - tag.poseFieldCenter.Translation();
      double cosine = (normal.X().value() * toCamera.X().value() +
                       normal.Y().value() * toCamera.Y().value() +
                       normal.Z().value() * toCamera.Z().value()) /
                      toCamera.Norm().value();
      double viewAngle = std::acos(std::clamp(cosine, -1.0, 1.0)) * kRadToDeg;
      if (cosine <= 0.0 || viewAngle > m_maxViewAngleDegrees) {
        continue;
      }
      double half =
          tag.sizeMeters > 0.0 ? tag.sizeMeters / 2.0 : kTagHalfSizeFallback;
      std::array<wpi::math::Translation3d, 4> worldCorners =
          detail::SimFieldGeometry::TagCorners(tag, half);
      if (BlockedByStructures(cameraCenter, worldCorners)) {
        continue;
      }
      std::array<std::array<double, 2>, 4> corners{};
      bool visible = true;
      for (size_t i = 0; i < 4 && visible; ++i) {
        wpi::math::Pose3d cornerField{worldCorners[i], wpi::math::Rotation3d{}};
        std::optional<std::array<double, 2>> pixel = m_cameraModel.Project(
            cornerField.RelativeTo(cameraCenter).Translation());
        visible = pixel.has_value() &&
                  m_cameraModel.Inside(*pixel, -1.0, 1.0, -1.0, 1.0) &&
                  InsideQuad(*pixel, cropQuad);
        if (visible) {
          corners[i] = *pixel;
        }
      }
      if (!visible) {
        continue;
      }
      Observation o;
      o.tag = tag;
      o.tagCamera = tagCamera;
      o.tagRobot = tag.poseFieldCenter.RelativeTo(robotCenter);
      o.corners = corners;
      o.distance = distance;
      o.poiTag = PointOfInterest(pipeline, tag, poiOverride);
      wpi::math::Translation3d poiCamera =
          tagCamera.Translation() + o.poiTag.RotateBy(tagCamera.Rotation());
      o.poiDistance = poiCamera.Norm().value();
      o.txnc = m_cameraModel.TxDegrees(poiCamera) +
               Gaussian(kAngleNoisePerPixel * m_pixelNoiseSigma);
      o.tync = m_cameraModel.TyDegrees(poiCamera) +
               Gaussian(kAngleNoisePerPixel * m_pixelNoiseSigma);
      o.area = m_cameraModel.AreaPercent(corners);
      std::array<double, 2> crossDegrees =
          CrosshairOffsetDegrees(pipeline, o.area / 100.0);
      o.tx = o.txnc - crossDegrees[0];
      o.ty = o.tync - crossDegrees[1];
      o.sizePixels = MeanSidePixels(corners);
      frame.observations.push_back(std::move(o));
    }
    if (frame.observations.empty()) {
      return;
    }
    SortTargets(frame, pipeline.sortMode);
    EstimatePoses(frame, robotCenter, robotToCamera);
  }

  void SortTargets(Frame& frame, int sortMode) const {
    auto& targets = frame.observations;
    std::stable_sort(targets.begin(), targets.end(),
                     [sortMode](const Observation& a, const Observation& b) {
                       switch (sortMode) {
                         case 1:
                           return a.area < b.area;
                         case 2:
                           return -a.ty < -b.ty;
                         case 3:
                           return a.ty < b.ty;
                         case 4:
                           return -a.tx < -b.tx;
                         case 5:
                           return a.tx < b.tx;
                         case 6:
                           return std::hypot(a.tx, a.ty) <
                                  std::hypot(b.tx, b.ty);
                         default:
                           return -a.area < -b.area;
                       }
                     });
    int priorityId =
        static_cast<int>(m_table->GetEntry("priorityid").GetDouble(-1.0));
    if (priorityId >= 0) {
      bool found = false;
      for (size_t i = 0; i < targets.size(); ++i) {
        if (targets[i].tag.id == priorityId) {
          Observation priority = std::move(targets[i]);
          targets.erase(targets.begin() + static_cast<std::ptrdiff_t>(i));
          targets.insert(targets.begin(), std::move(priority));
          found = true;
          break;
        }
      }
      frame.priorityMissing = !found;
    }
  }

  std::array<std::array<double, 2>, 4> CropQuad(
      const detail::SimPipeline& pipeline) const {
    double xMin = ClampUnit(std::min(pipeline.cropXMin, pipeline.cropXMax));
    double xMax = ClampUnit(std::max(pipeline.cropXMin, pipeline.cropXMax));
    double yMin = ClampUnit(std::min(pipeline.cropYMin, pipeline.cropYMax));
    double yMax = ClampUnit(std::max(pipeline.cropYMin, pipeline.cropYMax));
    std::vector<double> crop = m_table->GetEntry("crop").GetDoubleArray({});
    if (crop.size() >= 4 && !IsZero(crop)) {
      xMin = ClampUnit(std::min(crop[0], crop[1]));
      xMax = ClampUnit(std::max(crop[0], crop[1]));
      yMin = ClampUnit(std::min(crop[2], crop[3]));
      yMax = ClampUnit(std::max(crop[2], crop[3]));
    }
    double perspectiveH = pipeline.perspectiveH;
    double perspectiveV = pipeline.perspectiveV;
    if (perspectiveH == 0.0 && perspectiveV == 0.0) {
      std::vector<double> keystone =
          m_table->GetEntry("keystone_set").GetDoubleArray({});
      if (keystone.size() == 2 && !IsZero(keystone)) {
        perspectiveH = keystone[0];
        perspectiveV = keystone[1];
      }
    }
    perspectiveH = std::clamp(perspectiveH, -0.95, 0.95);
    perspectiveV = std::clamp(perspectiveV, -0.95, 0.95);

    double left = (xMin + 1.0) / 2.0 * m_cameraModel.width;
    double right = (xMax + 1.0) / 2.0 * m_cameraModel.width;
    double top = (1.0 - (yMax + 1.0) / 2.0) * m_cameraModel.height;
    double bottom = (1.0 - (yMin + 1.0) / 2.0) * m_cameraModel.height;
    double w = right - left;
    double h = bottom - top;
    std::array<std::array<double, 2>, 4> quad{
        {{left, top}, {right, top}, {right, bottom}, {left, bottom}}};
    if (perspectiveH > 0.001) {
      quad[1][1] += perspectiveH * h * 0.5;
      quad[2][1] -= perspectiveH * h * 0.5;
    } else if (perspectiveH < -0.001) {
      quad[0][1] += -perspectiveH * h * 0.5;
      quad[3][1] -= -perspectiveH * h * 0.5;
    }
    if (perspectiveV > 0.001) {
      quad[3][0] += perspectiveV * w * 0.5;
      quad[2][0] -= perspectiveV * w * 0.5;
    } else if (perspectiveV < -0.001) {
      quad[0][0] += -perspectiveV * w * 0.5;
      quad[1][0] -= -perspectiveV * w * 0.5;
    }
    return quad;
  }

  static double ClampUnit(double value) { return std::clamp(value, -1.0, 1.0); }

  static bool InsideQuad(const std::array<double, 2>& p,
                         const std::array<std::array<double, 2>, 4>& quad) {
    for (size_t i = 0; i < 4; ++i) {
      const auto& a = quad[i];
      const auto& b = quad[(i + 1) % 4];
      double cross =
          (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
      if (cross < 0.0) {
        return false;
      }
    }
    return true;
  }

  std::array<double, 2> CrosshairOffsetDegrees(
      const detail::SimPipeline& pipeline, double normalizedArea) const {
    std::array<double, 2> cross = pipeline.Crosshair(normalizedArea);
    if (cross[0] == 0.0 && cross[1] == 0.0) {
      return {0.0, 0.0};
    }
    std::array<double, 2> crossPixel =
        m_cameraModel.NormalizedToPixel(cross[0], cross[1]);
    std::array<double, 2> centerPixel =
        m_cameraModel.NormalizedToPixel(0.0, 0.0);
    std::array<double, 2> atCross =
        m_cameraModel.PixelToDegrees(crossPixel[0], crossPixel[1]);
    std::array<double, 2> atCenter =
        m_cameraModel.PixelToDegrees(centerPixel[0], centerPixel[1]);
    return {atCross[0] - atCenter[0], atCross[1] - atCenter[1]};
  }

  bool BlockedByStructures(
      const wpi::math::Pose3d& cameraCenter,
      const std::array<wpi::math::Translation3d, 4>& worldCorners) const {
    if (!m_fieldMap || m_fieldMap->geometry.meshes.empty()) {
      return false;
    }
    for (const wpi::math::Translation3d& corner : worldCorners) {
      if (m_fieldMap->geometry.Blocks(cameraCenter.Translation(), corner)) {
        return true;
      }
    }
    return false;
  }

  static wpi::math::Translation3d PointOfInterest(
      const detail::SimPipeline& pipeline, const detail::SimTag& tag,
      std::span<const double> overridePoi) {
    if (!IsZero(pipeline.poi)) {
      return wpi::math::Translation3d{wpi::units::meter_t{pipeline.poi[0]},
                                      wpi::units::meter_t{pipeline.poi[1]},
                                      wpi::units::meter_t{pipeline.poi[2]}};
    }
    if (overridePoi.size() == 3 && !IsZero(overridePoi)) {
      return wpi::math::Translation3d{wpi::units::meter_t{overridePoi[0]},
                                      wpi::units::meter_t{overridePoi[1]},
                                      wpi::units::meter_t{overridePoi[2]}};
    }
    if (pipeline.useMapPoi && tag.poi.size() == 3) {
      return wpi::math::Translation3d{wpi::units::meter_t{tag.poi[0]},
                                      wpi::units::meter_t{tag.poi[1]},
                                      wpi::units::meter_t{tag.poi[2]}};
    }
    return wpi::math::Translation3d{};
  }

  static bool IsZero(std::span<const double> values) {
    return std::ranges::all_of(values, [](double v) { return v == 0.0; });
  }

  void EstimatePoses(Frame& frame, const wpi::math::Pose3d& robotCenter,
                     const wpi::math::Transform3d& robotToCamera) {
    size_t count = frame.observations.size();
    double sumDistance = 0.0;
    double sumArea = 0.0;
    for (const Observation& o : frame.observations) {
      sumDistance += o.distance;
      sumArea += o.area;
    }
    frame.avgDistance = sumDistance / static_cast<double>(count);
    frame.avgArea = sumArea / static_cast<double>(count);
    frame.span = 0.0;
    for (const Observation& a : frame.observations) {
      for (const Observation& b : frame.observations) {
        frame.span = std::max(frame.span,
                              a.tag.poseFieldCenter.Translation()
                                  .Distance(b.tag.poseFieldCenter.Translation())
                                  .value());
      }
    }

    double focal = m_cameraModel.FocalLengthPixels();
    double sumXy = 0.0;
    double sumYaw = 0.0;
    for (Observation& o : frame.observations) {
      double angular = m_pixelNoiseSigma / focal;
      double lateral = o.distance * angular;
      double range = kRangeGain * o.distance * m_pixelNoiseSigma /
                     std::max(1.0, o.sizePixels);
      double yaw = 2.0 * m_pixelNoiseSigma / std::max(1.0, o.sizePixels);
      sumXy += std::hypot(lateral, range) / std::numbers::sqrt2;
      sumYaw += yaw;
      o.ambiguity = AmbiguityOf(o);
      o.flipped = GetFlipState(o);
      wpi::math::Pose3d base = o.flipped ? MirroredTagCamera(o) : o.tagCamera;
      double roll = m_pixelNoiseSigma / std::max(1.0, o.sizePixels);
      o.tagCameraEstimate = wpi::math::Pose3d{
          base.Translation() +
              wpi::math::Translation3d{wpi::units::meter_t{Gaussian(range)},
                                       wpi::units::meter_t{Gaussian(lateral)},
                                       wpi::units::meter_t{Gaussian(lateral)}},
          base.Rotation().RotateBy(
              wpi::math::Rotation3d{wpi::units::radian_t{Gaussian(roll)},
                                    wpi::units::radian_t{Gaussian(yaw)},
                                    wpi::units::radian_t{Gaussian(yaw)}})};
      o.cameraTagEstimate = wpi::math::Pose3d{}.RelativeTo(o.tagCameraEstimate);
      o.tagRobotEstimate = wpi::math::Pose3d{robotToCamera.Translation(),
                                             robotToCamera.Rotation()}
                               .TransformBy(wpi::math::Transform3d{
                                   o.tagCameraEstimate.Translation(),
                                   o.tagCameraEstimate.Rotation()});
      o.robotTagEstimate = wpi::math::Pose3d{}.RelativeTo(o.tagRobotEstimate);
      o.robotFieldMt1 =
          o.tag.poseFieldCenter.TransformBy(wpi::math::Transform3d{
              o.tagRobotEstimate.Translation(), o.tagRobotEstimate.Rotation()}
                                                .Inverse());
    }

    double countD = static_cast<double>(count);
    double rootCount = std::sqrt(countD);
    double mt1Xy = sumXy / countD / rootCount;
    double mt1Yaw = (sumYaw / countD / rootCount) * kRadToDeg;
    double mt2Xy = mt1Xy * kMt2NoiseFactor;
    frame.mt1StdDevs = {mt1Xy,        mt1Xy,        mt1Xy / 2.0,
                        mt1Yaw / 2.0, mt1Yaw / 2.0, mt1Yaw};
    frame.mt2StdDevs = {mt2Xy, mt2Xy, mt2Xy / 2.0, 0.1, 0.1, 0.1};

    wpi::math::Pose3d mt1Center = count == 1
                                      ? frame.observations[0].robotFieldMt1
                                      : Noisy(robotCenter, mt1Xy, mt1Yaw);

    std::vector<double> orient = PublishedRobotOrientation();
    double publishedYaw = orient.size() > 0 ? orient[0] : 0.0;
    double publishedPitch = orient.size() > 2 ? orient[2] : 0.0;
    double publishedRoll = orient.size() > 4 ? orient[4] : 0.0;
    wpi::math::Rotation3d publishedRotation{
        wpi::units::degree_t{publishedRoll},
        wpi::units::degree_t{publishedPitch},
        wpi::units::degree_t{publishedYaw}};
    wpi::math::Translation3d mt2Sum;
    for (Observation& o : frame.observations) {
      wpi::math::Translation3d tagFromRobot =
          o.tagRobot.Translation().RotateBy(publishedRotation);
      wpi::math::Translation3d tagRobotPos =
          o.tag.poseFieldCenter.Translation() - tagFromRobot;
      o.robotFieldMt2 = wpi::math::Pose3d{
          wpi::math::Translation3d{tagRobotPos.X(), tagRobotPos.Y(),
                                   robotCenter.Z()},
          publishedRotation};
      mt2Sum = mt2Sum + tagRobotPos;
    }
    wpi::math::Translation3d mt2Position{
        wpi::units::meter_t{mt2Sum.X().value() / countD},
        wpi::units::meter_t{mt2Sum.Y().value() / countD}, robotCenter.Z()};
    wpi::math::Pose3d mt2Center{
        Noisy(wpi::math::Pose3d{mt2Position, publishedRotation}, mt2Xy, 0.0)
            .Translation(),
        publishedRotation};
    frame.mt1PoseBlue = CenterToBlue(mt1Center);
    frame.mt2PoseBlue = CenterToBlue(mt2Center);
  }

  bool GetFlipState(const Observation& o) {
    auto it = m_flipStates.find(o.tag.id);
    if (it == m_flipStates.end() || m_frameIndex >= it->second.nextDrawFrame) {
      bool flipped = NextDouble() < FlipProbability(o.ambiguity);
      std::uniform_int_distribution<int> holdDist{kFlipHoldMinFrames,
                                                  kFlipHoldMaxFrames};
      int64_t hold = holdDist(m_random);
      it = m_flipStates
               .insert_or_assign(o.tag.id,
                                 FlipState{flipped, m_frameIndex + hold})
               .first;
    }
    return it->second.flipped;
  }

  double AmbiguityOf(const Observation& o) const {
    if (m_pixelNoiseSigma <= 0.0) {
      return 0.0;
    }
    double cue = EdgeAsymmetryPixels(o.corners);
    return std::min(1.0,
                    kAmbiguityGain * m_pixelNoiseSigma / std::max(cue, 1e-6));
  }

  static double EdgeAsymmetryPixels(
      const std::array<std::array<double, 2>, 4>& c) {
    double top = std::hypot(c[3][0] - c[2][0], c[3][1] - c[2][1]);
    double bottom = std::hypot(c[0][0] - c[1][0], c[0][1] - c[1][1]);
    double left = std::hypot(c[0][0] - c[3][0], c[0][1] - c[3][1]);
    double right = std::hypot(c[1][0] - c[2][0], c[1][1] - c[2][1]);
    return std::abs(top - bottom) + std::abs(left - right);
  }

  static double FlipProbability(double ambiguity) {
    if (ambiguity <= kFlipThreshold) {
      return 0.0;
    }
    return 0.5 * (ambiguity - kFlipThreshold) / (1.0 - kFlipThreshold);
  }

  static double MeanSidePixels(
      const std::array<std::array<double, 2>, 4>& corners) {
    double sum = 0.0;
    for (size_t i = 0; i < 4; ++i) {
      const auto& a = corners[i];
      const auto& b = corners[(i + 1) % 4];
      sum += std::hypot(a[0] - b[0], a[1] - b[1]);
    }
    return sum / 4.0;
  }

  wpi::math::Pose3d Noisy(const wpi::math::Pose3d& pose, double xySigma,
                          double yawSigmaDegrees) {
    return wpi::math::Pose3d{
        pose.Translation() +
            wpi::math::Translation3d{
                wpi::units::meter_t{Gaussian(xySigma)},
                wpi::units::meter_t{Gaussian(xySigma)},
                wpi::units::meter_t{Gaussian(xySigma / 2.0)}},
        pose.Rotation().RotateBy(wpi::math::Rotation3d{
            wpi::units::radian_t{0.0}, wpi::units::radian_t{0.0},
            wpi::units::radian_t{Gaussian(yawSigmaDegrees) * kDegToRad}})};
  }

  static wpi::math::Pose3d MirroredTagCamera(const Observation& o) {
    wpi::math::Translation3d t = o.tagCamera.Translation();
    wpi::math::Translation3d x = t * (-1.0 / t.Norm().value());
    wpi::math::Translation3d up =
        wpi::math::Translation3d{wpi::units::meter_t{0.0},
                                 wpi::units::meter_t{0.0},
                                 wpi::units::meter_t{1.0}}
            .RotateBy(o.tagCamera.Rotation());
    double along = up.X().value() * x.X().value() +
                   up.Y().value() * x.Y().value() +
                   up.Z().value() * x.Z().value();
    wpi::math::Translation3d z = up - x * along;
    if (z.Norm().value() < 1e-6) {
      z = wpi::math::Translation3d{wpi::units::meter_t{0.0},
                                   wpi::units::meter_t{0.0},
                                   wpi::units::meter_t{1.0}} -
          x * x.Z().value();
    }
    z = z * (1.0 / z.Norm().value());
    wpi::math::Translation3d y{
        wpi::units::meter_t{z.Y().value() * x.Z().value() -
                            z.Z().value() * x.Y().value()},
        wpi::units::meter_t{z.Z().value() * x.X().value() -
                            z.X().value() * x.Z().value()},
        wpi::units::meter_t{z.X().value() * x.Y().value() -
                            z.Y().value() * x.X().value()}};
    Eigen::Matrix3d frame;
    frame(0, 0) = x.X().value();
    frame(1, 0) = x.Y().value();
    frame(2, 0) = x.Z().value();
    frame(0, 1) = y.X().value();
    frame(1, 1) = y.Y().value();
    frame(2, 1) = y.Z().value();
    frame(0, 2) = z.X().value();
    frame(1, 2) = z.Y().value();
    frame(2, 2) = z.Z().value();
    wpi::math::Rotation3d headOn{frame};
    wpi::math::Rotation3d lean =
        headOn.Inverse().RotateBy(o.tagCamera.Rotation());
    return wpi::math::Pose3d{t, headOn.RotateBy(lean.Inverse())};
  }

  wpi::math::Pose3d BlueToCenter(const wpi::math::Pose3d& blue) const {
    if (!m_fieldMap) {
      return blue;
    }
    return wpi::math::Pose3d{
        blue.Translation() -
            wpi::math::Translation3d{
                wpi::units::meter_t{m_fieldMap->fieldLengthMeters / 2.0},
                wpi::units::meter_t{m_fieldMap->fieldWidthMeters / 2.0},
                wpi::units::meter_t{0.0}},
        blue.Rotation()};
  }

  wpi::math::Pose3d CenterToBlue(const wpi::math::Pose3d& center) const {
    if (!m_fieldMap) {
      return center;
    }
    return wpi::math::Pose3d{
        center.Translation() +
            wpi::math::Translation3d{
                wpi::units::meter_t{m_fieldMap->fieldLengthMeters / 2.0},
                wpi::units::meter_t{m_fieldMap->fieldWidthMeters / 2.0},
                wpi::units::meter_t{0.0}},
        center.Rotation()};
  }

  wpi::math::Pose3d BlueToRed(const wpi::math::Pose3d& blue) const {
    if (!m_fieldMap) {
      return blue;
    }
    return wpi::math::Pose3d{
        wpi::math::Translation3d{
            wpi::units::meter_t{m_fieldMap->fieldLengthMeters -
                                blue.X().value()},
            wpi::units::meter_t{m_fieldMap->fieldWidthMeters -
                                blue.Y().value()},
            blue.Z()},
        blue.Rotation().RotateBy(wpi::math::Rotation3d{
            wpi::units::radian_t{0.0}, wpi::units::radian_t{0.0},
            wpi::units::radian_t{std::numbers::pi}})};
  }

  static bool AllowedByOverride(std::span<const double> filter, int id) {
    if (filter.empty()) {
      return true;
    }
    for (double v : filter) {
      if (static_cast<int>(v) == id) {
        return true;
      }
    }
    return false;
  }

  double NextDouble() {
    std::uniform_real_distribution<double> dist{0.0, 1.0};
    return dist(m_random);
  }

  double Uniform(double minVal, double maxVal) {
    return minVal + NextDouble() * (maxVal - minVal);
  }

  double Gaussian(double sigma) {
    if (sigma <= 0.0) {
      return 0.0;
    }
    std::normal_distribution<double> dist{0.0, sigma};
    return dist(m_random);
  }

  static const Observation* PrimaryTarget(const Frame& frame) {
    return (frame.observations.empty() || frame.priorityMissing)
               ? nullptr
               : &frame.observations[0];
  }

  static std::array<double, 6> PoseArray(const wpi::math::Pose3d* pose) {
    if (pose == nullptr) {
      return {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    }
    return {pose->X().value(),
            pose->Y().value(),
            pose->Z().value(),
            pose->Rotation().X().value() * kRadToDeg,
            pose->Rotation().Y().value() * kRadToDeg,
            pose->Rotation().Z().value() * kRadToDeg};
  }

  static std::array<double, 4> SidesAndExtents(
      const std::array<std::array<double, 2>, 4>& c) {
    double minX = std::numeric_limits<double>::max();
    double maxX = -std::numeric_limits<double>::max();
    double minY = std::numeric_limits<double>::max();
    double maxY = -std::numeric_limits<double>::max();
    for (const auto& p : c) {
      minX = std::min(minX, p[0]);
      maxX = std::max(maxX, p[0]);
      minY = std::min(minY, p[1]);
      maxY = std::max(maxY, p[1]);
    }
    double top = std::hypot(c[3][0] - c[2][0], c[3][1] - c[2][1]);
    double left = std::hypot(c[0][0] - c[3][0], c[0][1] - c[3][1]);
    return {std::max(top, left), std::min(top, left), maxX - minX, maxY - minY};
  }

  static std::vector<double> RawFiducials(const Frame& frame) {
    std::vector<double> out;
    out.reserve(7 * frame.observations.size());
    for (const Observation& o : frame.observations) {
      out.push_back(static_cast<double>(o.tag.id));
      out.push_back(o.txnc);
      out.push_back(o.tync);
      out.push_back(o.area);
      out.push_back(o.distance);
      out.push_back(o.tagRobot.Translation().Norm().value());
      out.push_back(o.ambiguity);
    }
    return out;
  }

  static std::vector<double> ClassicBotPose(
      const Frame& frame, const wpi::math::Pose3d* pose,
      const std::vector<double>& rawFiducials) {
    std::vector<double> out(11 + rawFiducials.size(), 0.0);
    std::array<double, 6> p = PoseArray(pose);
    std::copy(p.begin(), p.end(), out.begin());
    out[6] = frame.captureLatencyMs + frame.targetingLatencyMs;
    out[7] = static_cast<double>(frame.observations.size());
    out[8] = frame.span;
    out[9] = frame.avgDistance;
    out[10] = frame.avgArea;
    std::copy(rawFiducials.begin(), rawFiducials.end(), out.begin() + 11);
    return out;
  }

  void PublishClassic(const Frame& frame, const detail::SimPipeline& pipeline) {
    const Observation* primary = PrimaryTarget(frame);
    m_table->GetEntry("tx").SetDouble(primary == nullptr ? 0.0 : primary->tx);
    m_table->GetEntry("ty").SetDouble(primary == nullptr ? 0.0 : primary->ty);
    if (!pipeline.classicNt) {
      return;
    }
    bool valid = primary != nullptr;
    bool hasTags = !frame.observations.empty();
    double tl = frame.targetingLatencyMs;
    double cl = frame.captureLatencyMs;
    std::array<double, 4> sides =
        primary == nullptr ? std::array<double, 4>{0.0, 0.0, 0.0, 0.0}
                           : SidesAndExtents(primary->corners);
    m_table->GetEntry("tv").SetDouble(valid ? 1.0 : 0.0);
    m_table->GetEntry("tl").SetDouble(tl);
    m_table->GetEntry("cl").SetDouble(cl);
    m_table->GetEntry("txnc").SetDouble(primary == nullptr ? 0.0
                                                           : primary->txnc);
    m_table->GetEntry("tync").SetDouble(primary == nullptr ? 0.0
                                                           : primary->tync);
    m_table->GetEntry("tdist").SetDouble(
        primary == nullptr ? 0.0 : primary->poiDistance);
    m_table->GetEntry("ta").SetDouble(primary == nullptr ? 0.0 : primary->area);
    m_table->GetEntry("tid").SetDouble(
        primary == nullptr ? -1.0 : static_cast<double>(primary->tag.id));
    std::array<double, 18> t2d{
        valid ? 1.0 : 0.0,
        static_cast<double>(frame.observations.size()),
        tl,
        cl,
        primary == nullptr ? 0.0 : primary->tx,
        primary == nullptr ? 0.0 : primary->ty,
        primary == nullptr ? 0.0 : primary->txnc,
        primary == nullptr ? 0.0 : primary->tync,
        primary == nullptr ? 0.0 : primary->area,
        primary == nullptr ? -1.0 : static_cast<double>(primary->tag.id),
        -1.0,
        -1.0,
        sides[0],
        sides[1],
        sides[2],
        sides[3],
        0.0,
        primary == nullptr ? 0.0 : primary->poiDistance};
    m_table->GetEntry("t2d").SetDoubleArray(t2d);
    m_table->GetEntry("getpipe").SetDouble(frame.pipelineIndex);
    m_table->GetEntry("getpipetype").SetString(frame.pipelineType);
    std::array<double, 4> hw{45.0, 30.0, 40.0, m_frameRateHz};
    m_table->GetEntry("hw").SetDoubleArray(hw);
    m_table->GetEntry("hb").SetDouble(static_cast<double>(m_frameIndex));
    m_table->GetEntry("tcclass").SetString("");
    m_table->GetEntry("tdclass").SetString("");
    std::array<double, 3> emptyTc{0.0, 0.0, 0.0};
    m_table->GetEntry("tc").SetDoubleArray(emptyTc);
    m_table->GetEntry("crosshairs").SetDoubleArray(frame.crosshairs);
    if (frame.sendCorners) {
      if (primary != nullptr) {
        std::array<double, 8> flat{};
        for (size_t i = 0; i < 4; ++i) {
          flat[2 * i] = primary->corners[i][0];
          flat[2 * i + 1] = primary->corners[i][1];
        }
        m_table->GetEntry("tcornxy").SetDoubleArray(flat);
      } else {
        m_table->GetEntry("tcornxy").SetDoubleArray(std::span<const double>{});
      }
    }
    m_table->GetEntry("json").SetString("");
    m_table->GetEntry("rawtargets").SetDoubleArray(std::span<const double>{});
    m_table->GetEntry("rawdetections")
        .SetDoubleArray(std::span<const double>{});
    std::vector<double> rawFids = RawFiducials(frame);
    m_table->GetEntry("rawfiducials").SetDoubleArray(rawFids);
    std::array<double, 12> stdDevs{};
    if (hasTags) {
      std::copy(frame.mt1StdDevs.begin(), frame.mt1StdDevs.end(),
                stdDevs.begin());
      std::copy(frame.mt2StdDevs.begin(), frame.mt2StdDevs.end(),
                stdDevs.begin() + 6);
    }
    m_table->GetEntry("stddevs").SetDoubleArray(stdDevs);
    double yawDegrees =
        m_hardware.HasImu()
            ? frame.robotPoseBlue.Rotation().Z().value() * kRadToDeg
            : 0.0;
    std::array<double, 10> imu{yawDegrees, 0.0, 0.0, yawDegrees, 0.0,
                               0.0,        0.0, 0.0, 0.0,        9.81};
    m_table->GetEntry("imu").SetDoubleArray(imu);
    m_table->GetEntry("imu_yaw_offset").SetDouble(0.0);
    wpi::math::Pose3d centerMt1;
    wpi::math::Pose3d centerMt2;
    wpi::math::Pose3d redMt1;
    wpi::math::Pose3d redMt2;
    if (hasTags) {
      centerMt1 = BlueToCenter(frame.mt1PoseBlue);
      centerMt2 = BlueToCenter(frame.mt2PoseBlue);
      redMt1 = BlueToRed(frame.mt1PoseBlue);
      redMt2 = BlueToRed(frame.mt2PoseBlue);
    }
    m_table->GetEntry("botpose").SetDoubleArray(
        ClassicBotPose(frame, hasTags ? &centerMt1 : nullptr, rawFids));
    m_table->GetEntry("botpose_wpiblue")
        .SetDoubleArray(ClassicBotPose(
            frame, hasTags ? &frame.mt1PoseBlue : nullptr, rawFids));
    m_table->GetEntry("botpose_wpired")
        .SetDoubleArray(
            ClassicBotPose(frame, hasTags ? &redMt1 : nullptr, rawFids));
    m_table->GetEntry("botpose_orb")
        .SetDoubleArray(
            ClassicBotPose(frame, hasTags ? &centerMt2 : nullptr, rawFids));
    m_table->GetEntry("botpose_orb_wpiblue")
        .SetDoubleArray(ClassicBotPose(
            frame, hasTags ? &frame.mt2PoseBlue : nullptr, rawFids));
    m_table->GetEntry("botpose_orb_wpired")
        .SetDoubleArray(
            ClassicBotPose(frame, hasTags ? &redMt2 : nullptr, rawFids));
    m_table->GetEntry("camerapose_targetspace")
        .SetDoubleArray(PoseArray(
            primary == nullptr ? nullptr : &primary->cameraTagEstimate));
    m_table->GetEntry("targetpose_cameraspace")
        .SetDoubleArray(PoseArray(
            primary == nullptr ? nullptr : &primary->tagCameraEstimate));
    m_table->GetEntry("botpose_targetspace")
        .SetDoubleArray(PoseArray(
            primary == nullptr ? nullptr : &primary->robotTagEstimate));
    m_table->GetEntry("targetpose_robotspace")
        .SetDoubleArray(PoseArray(
            primary == nullptr ? nullptr : &primary->tagRobotEstimate));
    m_table->GetEntry("camerapose_robotspace")
        .SetDoubleArray(PoseArray(&frame.cameraPoseRobot));
  }

  std::vector<uint8_t> Encode(const Frame& frame, double nowSeconds) const {
    bool valid = !frame.observations.empty();
    const Observation* primary = PrimaryTarget(frame);
    detail::MsgPackWriter w;
    static constexpr std::array<double, 6> kZero6{};
    w.MapHeader(39);
    w.Entry("v", valid);
    w.Entry("ts", nowSeconds * 1000.0);
    w.Entry("ts_us", static_cast<int64_t>(nowSeconds * 1e6));
    int64_t sysMicros = std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();
    w.Entry("ts_sys", sysMicros);
    w.Entry("fidx", m_frameIndex);
    w.Entry("tl", frame.targetingLatencyMs);
    w.Entry("cl", frame.captureLatencyMs);
    w.Entry("pID", static_cast<int64_t>(frame.pipelineIndex));
    w.Entry("pTYPE", frame.pipelineType);
    w.Entry("stdev_mt1", valid ? std::span<const double>{frame.mt1StdDevs}
                               : std::span<const double>{kZero6});
    w.Entry("stdev_mt2", valid ? std::span<const double>{frame.mt2StdDevs}
                               : std::span<const double>{kZero6});
    wpi::math::Pose3d centerMt1;
    wpi::math::Pose3d centerMt2;
    wpi::math::Pose3d redMt1;
    wpi::math::Pose3d redMt2;
    if (valid) {
      centerMt1 = BlueToCenter(frame.mt1PoseBlue);
      centerMt2 = BlueToCenter(frame.mt2PoseBlue);
      redMt1 = BlueToRed(frame.mt1PoseBlue);
      redMt2 = BlueToRed(frame.mt2PoseBlue);
    }
    w.Entry("botpose", PoseArray(valid ? &centerMt1 : nullptr));
    w.Entry("botpose_wpiblue", PoseArray(valid ? &frame.mt1PoseBlue : nullptr));
    w.Entry("botpose_wpired", PoseArray(valid ? &redMt1 : nullptr));
    w.Entry("botpose_orb", PoseArray(valid ? &centerMt2 : nullptr));
    w.Entry("botpose_orb_wpiblue",
            PoseArray(valid ? &frame.mt2PoseBlue : nullptr));
    w.Entry("botpose_orb_wpired", PoseArray(valid ? &redMt2 : nullptr));
    w.Entry("botpose_tagcount",
            static_cast<int64_t>(frame.observations.size()));
    w.Entry("botpose_span", frame.span);
    w.Entry("botpose_avgdist", frame.avgDistance);
    w.Entry("botpose_avgarea", frame.avgArea);
    w.Entry("t6c_rs", PoseArray(&frame.cameraPoseRobot));
    w.Entry("tx", primary == nullptr ? 0.0 : primary->tx);
    w.Entry("ty", primary == nullptr ? 0.0 : primary->ty);
    w.Entry("txnc", primary == nullptr ? 0.0 : primary->txnc);
    w.Entry("tync", primary == nullptr ? 0.0 : primary->tync);
    w.Entry("ta", primary == nullptr ? 0.0 : primary->area);
    w.Entry("tdist", primary == nullptr ? 0.0 : primary->poiDistance);
    w.String("Fiducial");
    w.ArrayHeader(frame.observations.size());
    for (const Observation& o : frame.observations) {
      w.MapHeader(16);
      w.Entry("fID", static_cast<int64_t>(o.tag.id));
      w.Entry("fam", o.tag.family);
      w.Entry("fielded", true);
      w.Entry("ambig", o.ambiguity);
      w.Entry("tx", o.tx);
      w.Entry("ty", o.ty);
      w.Entry("tx_nocross", o.txnc);
      w.Entry("ty_nocross", o.tync);
      w.Entry("ta", o.area);
      w.String("pts");
      if (frame.sendCorners) {
        w.ArrayHeader(4);
        for (const auto& corner : o.corners) {
          w.Doubles(corner);
        }
      } else {
        w.ArrayHeader(0);
      }
      w.Entry("t6c_ts", PoseArray(&o.cameraTagEstimate));
      w.Entry("t6t_cs", PoseArray(&o.tagCameraEstimate));
      w.Entry("t6t_rs", PoseArray(&o.tagRobotEstimate));
      w.Entry("t6r_ts", PoseArray(&o.robotTagEstimate));
      w.Entry("t6r_fs", PoseArray(&o.robotFieldMt1));
      w.Entry("t6r_fs_orb", PoseArray(&o.robotFieldMt2));
    }
    w.String("imu");
    WriteImu(w, frame);
    w.String("hw");
    w.MapHeader(7);
    w.Entry("temp", 45.0);
    w.Entry("cpu", 30.0);
    w.Entry("ram", 40.0);
    w.Entry("fps", m_frameRateHz);
    w.Entry("dfree", static_cast<int64_t>(1000));
    w.Entry("dtot", static_cast<int64_t>(4000));
    w.Entry("cid", "sim");
    w.String("intrinsics");
    w.MapHeader(7);
    w.Entry("customcal", false);
    w.Entry("hfov", m_cameraModel.HfovDegrees());
    w.Entry("vfov", m_cameraModel.VfovDegrees());
    w.Entry("resw", static_cast<double>(m_hardware.GetWidthPixels()));
    w.Entry("resh", static_cast<double>(m_hardware.GetHeightPixels()));
    w.Entry("cameramatrix", m_hardware.GetCameraMatrix());
    w.Entry("distcoeffs", m_hardware.GetDistortion());
    w.Entry("hwtype", static_cast<int64_t>(m_hardware.GetHardwareType()));
    w.Entry("codepipeline", static_cast<int64_t>(m_overrideActive ? 1 : 0));
    w.Entry("codepipelinestate", m_overrideState);
    w.Entry("codemap", static_cast<int64_t>(m_sharedMapActive ? 1 : 0));
    w.Entry("codemapstate", m_sharedMapState);
    w.Entry("ntconnected", true);
    w.Entry("ignorent", false);
    return w.Bytes();
  }

  void WriteImu(detail::MsgPackWriter& w, const Frame& frame) const {
    double yaw =
        m_hardware.HasImu() ? frame.robotPoseBlue.Rotation().Z().value() : 0.0;
    double half = yaw / 2.0;
    w.MapHeader(3);
    std::array<double, 4> quat{std::cos(half), 0.0, 0.0, std::sin(half)};
    w.Entry("quat", quat);
    w.Entry("yaw_offset", 0.0);
    double yawDegrees = yaw * kRadToDeg;
    std::array<double, 10> data{yawDegrees, 0.0, 0.0, yawDegrees, 0.0,
                                0.0,        0.0, 0.0, 0.0,        9.81};
    w.Entry("data", data);
  }

  void PublishVisualization(const Frame& frame) {
    if (!m_cameraPosePublisher.has_value()) {
      std::shared_ptr<wpi::nt::NetworkTable> viz =
          wpi::nt::NetworkTableInstance::GetDefault().GetTable(
              std::string{VISUALIZATION_TABLE} + "/" + m_name);
      m_cameraPosePublisher =
          viz->GetStructTopic<wpi::math::Pose3d>("cameraPose_fieldspace")
              .Publish();
      m_visibleTagsPublisher =
          viz->GetStructArrayTopic<wpi::math::Pose3d>("visibleTags").Publish();
      m_visibleTagIdsPublisher =
          viz->GetIntegerArrayTopic("visibleTagIds").Publish();
      m_robotPosePublisher =
          viz->GetStructTopic<wpi::math::Pose2d>("robotPose").Publish();
      m_robotPose3dPublisher =
          viz->GetStructTopic<wpi::math::Pose3d>("robotPose3d").Publish();
      m_mapTagsPublisher =
          viz->GetStructArrayTopic<wpi::math::Pose3d>("mapTags").Publish();
      m_mapTagIdsPublisher = viz->GetIntegerArrayTopic("mapTagIds").Publish();
    }
    PublishMapTags();
    wpi::math::Pose3d cameraBlue = frame.robotPoseBlue.TransformBy(
        wpi::math::Transform3d{frame.cameraPoseRobot.Translation(),
                               frame.cameraPoseRobot.Rotation()});
    m_cameraPosePublisher->Set(cameraBlue);
    std::vector<wpi::math::Pose3d> tags;
    std::vector<int64_t> ids;
    tags.reserve(frame.observations.size());
    ids.reserve(frame.observations.size());
    for (const Observation& o : frame.observations) {
      tags.push_back(CenterToBlue(o.tag.poseFieldCenter));
      ids.push_back(o.tag.id);
    }
    m_visibleTagsPublisher->Set(tags);
    m_visibleTagIdsPublisher->Set(ids);
    m_robotPosePublisher->Set(frame.robotPoseBlue.ToPose2d());
    m_robotPose3dPublisher->Set(frame.robotPoseBlue);
  }

  void PublishMapTags() {
    if (m_fieldMap == m_publishedMap) {
      return;
    }
    m_publishedMap = m_fieldMap;
    if (!m_fieldMap) {
      m_mapTagsPublisher->Set(std::span<const wpi::math::Pose3d>{});
      m_mapTagIdsPublisher->Set(std::span<const int64_t>{});
      return;
    }
    std::vector<wpi::math::Pose3d> poses;
    std::vector<int64_t> ids;
    poses.reserve(m_fieldMap->tags.size());
    ids.reserve(m_fieldMap->tags.size());
    for (const detail::SimTag& tag : m_fieldMap->tags) {
      poses.push_back(CenterToBlue(tag.poseFieldCenter));
      ids.push_back(tag.id);
    }
    m_mapTagsPublisher->Set(poses);
    m_mapTagIdsPublisher->Set(ids);
  }

  std::string m_name;
  Hardware m_hardware;
  detail::SimCamera m_cameraModel;
  std::shared_ptr<wpi::nt::NetworkTable> m_table;
  std::shared_ptr<wpi::nt::NetworkTable> m_sharedTable;
  wpi::nt::RawPublisher m_resultsPublisher;
  wpi::nt::IntegerPublisher m_protocolPublisher;
  wpi::nt::DoubleArrayPublisher m_payloadsPublisher;
  wpi::nt::IntegerPublisher m_codePipelineEnabledPublisher;

  std::map<int, detail::SimPipeline> m_pipelines;
  std::map<int, FlipState> m_flipStates;
  std::mt19937_64 m_random;
  std::vector<PoseSample> m_poseHistory;

  std::shared_ptr<const detail::SimFieldMap> m_fieldMap;
  std::shared_ptr<const detail::SimFieldMap> m_explicitFieldMap;
  std::string m_lastSharedMapRaw;
  bool m_sharedMapActive = false;
  std::string m_sharedMapState = "off";

  std::string m_lastOverrideRaw;
  std::optional<detail::SimPipeline> m_cachedOverridePipeline;
  bool m_overrideParseError = false;
  bool m_overrideActive = false;
  std::string m_overrideState = "off";

  std::optional<wpi::math::Pose3d> m_cameraPoseRobotSpace;
  double m_frameRateHz = 120.0;
  double m_maxRangeMeters = 8.0;
  double m_maxViewAngleDegrees = 75.0;
  double m_pixelNoiseSigma = 0.25;
  double m_captureLatencyMinMs = 4.0;
  double m_captureLatencyMaxMs = 8.0;
  double m_targetingLatencyMinMs = 10.0;
  double m_targetingLatencyMaxMs = 25.0;
  double m_disconnectsPerSecond = 0.0;
  double m_reconnectSeconds = 2.0;
  double m_disconnectedUntilSeconds = -std::numeric_limits<double>::infinity();

  double m_wheelbaseMeters = 0.0;
  double m_trackWidthMeters = 0.0;
  std::array<double, 4> m_wheelHeights{0.0, 0.0, 0.0, 0.0};
  double m_lastGroundX = std::numeric_limits<double>::quiet_NaN();
  double m_lastGroundY = std::numeric_limits<double>::quiet_NaN();

  bool m_visualization = true;
  bool m_warnedNoMap = false;
  bool m_warnedNoCameraPose = false;

  int64_t m_frameIndex = 0;
  double m_lastFrameSeconds = -std::numeric_limits<double>::infinity();
  std::vector<int> m_visibleTagIds;

  std::optional<wpi::nt::StructPublisher<wpi::math::Pose3d>>
      m_cameraPosePublisher;
  std::optional<wpi::nt::StructArrayPublisher<wpi::math::Pose3d>>
      m_visibleTagsPublisher;
  std::optional<wpi::nt::IntegerArrayPublisher> m_visibleTagIdsPublisher;
  std::optional<wpi::nt::StructPublisher<wpi::math::Pose2d>>
      m_robotPosePublisher;
  std::optional<wpi::nt::StructPublisher<wpi::math::Pose3d>>
      m_robotPose3dPublisher;
  std::optional<wpi::nt::StructArrayPublisher<wpi::math::Pose3d>>
      m_mapTagsPublisher;
  std::optional<wpi::nt::IntegerArrayPublisher> m_mapTagIdsPublisher;
  std::shared_ptr<const detail::SimFieldMap> m_publishedMap;
};

inline LimelightSim::LimelightSim(const Limelight& camera,
                                  const Hardware& hardware)
    : LimelightSim(camera.GetName(), hardware) {}

inline LimelightSim::LimelightSim(std::string_view name,
                                  const Hardware& hardware)
    : m_impl(std::make_unique<Impl>(name, hardware)) {}

inline LimelightSim::LimelightSim(LimelightSim&&) noexcept = default;
inline LimelightSim& LimelightSim::operator=(LimelightSim&&) noexcept = default;
inline LimelightSim::~LimelightSim() = default;

inline LimelightSim& LimelightSim::SetFieldMap(const FieldMap& map) & {
  if (map.IsValid()) {
    std::shared_ptr<const detail::SimFieldMap> parsed =
        m_impl->ParseFieldMap(map.GetContents(), "SetFieldMap");
    if (parsed) {
      m_impl->m_explicitFieldMap = parsed;
      if (!m_impl->m_sharedMapActive) {
        m_impl->m_fieldMap = parsed;
      }
    }
  }
  return *this;
}

inline LimelightSim&& LimelightSim::SetFieldMap(const FieldMap& map) && {
  SetFieldMap(map);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::SetCameraPose(
    const wpi::math::Pose3d& pose) & {
  m_impl->m_cameraPoseRobotSpace = pose;
  return *this;
}

inline LimelightSim&& LimelightSim::SetCameraPose(
    const wpi::math::Pose3d& pose) && {
  SetCameraPose(pose);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::SetPipeline(
    int index, const PipelineConfiguration& config) & {
  if (!config.IsValid()) {
    m_impl->m_pipelines.erase(index);
  } else {
    m_impl->m_pipelines.insert_or_assign(
        index, detail::SimPipeline::Parse(config.GetContents()));
  }
  return *this;
}

inline LimelightSim&& LimelightSim::SetPipeline(
    int index, const PipelineConfiguration& config) && {
  SetPipeline(index, config);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::ClearPipeline(int index) & {
  m_impl->m_pipelines.erase(index);
  return *this;
}

inline LimelightSim&& LimelightSim::ClearPipeline(int index) && {
  ClearPipeline(index);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::WithSeed(uint64_t seed) & {
  m_impl->m_random.seed(seed);
  return *this;
}

inline LimelightSim&& LimelightSim::WithSeed(uint64_t seed) && {
  WithSeed(seed);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::WithMaxRange(
    wpi::units::meter_t distance) & {
  double meters = distance.value();
  if (std::isfinite(meters) && meters > 0.0) {
    m_impl->m_maxRangeMeters = meters;
  }
  return *this;
}

inline LimelightSim&& LimelightSim::WithMaxRange(
    wpi::units::meter_t distance) && {
  WithMaxRange(distance);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::WithMaxViewAngle(
    wpi::units::degree_t angle) & {
  double degrees = angle.value();
  if (std::isfinite(degrees)) {
    m_impl->m_maxViewAngleDegrees = std::clamp(degrees, 0.0, 90.0);
  }
  return *this;
}

inline LimelightSim&& LimelightSim::WithMaxViewAngle(
    wpi::units::degree_t angle) && {
  WithMaxViewAngle(angle);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::WithPixelNoise(double pixels) & {
  if (std::isfinite(pixels)) {
    m_impl->m_pixelNoiseSigma = std::max(0.0, pixels);
  }
  return *this;
}

inline LimelightSim&& LimelightSim::WithPixelNoise(double pixels) && {
  WithPixelNoise(pixels);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::WithLatency(
    wpi::units::millisecond_t captureMin, wpi::units::millisecond_t captureMax,
    wpi::units::millisecond_t targetingMin,
    wpi::units::millisecond_t targetingMax) & {
  double cMin = captureMin.value();
  double cMax = captureMax.value();
  if (std::isfinite(cMin) && std::isfinite(cMax)) {
    m_impl->m_captureLatencyMinMs = std::max(0.0, std::min(cMin, cMax));
    m_impl->m_captureLatencyMaxMs = std::max(0.0, std::max(cMin, cMax));
  }
  double tMin = targetingMin.value();
  double tMax = targetingMax.value();
  if (std::isfinite(tMin) && std::isfinite(tMax)) {
    m_impl->m_targetingLatencyMinMs = std::max(0.0, std::min(tMin, tMax));
    m_impl->m_targetingLatencyMaxMs = std::max(0.0, std::max(tMin, tMax));
  }
  return *this;
}

inline LimelightSim&& LimelightSim::WithLatency(
    wpi::units::millisecond_t captureMin, wpi::units::millisecond_t captureMax,
    wpi::units::millisecond_t targetingMin,
    wpi::units::millisecond_t targetingMax) && {
  WithLatency(captureMin, captureMax, targetingMin, targetingMax);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::WithFrameRate(
    wpi::units::hertz_t framesPerSecond) & {
  double hz = framesPerSecond.value();
  if (std::isfinite(hz) && hz > 0.0) {
    m_impl->m_frameRateHz = hz;
  }
  return *this;
}

inline LimelightSim&& LimelightSim::WithFrameRate(
    wpi::units::hertz_t framesPerSecond) && {
  WithFrameRate(framesPerSecond);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::WithDisconnections(
    wpi::units::hertz_t disconnectsPerSecond,
    wpi::units::second_t reconnectDuration) & {
  double rate = disconnectsPerSecond.value();
  double dur = reconnectDuration.value();
  if (std::isfinite(rate)) {
    m_impl->m_disconnectsPerSecond = std::max(0.0, rate);
  }
  if (std::isfinite(dur)) {
    m_impl->m_reconnectSeconds = std::max(0.0, dur);
  }
  return *this;
}

inline LimelightSim&& LimelightSim::WithDisconnections(
    wpi::units::hertz_t disconnectsPerSecond,
    wpi::units::second_t reconnectDuration) && {
  WithDisconnections(disconnectsPerSecond, reconnectDuration);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::WithVisualization(bool enabled) & {
  m_impl->m_visualization = enabled;
  return *this;
}

inline LimelightSim&& LimelightSim::WithVisualization(bool enabled) && {
  WithVisualization(enabled);
  return std::move(*this);
}

inline LimelightSim& LimelightSim::WithGroundContact(
    wpi::units::meter_t wheelbase, wpi::units::meter_t trackWidth) & {
  if (std::isfinite(wheelbase.value())) {
    m_impl->m_wheelbaseMeters = std::max(0.0, wheelbase.value());
  }
  if (std::isfinite(trackWidth.value())) {
    m_impl->m_trackWidthMeters = std::max(0.0, trackWidth.value());
  }
  return *this;
}

inline LimelightSim&& LimelightSim::WithGroundContact(
    wpi::units::meter_t wheelbase, wpi::units::meter_t trackWidth) && {
  WithGroundContact(wheelbase, trackWidth);
  return std::move(*this);
}

inline void LimelightSim::Update(const wpi::math::Pose2d& robotPose) {
  m_impl->Update(robotPose);
}

inline void LimelightSim::Update(const wpi::math::Pose3d& robotPose) {
  m_impl->Update(robotPose);
}

inline const std::vector<int>& LimelightSim::GetVisibleTagIds() const {
  return m_impl->m_visibleTagIds;
}

}  // namespace limelight::sim
