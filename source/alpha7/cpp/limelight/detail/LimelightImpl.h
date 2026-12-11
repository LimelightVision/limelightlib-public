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
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "limelight/Limelight.h"
#include "limelight/detail/Decode.h"
#include "limelight/detail/Loaders.h"
#include "limelight/detail/Math.h"
#include "limelight/detail/MsgPackReader.h"
#include "limelight/detail/PoseCountsTelemetry.h"
#include "limelight/detail/PoseTelemetry.h"
#include "wpi/nt/NetworkTableInstance.hpp"
#include "wpi/system/Errors.hpp"
#include "wpi/util/UsageReporting.hpp"

namespace limelight {

static_assert(Limelight::MAX_PIPELINE_CONFIGURATION_OVERRIDE_BYTES ==
              detail::kMaxPipelineConfigurationOverrideBytes);
static_assert(Limelight::MAX_SHARED_MAP_BYTES == detail::kMaxSharedMapBytes);

inline Limelight::Limelight() : Limelight("limelight") {}

inline Limelight::Limelight(std::string_view name) {
  if (name.empty()) {
    name = "limelight";
  }
  m_name = std::string{name};
  wpi::util::ReportUsage("Limelight", m_name);
  m_latestResults.fromLiveSubscriber = true;
  m_table = wpi::nt::NetworkTableInstance::GetDefault().GetTable(m_name);
  m_telemetryTable = wpi::nt::NetworkTableInstance::GetDefault().GetTable(
      std::string{TELEMETRY_TABLE} + "/" + m_name);
  wpi::nt::PubSubOptions options;
  options.periodic = 0.005;
  options.sendAll = true;
  options.pollStorage = 20;
  m_resultsSubscriber =
      m_table->GetRawTopic("results_msgpack").Subscribe("msgpack", {}, options);
  m_protocolVersionSubscriber =
      m_table->GetIntegerTopic("protover").Subscribe(0);
}

inline Limelight::Limelight(std::string_view name,
                            const wpi::math::Pose3d& cameraPoseRobotSpace)
    : Limelight(name) {
  if (PublishCameraPose(cameraPoseRobotSpace.X(), cameraPoseRobotSpace.Y(),
                        cameraPoseRobotSpace.Z(),
                        cameraPoseRobotSpace.Rotation().X(),
                        cameraPoseRobotSpace.Rotation().Y(),
                        cameraPoseRobotSpace.Rotation().Z())) {
    FlushNT();
  }
}

inline Limelight::Limelight(std::string_view name, wpi::units::meter_t forward,
                            wpi::units::meter_t left, wpi::units::meter_t up,
                            wpi::units::degree_t roll,
                            wpi::units::degree_t pitch,
                            wpi::units::degree_t yaw)
    : Limelight(name) {
  if (PublishCameraPose(forward, left, up, roll, pitch, yaw)) {
    FlushNT();
  }
}

inline Limelight::Limelight(Limelight&&) noexcept = default;
inline Limelight& Limelight::operator=(Limelight&&) noexcept = default;
inline Limelight::~Limelight() = default;

inline Limelight& Limelight::WithStaleFrameThreshold(
    wpi::units::second_t seconds) & {
  m_staleFrameSeconds =
      detail::ClampArg(seconds.value(), 0.01,
                       std::numeric_limits<double>::max(), STALE_FRAME_SECONDS);
  return *this;
}

inline Limelight&& Limelight::WithStaleFrameThreshold(
    wpi::units::second_t seconds) && {
  WithStaleFrameThreshold(seconds);
  return std::move(*this);
}

inline Limelight& Limelight::WithPoseEstimateConfig_MT1(
    const PoseEstimateConfig& config) & {
  m_megaTag1Config = config;
  return *this;
}

inline Limelight&& Limelight::WithPoseEstimateConfig_MT1(
    const PoseEstimateConfig& config) && {
  WithPoseEstimateConfig_MT1(config);
  return std::move(*this);
}

inline Limelight& Limelight::WithPoseEstimateConfig_MT2(
    const PoseEstimateConfig& config) & {
  m_megaTag2Config = config;
  return *this;
}

inline Limelight&& Limelight::WithPoseEstimateConfig_MT2(
    const PoseEstimateConfig& config) && {
  WithPoseEstimateConfig_MT2(config);
  return std::move(*this);
}

inline Limelight& Limelight::WithTelemetry(bool enabled) & {
  if (m_telemetryEnabled && !enabled) {
    UnpublishTelemetry();
  }
  m_telemetryEnabled = enabled;
  return *this;
}

inline Limelight&& Limelight::WithTelemetry(bool enabled) && {
  WithTelemetry(enabled);
  return std::move(*this);
}

inline int Limelight::GetProtocolVersion() {
  return static_cast<int>(m_protocolVersionSubscriber.Get());
}

inline const LimelightResults& Limelight::GetLatestResults() {
  WarnIfProtocolNewer();
  wpi::nt::TimestampedRaw raw = m_resultsSubscriber.GetAtomic();
  if (raw.time != m_lastDecodedTimestamp && !raw.value.empty()) {
    m_latestResults = DecodeFrame(raw.value, raw.time);
    m_lastDecodedTimestamp = raw.time;
  }
  PublishHealthTelemetry();
  return m_latestResults;
}

inline LimelightResults Limelight::Decode(std::span<const uint8_t> envelope) {
  LimelightResults results;
  auto start = std::chrono::steady_clock::now();
  try {
    detail::MsgPackReader reader{envelope};
    detail::DecodeResults(reader, results);
  } catch (const std::exception& e) {
    results = LimelightResults{};
    results.error = std::string{"llmsgpack decode error: "} + e.what();
  }
  results.parseLatency =
      wpi::units::millisecond_t{std::chrono::duration<double, std::milli>(
                                    std::chrono::steady_clock::now() - start)
                                    .count()};
  return results;
}

inline LimelightResults Limelight::Decode(std::span<const uint8_t> envelope,
                                          int64_t receiveTimestampNanos) {
  LimelightResults results = Decode(envelope);
  results.receiveTimestamp =
      wpi::units::second_t{receiveTimestampNanos / NT_TICKS_PER_SECOND};
  return results;
}

inline Status Limelight::GetStatus() {
  GetLatestResults();
  return ComputeStatus();
}

inline bool Limelight::IsConnected() {
  Status status = GetStatus();
  return status == Status::OK || status == Status::DECODE_ERROR;
}

inline bool Limelight::HasTarget() {
  const LimelightResults& results = GetLatestResults();
  return ComputeStatus() == Status::OK && results.valid;
}

inline wpi::units::degree_t Limelight::GetTX() {
  return GetLatestResults().tx;
}

inline wpi::units::degree_t Limelight::GetTY() {
  return GetLatestResults().ty;
}

inline wpi::units::degree_t Limelight::GetTXNoCrosshair() {
  return GetLatestResults().txNoCrosshair;
}

inline wpi::units::degree_t Limelight::GetTYNoCrosshair() {
  return GetLatestResults().tyNoCrosshair;
}

inline double Limelight::GetTargetAreaPercent() {
  return GetLatestResults().targetAreaPercent;
}

inline wpi::units::meter_t Limelight::GetTargetDistance() {
  return GetLatestResults().targetDistance;
}

inline int Limelight::GetPrimaryTagID() {
  return GetLatestResults().GetPrimaryTagID();
}

inline int Limelight::GetTargetCount() {
  return GetLatestResults().GetTargetCount();
}

inline int Limelight::GetCurrentPipelineIndex() {
  double index = GetLatestResults().pipelineIndex;
  if (!std::isfinite(index) || index < std::numeric_limits<int>::min() ||
      index > std::numeric_limits<int>::max()) {
    return -1;
  }
  return static_cast<int>(index);
}

inline const std::string& Limelight::GetCurrentPipelineType() {
  return GetLatestResults().pipelineType;
}

inline wpi::units::millisecond_t Limelight::GetTargetingLatency() {
  return GetLatestResults().targetingLatency;
}

inline wpi::units::millisecond_t Limelight::GetCaptureLatency() {
  return GetLatestResults().captureLatency;
}

inline const IMUData& Limelight::GetIMUData() {
  return GetLatestResults().imu;
}

inline double Limelight::GetFPS() {
  return GetLatestResults().hardware.fps;
}

inline const HardwareData& Limelight::GetHardwareData() {
  return GetLatestResults().hardware;
}

inline const CameraIntrinsics& Limelight::GetCameraIntrinsics() {
  return GetLatestResults().intrinsics;
}

inline bool Limelight::IsUsingCustomCalibration() {
  return GetLatestResults().intrinsics.customCalibration;
}

inline const std::vector<double>& Limelight::GetPythonScriptData() {
  return GetLatestResults().pythonOutput;
}

inline PoseEstimate Limelight::GetPoseEstimate(PoseEstimateType type) {
  return GetPoseEstimate(GetLatestResults(), type);
}

inline std::vector<LimelightResults> Limelight::ReadResultsQueue() {
  WarnIfProtocolNewer();
  std::vector<wpi::nt::TimestampedRaw> frames = m_resultsSubscriber.ReadQueue();
  std::vector<LimelightResults> out;
  out.reserve(frames.size());
  for (const wpi::nt::TimestampedRaw& frame : frames) {
    if (frame.value.empty()) {
      continue;
    }
    out.push_back(DecodeFrame(frame.value, frame.time));
    m_lastDecodedTimestamp = frame.time;
  }
  if (!out.empty()) {
    m_latestResults = out.back();
  }
  PublishHealthTelemetry();
  return out;
}

inline std::vector<PoseEstimate> Limelight::ReadPoseEstimateQueue(
    PoseEstimateType type) {
  std::vector<LimelightResults> frames = ReadResultsQueue();
  std::vector<PoseEstimate> out;
  out.reserve(frames.size());
  for (const LimelightResults& frame : frames) {
    out.push_back(GetPoseEstimate(frame, type));
    CountPoseEstimate(out.back());
  }
  return out;
}

inline std::vector<PoseEstimate> Limelight::ReadAcceptedPoseEstimates(
    PoseEstimateType type) {
  std::vector<PoseEstimate> out = ReadPoseEstimateQueue(type);
  std::erase_if(
      out, [](const PoseEstimate& estimate) { return !estimate.IsValid(); });
  return out;
}

inline wpi::nt::TimestampedRaw Limelight::GetLatestRawFrame() {
  WarnIfProtocolNewer();
  return m_resultsSubscriber.GetAtomic();
}

inline std::vector<wpi::nt::TimestampedRaw> Limelight::ReadRawFrameQueue() {
  WarnIfProtocolNewer();
  return m_resultsSubscriber.ReadQueue();
}

inline wpi::math::Pose3d Limelight::GetRobotPose(PoseEstimateType type) {
  return GetLatestResults().GetRobotPose(type);
}

inline wpi::math::Pose3d Limelight::GetCameraPose_RobotSpace() {
  return ToPose3D(GetLatestResults().cameraPoseRobotSpace);
}

inline PoseEstimate Limelight::GetPoseEstimate(const LimelightResults& results,
                                               PoseEstimateType type) {
  PoseEstimate estimate;
  estimate.type = type;
  if (static_cast<size_t>(type) >= kPoseEstimateTypeCount) {
    // An enum value outside the known set has no pose array. Reject it here
    // so nothing downstream indexes by type.
    estimate.rejectionFlags = PoseEstimateConfig::REJECT_MISSING_POSE;
    return estimate;
  }
  const std::vector<double>& poseArray = detail::PoseArray(results, type);

  estimate.frameIndex = results.frameIndex;
  estimate.latency = results.captureLatency + results.targetingLatency;
  estimate.timestamp = results.receiveTimestamp - estimate.latency;
  estimate.reportedTagCount = results.reportedTagCount;
  estimate.fieldedTagCount = CountFieldedFiducials(results.fiducialTargets);
  estimate.tagSpan = results.tagSpan;
  estimate.avgTagDistance = results.avgTagDistance;
  estimate.avgTagAreaPercent = results.avgTagAreaPercent;
  estimate.reportedStdDevs = detail::ReportedStdDevs(results, type);
  estimate.rawFiducials = results.fiducialTargets;

  if (!results.error.empty()) {
    estimate.rejectionFlags |= PoseEstimateConfig::REJECT_DECODE_ERROR;
  }
  if (results.receiveTimestamp.value() <= 0 ||
      estimate.timestamp.value() <= 0 || results.captureLatency.value() < 0 ||
      results.targetingLatency.value() < 0) {
    estimate.rejectionFlags |= PoseEstimateConfig::REJECT_NO_TIMESTAMP;
  }
  if (estimate.fieldedTagCount == 0 && !estimate.rawFiducials.empty()) {
    estimate.rejectionFlags |= PoseEstimateConfig::REJECT_NO_FIELDED_TAGS;
  }

  // A missing pose array or the all-zero sentinel means no estimate.
  if (poseArray.size() < 6 ||
      (poseArray[0] == 0 && poseArray[1] == 0 && poseArray[2] == 0 &&
       poseArray[3] == 0 && poseArray[4] == 0 && poseArray[5] == 0)) {
    estimate.rejectionFlags |= PoseEstimateConfig::REJECT_MISSING_POSE;
    PublishPoseTelemetry(estimate, results.cameraPoseRobotSpace,
                         results.fromLiveSubscriber);
    return estimate;
  }

  estimate.pose = ToPose2D(poseArray);
  const PoseEstimateConfig& config = ConfigFor(type);
  config.ApplyTo(estimate);

  if (HasNonfiniteData(estimate)) {
    estimate.rejectionFlags |= PoseEstimateConfig::REJECT_NONFINITE;
  }
  if (estimate.fieldedTagCount > 0 && estimate.avgTagDistance.value() <= 0) {
    estimate.rejectionFlags |= PoseEstimateConfig::REJECT_BAD_METADATA;
  }
  PublishPoseTelemetry(estimate, results.cameraPoseRobotSpace,
                       results.fromLiveSubscriber);
  return estimate;
}

inline void Limelight::SetPipelineIndex(int pipelineIndex) {
  m_table->GetEntry("pipeline")
      .SetDouble(static_cast<int>(detail::ClampArg(pipelineIndex, 0, 9)));
}

inline void Limelight::SetPipelineConfigurationOverride(
    const PipelineConfiguration& config, bool enable) {
  if (!config.IsValid()) {
    detail::WarnLoader("ignoring invalid pipeline configuration override");
    return;
  }
  m_table->GetEntry("codepipeline_set").SetString(config.m_contents);
  SetUsePipelineConfigurationOverride(enable);
  FlushNT();
}

inline void Limelight::ClearPipelineConfigurationOverride() {
  m_table->GetEntry("codepipeline_set").SetString("");
  FlushNT();
}

inline void Limelight::SetUsePipelineConfigurationOverride(bool use) {
  m_table->GetEntry("codepipeline_enable_set").SetInteger(use ? 1 : 0);
}

inline bool Limelight::IsPipelineConfigurationOverrideEnabled() {
  return GetLatestResults().pipelineConfigurationOverrideActive;
}

inline PipelineConfigurationOverrideState
Limelight::GetPipelineConfigurationOverrideState() {
  return GetLatestResults().pipelineConfigurationOverrideState;
}

inline bool Limelight::IsSharedMapActive() {
  return GetLatestResults().sharedMapActive;
}

inline SharedMapState Limelight::GetSharedMapState() {
  return GetLatestResults().sharedMapState;
}

inline void Limelight::SetSharedMap(const FieldMap& fieldMap) {
  if (!fieldMap.IsValid()) {
    detail::WarnLoader("ignoring invalid shared field map");
    return;
  }
  wpi::nt::NetworkTableInstance::GetDefault()
      .GetTable("limelightshared")
      ->GetEntry("map_set")
      .SetString(fieldMap.m_contents);
  FlushNT();
}

inline void Limelight::ClearSharedMap() {
  wpi::nt::NetworkTableInstance::GetDefault()
      .GetTable("limelightshared")
      ->GetEntry("map_set")
      .SetString("");
  FlushNT();
}

inline void Limelight::SetPriorityTagIDOverride(int id) {
  m_table->GetEntry("priorityid")
      .SetDouble(static_cast<int>(
          detail::ClampArg(id, -1, std::numeric_limits<int>::max())));
}

inline void Limelight::ClearPriorityTagIDOverride() {
  m_table->GetEntry("priorityid").SetDouble(-1);
}

inline void Limelight::SetLEDMode(LEDMode mode) {
  m_table->GetEntry("ledMode").SetDouble(static_cast<int>(mode));
}

inline void Limelight::SetCropWindowOverride(double cropXMin, double cropXMax,
                                             double cropYMin, double cropYMax) {
  bool xInvalid = std::isnan(cropXMin) || std::isnan(cropXMax);
  bool yInvalid = std::isnan(cropYMin) || std::isnan(cropYMax);
  double xMin = xInvalid
                    ? -1.0
                    : detail::ClampArg(std::min(cropXMin, cropXMax), -1, 1, -1);
  double xMax =
      xInvalid ? 1.0 : detail::ClampArg(std::max(cropXMin, cropXMax), -1, 1, 1);
  double yMin = yInvalid
                    ? -1.0
                    : detail::ClampArg(std::min(cropYMin, cropYMax), -1, 1, -1);
  double yMax =
      yInvalid ? 1.0 : detail::ClampArg(std::max(cropYMin, cropYMax), -1, 1, 1);
  std::array<double, 4> crop{xMin, xMax, yMin, yMax};
  m_table->GetEntry("crop").SetDoubleArray(crop);
}

inline void Limelight::ClearCropWindowOverride() {
  std::array<double, 4> full{-1, 1, -1, 1};
  m_table->GetEntry("crop").SetDoubleArray(full);
}

inline void Limelight::SetKeystoneOverride(double horizontal, double vertical) {
  std::array<double, 2> keystone{detail::ClampArg(horizontal, -0.95, 0.95, 0),
                                 detail::ClampArg(vertical, -0.95, 0.95, 0)};
  m_table->GetEntry("keystone_set").SetDoubleArray(keystone);
}

inline void Limelight::ClearKeystoneOverride() {
  std::array<double, 2> zeros{0, 0};
  m_table->GetEntry("keystone_set").SetDoubleArray(zeros);
}

inline void Limelight::SetFiducial3DOffsetOverride(wpi::units::meter_t forward,
                                                   wpi::units::meter_t left,
                                                   wpi::units::meter_t up) {
  std::array<double, 3> offset{forward.value(), left.value(), up.value()};
  if (!std::ranges::all_of(offset, [](double v) { return std::isfinite(v); })) {
    return;
  }
  m_table->GetEntry("fiducial_offset_set").SetDoubleArray(offset);
}

inline void Limelight::SetFiducial3DOffsetOverride(
    const wpi::math::Translation3d& offset) {
  SetFiducial3DOffsetOverride(offset.X(), offset.Y(), offset.Z());
}

inline void Limelight::ClearFiducial3DOffsetOverride() {
  std::array<double, 3> zeros{0, 0, 0};
  m_table->GetEntry("fiducial_offset_set").SetDoubleArray(zeros);
}

inline void Limelight::SetRobotOrientation(wpi::units::degree_t yaw,
                                           bool flush) {
  SetRobotOrientationInternal(
      yaw, wpi::units::degrees_per_second_t{0}, wpi::units::degree_t{0},
      wpi::units::degrees_per_second_t{0}, wpi::units::degree_t{0},
      wpi::units::degrees_per_second_t{0}, flush);
}

inline void Limelight::SetRobotOrientation(
    wpi::units::degree_t yaw, wpi::units::degrees_per_second_t yawRate,
    wpi::units::degree_t pitch, wpi::units::degrees_per_second_t pitchRate,
    wpi::units::degree_t roll, wpi::units::degrees_per_second_t rollRate,
    bool flush) {
  SetRobotOrientationInternal(yaw, yawRate, pitch, pitchRate, roll, rollRate,
                              flush);
}

inline void Limelight::SetUseSharedOrientation(bool useShared) {
  m_table->GetEntry("robot_orientation_ignoreshared_set")
      .SetInteger(useShared ? 0 : 1);
}

inline void Limelight::SetSharedRobotOrientation(wpi::units::degree_t yaw) {
  SetSharedRobotOrientation(
      yaw, wpi::units::degrees_per_second_t{0}, wpi::units::degree_t{0},
      wpi::units::degrees_per_second_t{0}, wpi::units::degree_t{0},
      wpi::units::degrees_per_second_t{0});
}

inline void Limelight::SetSharedRobotOrientation(
    wpi::units::degree_t yaw, wpi::units::degrees_per_second_t yawRate,
    wpi::units::degree_t pitch, wpi::units::degrees_per_second_t pitchRate,
    wpi::units::degree_t roll, wpi::units::degrees_per_second_t rollRate) {
  std::array<double, 6> orientation{yaw.value(),   yawRate.value(),
                                    pitch.value(), pitchRate.value(),
                                    roll.value(),  rollRate.value()};
  if (!std::ranges::all_of(orientation,
                           [](double v) { return std::isfinite(v); })) {
    return;
  }

  wpi::nt::NetworkTableInstance::GetDefault()
      .GetTable("limelightshared")
      ->GetEntry("robot_orientation_set")
      .SetDoubleArray(orientation);
  FlushNT();
}

inline void Limelight::SetIMUMode(IMUMode mode) {
  if (mode == IMUMode::UNKNOWN) {
    return;
  }
  m_table->GetEntry("imumode_set").SetDouble(static_cast<int>(mode));
}

inline void Limelight::SetIMUAssistAlpha(double alpha) {
  m_table->GetEntry("imuassistalpha_set")
      .SetDouble(detail::ClampArg(alpha, 0.0001, 1, 0.001));
}

inline void Limelight::SetThrottle(int throttle) {
  m_table->GetEntry("throttle_set").SetDouble(std::max(0, throttle));
}

inline void Limelight::SetFiducialIDFiltersOverride(
    std::span<const int> validIDs) {
  std::vector<double> validIDsDouble;
  validIDsDouble.reserve(validIDs.size());
  for (int id : validIDs) {
    if (id >= 0) {
      validIDsDouble.push_back(id);
    }
  }
  m_table->GetEntry("fiducial_id_filters_set").SetDoubleArray(validIDsDouble);
}

inline void Limelight::ClearFiducialIDFiltersOverride() {
  m_table->GetEntry("fiducial_id_filters_set").SetDoubleArray({});
}

inline void Limelight::SetFiducialDownscalingOverride(
    DownscaleOverride downscale) {
  m_table->GetEntry("fiducial_downscale_set")
      .SetDouble(static_cast<int>(downscale));
}

inline void Limelight::ClearFiducialDownscalingOverride() {
  SetFiducialDownscalingOverride(DownscaleOverride::PIPELINE_CONTROL);
}

inline void Limelight::SetCameraPose_RobotSpaceOverride(
    wpi::units::meter_t forward, wpi::units::meter_t left,
    wpi::units::meter_t up, wpi::units::degree_t roll,
    wpi::units::degree_t pitch, wpi::units::degree_t yaw, bool flush) {
  if (PublishCameraPose(forward, left, up, roll, pitch, yaw) && flush) {
    FlushNT();
  }
}

inline void Limelight::SetCameraPose_RobotSpaceOverride(
    const wpi::math::Pose3d& cameraPoseRobotSpace, bool flush) {
  SetCameraPose_RobotSpaceOverride(
      cameraPoseRobotSpace.X(), cameraPoseRobotSpace.Y(),
      cameraPoseRobotSpace.Z(), cameraPoseRobotSpace.Rotation().X(),
      cameraPoseRobotSpace.Rotation().Y(), cameraPoseRobotSpace.Rotation().Z(),
      flush);
}

inline void Limelight::ClearCameraPose_RobotSpaceOverride() {
  std::array<double, 6> zeros{0, 0, 0, 0, 0, 0};
  m_table->GetEntry("camerapose_robotspace_set").SetDoubleArray(zeros);
  FlushNT();
}

inline void Limelight::SetPythonScriptData(
    std::span<const double> outgoingPythonData) {
  m_table->GetEntry("llrobot").SetDoubleArray(outgoingPythonData);
}

inline void Limelight::TriggerSnapshot() {
  double current = m_table->GetEntry("snapshot").GetDouble(0);
  if (!std::isfinite(current)) {
    current = 0;
  }
  m_table->GetEntry("snapshot").SetDouble(current + 1);
}

inline void Limelight::ResetCounter() {
  double current = m_table->GetEntry("reset_counter_set").GetDouble(0);
  if (!std::isfinite(current)) {
    current = 0;
  }
  m_table->GetEntry("reset_counter_set").SetDouble(current + 1);
}

inline void Limelight::SetRewindEnabled(bool enabled) {
  m_table->GetEntry("rewind_enable_set").SetDouble(enabled ? 1 : 0);
}

inline void Limelight::TriggerRewindCapture(wpi::units::second_t duration) {
  std::vector<double> currentArray =
      m_table->GetEntry("capture_rewind").GetDoubleArray({});
  double counter = (!currentArray.empty() && std::isfinite(currentArray[0]))
                       ? currentArray[0]
                       : 0;
  std::array<double, 2> capture{counter + 1,
                                detail::ClampArg(duration.value(), 1, 165)};
  m_table->GetEntry("capture_rewind").SetDoubleArray(capture);
}

inline void Limelight::FlushNT() {
  wpi::nt::NetworkTableInstance::GetDefault().Flush();
}

inline LimelightResults Limelight::DecodeFrame(
    std::span<const uint8_t> envelope, int64_t receiveTimestampNanos) {
  LimelightResults results = Decode(envelope, receiveTimestampNanos);
  results.fromLiveSubscriber = true;
  return results;
}

inline void Limelight::WarnIfProtocolNewer() {
  int64_t version = m_protocolVersionSubscriber.Get();
  if (version > SUPPORTED_PROTOCOL_VERSION && !m_protocolWarningPrinted) {
    m_protocolWarningPrinted = true;
    WPILIB_ReportWarning(
        "Limelight - {}: camera protocol version {} is newer than this "
        "library supports ({}). Update Limelight.h. Results may be missing "
        "or wrong.",
        m_name, version, SUPPORTED_PROTOCOL_VERSION);
  }
}

// Status of the already-decoded latest results. Kept separate from
// GetStatus() so health telemetry can run inside GetLatestResults() without
// recursing into it.
inline Status Limelight::ComputeStatus() const {
  if (m_latestResults.receiveTimestamp.value() == 0) {
    return Status::NO_DATA;
  }
  if (m_latestResults.GetAge().value() > m_staleFrameSeconds) {
    return Status::STALE;
  }
  if (!m_latestResults.error.empty()) {
    return Status::DECODE_ERROR;
  }
  return Status::OK;
}

inline const PoseEstimateConfig& Limelight::ConfigFor(
    PoseEstimateType type) const {
  return detail::UsesMT2(type) ? m_megaTag2Config : m_megaTag1Config;
}

inline int Limelight::CountFieldedFiducials(
    const std::vector<FiducialTarget>& fiducials) {
  int count = 0;
  for (const FiducialTarget& fiducial : fiducials) {
    if (fiducial.fielded) {
      count++;
    }
  }
  return count;
}

inline bool Limelight::HasNonfiniteData(const PoseEstimate& estimate) {
  if (!(std::isfinite(estimate.pose.X().value()) &&
        std::isfinite(estimate.pose.Y().value()) &&
        std::isfinite(estimate.pose.Rotation().Radians().value()) &&
        std::isfinite(estimate.timestamp.value()) &&
        std::isfinite(estimate.latency.value()) &&
        std::isfinite(estimate.avgTagDistance.value()) &&
        std::isfinite(estimate.avgTagAreaPercent) &&
        IsUsableStdDev(estimate.stdDevs[0]) &&
        IsUsableStdDev(estimate.stdDevs[1]) &&
        IsUsableStdDev(estimate.stdDevs[2]))) {
    return true;
  }
  for (const FiducialTarget& fiducial : estimate.rawFiducials) {
    if (fiducial.fielded && !std::isfinite(fiducial.ambiguity)) {
      return true;
    }
  }
  return false;
}

inline bool Limelight::IsUsableStdDev(double value) {
  return std::isfinite(value) && value > 0;
}

inline bool Limelight::PublishCameraPose(wpi::units::meter_t forward,
                                         wpi::units::meter_t left,
                                         wpi::units::meter_t up,
                                         wpi::units::degree_t roll,
                                         wpi::units::degree_t pitch,
                                         wpi::units::degree_t yaw) {
  std::array<double, 6> pose{forward.value(), left.value(),  up.value(),
                             roll.value(),    pitch.value(), yaw.value()};
  if (!std::ranges::all_of(pose, [](double v) { return std::isfinite(v); })) {
    return false;
  }
  m_table->GetEntry("camerapose_robotspace_set").SetDoubleArray(pose);
  return true;
}

inline void Limelight::SetRobotOrientationInternal(
    wpi::units::degree_t yaw, wpi::units::degrees_per_second_t yawRate,
    wpi::units::degree_t pitch, wpi::units::degrees_per_second_t pitchRate,
    wpi::units::degree_t roll, wpi::units::degrees_per_second_t rollRate,
    bool flush) {
  std::array<double, 6> orientation{yaw.value(),   yawRate.value(),
                                    pitch.value(), pitchRate.value(),
                                    roll.value(),  rollRate.value()};
  if (!std::ranges::all_of(orientation,
                           [](double v) { return std::isfinite(v); })) {
    return;
  }
  SetUseSharedOrientation(false);

  m_table->GetEntry("robot_orientation_set").SetDoubleArray(orientation);
  if (flush) {
    FlushNT();
  }
}

inline void Limelight::UnpublishTelemetry() {
  for (std::unique_ptr<detail::PoseTelemetry>& telemetry : m_poseTelemetry) {
    telemetry.reset();
  }
  m_poseCountsTelemetry.reset();
  m_fieldTypeTelemetry.reset();
  m_connectedTelemetry.reset();
  m_customCalibrationTelemetry.reset();
  m_statusTelemetry.reset();
}

inline void Limelight::PublishPoseTelemetry(
    const PoseEstimate& estimate, std::span<const double> cameraPoseRobotSpace,
    bool liveFrame) {
  if (!m_telemetryEnabled) {
    return;
  }
  if (liveFrame && ComputeStatus() != Status::OK) {
    PublishHealthTelemetry();
    return;
  }
  size_t i = static_cast<size_t>(estimate.type);
  if (i >= kPoseEstimateTypeCount) {
    return;
  }
  if (!m_poseTelemetry[i]) {
    std::shared_ptr<wpi::nt::NetworkTable> fieldTable = SharedFieldTable();
    if (!m_fieldTypeTelemetry) {
      m_fieldTypeTelemetry = fieldTable->GetStringTopic(".type").Publish();
      m_fieldTypeTelemetry->Set("Field2d");
    }
    m_poseTelemetry[i] = std::make_unique<detail::PoseTelemetry>(
        *m_telemetryTable, *fieldTable, m_name, estimate.type);
  }
  m_poseTelemetry[i]->Publish(estimate, cameraPoseRobotSpace);
}

inline void Limelight::CountPoseEstimate(const PoseEstimate& estimate) {
  if (!m_telemetryEnabled) {
    return;
  }
  if (!m_poseCountsTelemetry) {
    m_poseCountsTelemetry =
        std::make_unique<detail::PoseCountsTelemetry>(*m_telemetryTable);
  }
  m_poseCountsTelemetry->Count(estimate);
}

inline void Limelight::PublishHealthTelemetry() {
  if (!m_telemetryEnabled) {
    return;
  }
  if (!m_connectedTelemetry) {
    m_connectedTelemetry =
        m_telemetryTable->GetBooleanTopic("connected").Publish();
    m_customCalibrationTelemetry =
        m_telemetryTable->GetBooleanTopic("customCalibration").Publish();
    m_statusTelemetry = m_telemetryTable->GetStringTopic("status").Publish();
  }
  Status status = ComputeStatus();
  bool connected = status == Status::OK || status == Status::DECODE_ERROR;
  m_connectedTelemetry->Set(connected);
  m_customCalibrationTelemetry->Set(
      m_latestResults.intrinsics.customCalibration);
  m_statusTelemetry->Set(StatusName(status));
  if (status != Status::OK) {
    for (std::unique_ptr<detail::PoseTelemetry>& telemetry : m_poseTelemetry) {
      if (telemetry) {
        telemetry->Clear();
      }
    }
  }
}

inline std::string_view Limelight::StatusName(Status status) {
  switch (status) {
    case Status::OK:
      return "OK";
    case Status::NO_DATA:
      return "NO_DATA";
    case Status::STALE:
      return "STALE";
    case Status::DECODE_ERROR:
    default:
      return "DECODE_ERROR";
  }
}

inline std::shared_ptr<wpi::nt::NetworkTable> Limelight::SharedFieldTable() {
  return wpi::nt::NetworkTableInstance::GetDefault().GetTable(
      std::string{TELEMETRY_TABLE} + "/Field");
}

}  // namespace limelight
