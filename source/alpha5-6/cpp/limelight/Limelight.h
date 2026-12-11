// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "limelight/BarcodeTarget.h"
#include "limelight/CameraIntrinsics.h"
#include "limelight/ClassifierTarget.h"
#include "limelight/CounterTarget.h"
#include "limelight/DetectorTarget.h"
#include "limelight/DownscaleOverride.h"
#include "limelight/FiducialTarget.h"
#include "limelight/FieldMap.h"
#include "limelight/Geometry.h"
#include "limelight/HardwareData.h"
#include "limelight/IMUData.h"
#include "limelight/IMUMode.h"
#include "limelight/LEDMode.h"
#include "limelight/LimelightResults.h"
#include "limelight/LimelightTarget.h"
#include "limelight/LoadStatus.h"
#include "limelight/OCRTarget.h"
#include "limelight/PipelineConfiguration.h"
#include "limelight/PipelineConfigurationOverrideState.h"
#include "limelight/PoseEstimate.h"
#include "limelight/PoseEstimateConfig.h"
#include "limelight/PoseEstimateType.h"
#include "limelight/RetroTarget.h"
#include "limelight/RewindData.h"
#include "limelight/RobotOrientationData.h"
#include "limelight/SharedMapState.h"
#include "limelight/Status.h"
#include "limelight/Timebase.h"
#include "wpi/math/geometry/Pose3d.hpp"
#include "wpi/math/geometry/Translation3d.hpp"
#include "wpi/nt/BooleanTopic.hpp"
#include "wpi/nt/IntegerTopic.hpp"
#include "wpi/nt/NetworkTable.hpp"
#include "wpi/nt/RawTopic.hpp"
#include "wpi/nt/StringTopic.hpp"
#include "wpi/units/angle.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/units/length.hpp"
#include "wpi/units/time.hpp"

namespace limelight {

namespace detail {
class PoseCountsTelemetry;
class PoseTelemetry;
}  // namespace detail

/**
 * <h2>Quick start</h2>
 *
 * <h3>Visual servoing</h3>
 * @code
 * double turnKp = -0.02;
 * using limelight::Limelight;
 * Limelight camera{"limelight"};
 * // Systemcore USB vision instances:
 * // Limelight camera{Limelight::SYSTEMCORE_USB0};
 * // Limelight camera{Limelight::SYSTEMCORE_USB1};
 *
 * // Each loop
 * double turn = joystick.GetRightX();
 * if (aimingEnabled && camera.HasTarget()) {
 *   turn = turnKp * camera.GetTX().value();
 * }
 * drivetrain.ArcadeDrive(forward, turn);
 * @endcode
 *
 * <h3>MegaTag1 localization</h3>
 * @code
 * using namespace wpi::units::literals;
 * wpi::math::Pose3d cameraPoseRobotSpace{0.30_m, 0.0_m, 0.20_m,
 *                                        wpi::math::Rotation3d{}};
 * limelight::Limelight camera{"limelight", cameraPoseRobotSpace};
 *
 * // Each robot loop
 * for (const auto& estimate : camera.ReadAcceptedPoseEstimates(
 *          limelight::PoseEstimateType::MT1_WPIBLUE)) {
 *   poseEstimator.AddVisionMeasurement(estimate.pose,
 *                                      estimate.timestamp,
 *                                      estimate.stdDevs);
 * }
 * @endcode
 *
 * <h3>MegaTag2 localization</h3>
 * Publish the robot yaw before you read the queue in each robot loop.
 * @code
 * using namespace wpi::units::literals;
 * wpi::math::Pose3d cameraPoseRobotSpace{0.30_m, 0.0_m, 0.20_m,
 *                                        wpi::math::Rotation3d{}};
 * limelight::Limelight camera{"limelight", cameraPoseRobotSpace};
 *
 * // Each robot loop
 * limelight::Limelight::SetSharedRobotOrientation(robotYaw);
 * for (const auto& estimate : camera.ReadAcceptedPoseEstimates(
 *          limelight::PoseEstimateType::MT2_WPIBLUE)) {
 *   poseEstimator.AddVisionMeasurement(estimate.pose,
 *                                      estimate.timestamp,
 *                                      estimate.stdDevs);
 * }
 * @endcode
 *
 * <h3>Configured MegaTag1 and MegaTag2</h3>
 * This example configures every filter and standard deviation scaling term.
 * MT1 scales XY uncertainty linearly with distance and clamps it to 0.05-2.0
 * meters. MT2 scales it by the square root of distance and clamps it to
 * 0.0001-2.0 meters. Both divide by the square root of the fielded tag count.
 * Vision heading is not fused. The field bounds are for the 2026 welded field.
 * Tune the other thresholds on your robot.
 * @code
 * using namespace wpi::units::literals;
 * using limelight::Limelight;
 * using limelight::PoseEstimateConfig;
 * using limelight::PoseEstimateType;
 * wpi::units::radian_t untrusted{PoseEstimateConfig::UNTRUSTED};
 *
 * // Start from the default so you do not have to set every value.
 * PoseEstimateConfig mt1Config =
 *     PoseEstimateConfig::DefaultMT1()
 *         .WithMinTagCount(1)
 *         // MT1 needs low-ambiguity perspectives.
 *         .WithMaxSingleTagAmbiguity(0.7)
 *         // Trust a single tag only within 3 m.
 *         .WithMaxSingleTagDistance(3_m)
 *         // With several tags, the average distance must be under 6 m.
 *         .WithMaxAvgTagDistance(6_m)
 *         .WithMinAvgTagArea(0.05)
 *         // Reject estimates outside the field, with 0.5 m of margin.
 *         .WithFieldBounds(16.541_m, 8.069_m)
 *         .WithFieldBoundsMargin(0.5_m)
 *         // 0.5 m base, minimum 0.05 m, maximum 2 m.
 *         .WithStdDevXY(0.5_m, 0.05_m, 2_m)
 *         // Never fuse vision heading.
 *         .WithStdDevTheta(untrusted, untrusted, untrusted)
 *         // Linear scaling with distance.
 *         .WithStdDevDistanceScaling(1.0, 0_m, 6_m)
 *         .WithStdDevTagCountDivision(0.5);
 *
 * PoseEstimateConfig mt2Config =
 *     PoseEstimateConfig::DefaultMT2()
 *         .WithMinTagCount(1)
 *         // MT2 handles ambiguous perspectives, so accept every tag.
 *         .WithMaxSingleTagAmbiguity(1.0)
 *         // 0 disables this check.
 *         .WithMaxSingleTagDistance(0_m)
 *         .WithMaxAvgTagDistance(8_m)
 *         .WithMinAvgTagArea(0.02)
 *         .WithFieldBounds(16.541_m, 8.069_m)
 *         .WithFieldBoundsMargin(0.5_m)
 *         .WithStdDevXY(0.3_m, 0.0001_m, 2_m)
 *         .WithStdDevTheta(untrusted, untrusted, untrusted)
 *         // Square root of distance for MT2.
 *         .WithStdDevDistanceScaling(0.5, 0_m, 8_m)
 *         .WithStdDevTagCountDivision(0.5);
 *
 * wpi::math::Pose3d cameraPoseRobotSpace{0.30_m, 0.0_m, 0.20_m,
 *                                        wpi::math::Rotation3d{}};
 * Limelight camera = Limelight{"limelight", cameraPoseRobotSpace}
 *                        .WithPoseEstimateConfig_MT1(mt1Config)
 *                        .WithPoseEstimateConfig_MT2(mt2Config)
 *                        // Keep accepted and rejected poses on dashboards.
 *                        .WithTelemetry(true);
 * bool useMegaTag2 = true;
 *
 * // Each robot loop
 * PoseEstimateType type = useMegaTag2 ? PoseEstimateType::MT2_WPIBLUE
 *                                     : PoseEstimateType::MT1_WPIBLUE;
 * if (useMegaTag2) {
 *   // Use your robot pose heading here, not your raw IMU reading.
 *   Limelight::SetSharedRobotOrientation(robotYaw);
 * }
 * for (const auto& estimate : camera.ReadAcceptedPoseEstimates(type)) {
 *   poseEstimator.AddVisionMeasurement(estimate.pose, estimate.timestamp,
 *                                      estimate.stdDevs);
 * }
 * @endcode
 *
 * <h3>Choosing between MegaTag1 and MegaTag2 for each frame</h3>
 * Read the raw results queue once per loop and call GetPoseEstimate() for each
 * frame. Fuse at most one estimate per frame, because MegaTag1 and MegaTag2 on
 * one frame come from the same picture.
 * @code
 * using limelight::Limelight;
 * using limelight::LimelightResults;
 * using limelight::PoseEstimate;
 * using limelight::PoseEstimateType;
 *
 * // Each robot loop
 * Limelight::SetSharedRobotOrientation(robotYaw);
 * for (const LimelightResults& frame : camera.ReadResultsQueue()) {
 *   // Use MegaTag1 when it passed its filters and saw two or more tags.
 *   // Otherwise use MegaTag2.
 *   PoseEstimate mt1 =
 *       camera.GetPoseEstimate(frame, PoseEstimateType::MT1_WPIBLUE);
 *   PoseEstimate chosen =
 *       (mt1.IsValid() && mt1.fieldedTagCount >= 2)
 *           ? mt1
 *           : camera.GetPoseEstimate(frame, PoseEstimateType::MT2_WPIBLUE);
 *   if (chosen.IsValid()) {
 *     poseEstimator.AddVisionMeasurement(chosen.pose, chosen.timestamp,
 *                                        chosen.stdDevs);
 *   }
 * }
 * @endcode
 *
 * All values from one GetLatestResults() call come from the same frame. This
 * includes tx, botpose, fiducials, latencies, and timestamps.
 *
 * All 3D data uses the right-handed NWU convention in every space (field,
 * robot, camera, target): x = forward, y = left, z = up. Raw pose arrays are
 * [x, y, z, roll, pitch, yaw] in meters and degrees.
 *
 * Getters decode at most one new frame. Otherwise they return cached data.
 * After a disconnect, they return the values of the last frame. Use
 * GetStatus() or LimelightResults::GetAge() to detect a stale camera.
 *
 * Use this class from one thread, the robot loop.
 */
class Limelight {
 public:
  /** Default stale threshold. GetStatus() reports Status::STALE for a frame
   *  older than this. Override per instance with WithStaleFrameThreshold(). */
  static constexpr double STALE_FRAME_SECONDS = 0.25;

  /** Maximum size in bytes of a pipeline configuration override. Both this
   *  library and the camera reject larger publishes. */
  static constexpr size_t MAX_PIPELINE_CONFIGURATION_OVERRIDE_BYTES = 4096;

  /** Maximum size in bytes of a shared field map. Both this library and the
   *  camera reject larger publishes. */
  static constexpr size_t MAX_SHARED_MAP_BYTES = 262144;

  /** The highest camera protocol version ("protover") this library
   *  understands. If a camera publishes a higher version, the library prints
   *  one warning. */
  static constexpr int SUPPORTED_PROTOCOL_VERSION = 1;

  /** Name of the vision instance running on Systemcore USB port 0:
   *  `limelight::Limelight{limelight::Limelight::SYSTEMCORE_USB0}` */
  static constexpr std::string_view SYSTEMCORE_USB0 = "limelightsc0";
  /** Name of the vision instance running on Systemcore USB port 1 */
  static constexpr std::string_view SYSTEMCORE_USB1 = "limelightsc1";
  /** Name of the vision instance running on Systemcore USB port 2 */
  static constexpr std::string_view SYSTEMCORE_USB2 = "limelightsc2";
  /** Name of the vision instance running on Systemcore USB port 3 */
  static constexpr std::string_view SYSTEMCORE_USB3 = "limelightsc3";

  /** Root telemetry table. Each camera uses `limelight_telemetry/<name>/`. The
   *  shared Field2d table is limelight_telemetry/Field. */
  static constexpr std::string_view TELEMETRY_TABLE = "limelight_telemetry";

  /**
   * Creates an interface to the Limelight with the default name
   * ("limelight").
   */
  Limelight();

  /**
   * Creates an interface to the given Limelight.
   * @param name The camera or vision instance's NetworkTables name
   *        (e.g. "limelight" or "limelight-left")
   */
  explicit Limelight(std::string_view name);

  /**
   * Creates an interface to the given Limelight and sets its camera pose in
   * robot space.
   *
   * @param name The NetworkTables name of the camera, for example "limelight"
   *        or "limelight-left"
   * @param cameraPoseRobotSpace The pose of the camera relative to the robot
   *        center (x = forward, y = left, z = up, in meters). This overrides
   *        the camera pose configured in the web interface. Call
   *        ClearCameraPose_RobotSpaceOverride() to return to it. An all-zero
   *        pose is the clear value, so the camera keeps the pose from the web
   *        interface.
   */
  Limelight(std::string_view name,
            const wpi::math::Pose3d& cameraPoseRobotSpace);

  /**
   * Creates an interface to the given Limelight and sets its camera pose in
   * robot space. This overrides the camera pose configured in the web
   * interface. Call ClearCameraPose_RobotSpaceOverride() to return to it. An
   * all-zero pose is the clear value, so the camera keeps the pose from the web
   * interface.
   *
   * @param name The NetworkTables name of the camera, for example "limelight"
   *        or "limelight-left"
   * @param forward Forward (x) offset in meters
   * @param left Left (y) offset in meters
   * @param up Up (z) offset in meters
   * @param roll Roll angle in degrees
   * @param pitch Pitch angle in degrees
   * @param yaw Yaw angle in degrees
   */
  Limelight(std::string_view name, wpi::units::meter_t forward,
            wpi::units::meter_t left, wpi::units::meter_t up,
            wpi::units::degree_t roll, wpi::units::degree_t pitch,
            wpi::units::degree_t yaw);

  Limelight(const Limelight&) = delete;
  Limelight& operator=(const Limelight&) = delete;
  Limelight(Limelight&&) noexcept;
  Limelight& operator=(Limelight&&) noexcept;

  /**
   * Releases the NetworkTables subscriptions of this instance. Removes its
   * telemetry topics.
   */
  ~Limelight();

  /**
   * Sets the maximum age of the newest frame. Above this age, GetStatus()
   * reports Status::STALE and HasTarget() returns false. Raise this value when
   * you use SetThrottle().
   *
   * @param seconds Stale threshold in seconds. Positive infinity disables stale
   *        detection.
   * @return this, for chaining with the constructor
   */
  Limelight& WithStaleFrameThreshold(wpi::units::second_t seconds) &;

  /** @copydoc WithStaleFrameThreshold(wpi::units::second_t)& */
  Limelight&& WithStaleFrameThreshold(wpi::units::second_t seconds) &&;

  /**
   * Configures filtering and fusion standard deviations for every MegaTag1 pose
   * estimate. MegaTag1 computes heading from tag geometry only. It usually
   * needs stricter ambiguity and tag-count gates than MegaTag2. Rejected
   * estimates report `IsValid() == false`. PoseEstimate::rejectionFlags
   * lists the failed checks.
   *
   * @param config The MegaTag1 configuration
   * @return this, for chaining with the constructor
   */
  Limelight& WithPoseEstimateConfig_MT1(const PoseEstimateConfig& config) &;

  /** @copydoc WithPoseEstimateConfig_MT1(const PoseEstimateConfig&)& */
  Limelight&& WithPoseEstimateConfig_MT1(const PoseEstimateConfig& config) &&;

  /**
   * Configures filtering and fusion standard deviations for every MegaTag2
   * pose estimate.
   *
   * @param config The MegaTag2 configuration
   * @return this, for chaining with the constructor
   */
  Limelight& WithPoseEstimateConfig_MT2(const PoseEstimateConfig& config) &;

  /** @copydoc WithPoseEstimateConfig_MT2(const PoseEstimateConfig&)& */
  Limelight&& WithPoseEstimateConfig_MT2(const PoseEstimateConfig& config) &&;

  /**
   * Enables or disables automatic pose-estimate telemetry. Enabled by default.
   * Pose estimates publish under `limelight_telemetry/<name>/<type>/`:
   * <ul>
   * <li>`accepted` and `rejected`: Pose2d struct arrays for field views</li>
   * <li>`cameraPose_fieldspace`: Pose3d struct array of the camera on the
   * field</li>
   * <li>`rejectionReasons`: for example `TAG_COUNT|AMBIGUITY`</li>
   * </ul>
   * The camera-level `counts/` topics add up every estimate that
   * ReadPoseEstimateQueue() and ReadAcceptedPoseEstimates() process. One
   * estimate can increment several rejection-reason totals. The same estimates
   * appear on the shared `limelight_telemetry/Field` Field2d table for Glass
   * and
   * Elastic. Camera health publishes as `connected`, `customCalibration`, and
   * `status`. Pose displays clear when the camera is unhealthy. Disabling
   * telemetry unpublishes everything and resets the counters.
   *
   * @return this, for chaining with the constructor
   */
  Limelight& WithTelemetry(bool enabled) &;

  /** @copydoc WithTelemetry(bool)& */
  Limelight&& WithTelemetry(bool enabled) &&;

  /**
   * @return The camera's NetworkTables name
   */
  const std::string& GetName() const { return m_name; }

  /**
   * @return The msgpack envelope protocol version from the camera. 0 if the
   *         camera has not connected or runs old software
   */
  int GetProtocolVersion();

  // ---- Results ----

  /**
   * Returns the latest results envelope. Decodes the newest MessagePack frame
   * if one arrived since the last call. This method is cheap to call many times
   * per loop. The decoded envelope is cached until a new frame arrives. This
   * method never consumes the frame queue. You can use it together with
   * ReadResultsQueue().
   *
   * @return The latest LimelightResults. Use GetStatus() for camera health.
   *         Use LimelightResults::valid for target validity. The reference
   *         stays valid for the life of this Limelight. It updates in place on
   *         the next getter call.
   */
  const LimelightResults& GetLatestResults();

  /**
   * Decodes a results envelope from raw MessagePack bytes. Decode failures are
   * reported in LimelightResults::error. This method never throws. Use it for
   * unit tests.
   *
   * `receiveTimestamp` stays 0. Pose estimates built from the
   * result are rejected as NO_TIMESTAMP. Use
   * Decode(std::span<const uint8_t>, int64_t) for pose estimate tests.
   *
   * @param envelope The raw MessagePack results dump
   * @return The decoded results. `receiveTimestamp` stays 0
   */
  static LimelightResults Decode(std::span<const uint8_t> envelope);

  /**
   * Decodes a results envelope and stamps it with its NetworkTables receive
   * time. This matches live decoding and timestamp handling. For log replay:
   * record raw frames with GetLatestRawFrame() or ReadRawFrameQueue(). Then
   * pass the bytes and the timestamp to this method. Estimates built from the
   * result have latency-compensated timestamps.
   *
   * @param envelope The raw MessagePack results dump
   * @param receiveTimestampMicros NetworkTables receive time in microseconds
   *        (local NetworkTables timebase, WPILib alpha-6 or older), for
   *        example wpi::nt::TimestampedRaw::time
   */
  static LimelightResults Decode(std::span<const uint8_t> envelope,
                                 int64_t receiveTimestampMicros);

  /**
   * @return The current health of the camera from the point of view of this
   *         consumer. Status::OK means a decodable frame arrived within the
   *         stale threshold. The threshold is STALE_FRAME_SECONDS unless you
   *         override it with WithStaleFrameThreshold().
   */
  Status GetStatus();

  /**
   * @return True if the camera is reachable. The status is not Status::NO_DATA
   *         and not Status::STALE
   */
  bool IsConnected();

  /**
   * @return True if the camera is connected, sends fresh frames, and has at
   *         least one valid target. Returns false when the newest frame is
   *         older than the stale threshold.
   */
  bool HasTarget();

  /**
   * @return Horizontal offset from crosshair to target in degrees. This value
   *         holds the last received value after a disconnect. Check HasTarget()
   *         every loop.
   */
  wpi::units::degree_t GetTX();

  /**
   * @return Vertical offset from crosshair to target in degrees. This value
   *         holds the last received value after a disconnect. Check HasTarget()
   *         every loop.
   */
  wpi::units::degree_t GetTY();

  /**
   * @return Horizontal offset from principal pixel to target in degrees
   *         (crosshair-independent)
   */
  wpi::units::degree_t GetTXNoCrosshair();

  /**
   * @return Vertical offset from principal pixel to target in degrees
   *         (crosshair-independent)
   */
  wpi::units::degree_t GetTYNoCrosshair();

  /**
   * @return Target area as a percentage of the image (0-100). This value holds
   *         the last received value after a disconnect. Check HasTarget() every
   *         loop.
   */
  double GetTargetAreaPercent();

  /**
   * @return 3D distance from the camera to the primary fiducial target in
   *         meters. 0 if not available
   */
  wpi::units::meter_t GetTargetDistance();

  /**
   * @return The ID of the primary AprilTag, the tag that tx, ty, and ta
   *         describe. -1 if the latest frame has no fiducials, or if a
   *         priority tag ID is set and that tag is not in view. This value
   *         holds the last received value after a disconnect. Check
   *         HasTarget() every loop.
   */
  int GetPrimaryTagID();

  /**
   * @return Total number of retro, fiducial, detector, classifier, and
   *         barcode targets in the latest frame
   */
  int GetTargetCount();

  /**
   * @return Active pipeline index (0-9). -1 before the first frame arrives
   */
  int GetCurrentPipelineIndex();

  /**
   * @return Active pipeline type, for example "pipe_fiducial", "pipe_color",
   *         or "pipe_detector"
   */
  const std::string& GetCurrentPipelineType();

  /**
   * @return Targeting/pipeline latency in milliseconds
   */
  wpi::units::millisecond_t GetTargetingLatency();

  /**
   * @return Capture latency in milliseconds
   */
  wpi::units::millisecond_t GetCaptureLatency();

  /**
   * @return IMU state from the latest frame
   */
  const IMUData& GetIMUData();

  /**
   * @return Frames per second, averaged over 32 frames by the camera. 0 before
   *         the first frame arrives or when the camera software does not
   *         report it. This value holds the last received value after a
   *         disconnect
   */
  double GetFPS();

  /**
   * @return Hardware/system stats from the latest frame
   */
  const HardwareData& GetHardwareData();

  /**
   * @return The active camera intrinsics, scaled to the current processing
   *         resolution: the camera matrix, the OpenCV distortion coefficients,
   *         and the FOV
   */
  const CameraIntrinsics& GetCameraIntrinsics();

  /**
   * @return True if the camera uses a user-uploaded calibration instead of a
   *         built-in default. See CameraIntrinsics::customCalibration. False
   *         before the first frame arrives.
   */
  bool IsUsingCustomCalibration();

  /**
   * @return Data set by a python snapscript via llpython
   */
  const std::vector<double>& GetPythonScriptData();

  // ---- Pose Estimates ----

  /**
   * Gets the pose estimate of the given type from the newest frame. This getter
   * can return the same frame many times, also after a disconnect. Use
   * ReadAcceptedPoseEstimates() for fusion. Use GetStatus() for current camera
   * health.
   *
   * @param type Which pose estimate to produce
   */
  PoseEstimate GetPoseEstimate(PoseEstimateType type);

  // ---- Queue reads ----

  /**
   * Decodes and returns every buffered results envelope received since the last
   * queue read. The queue holds 20 frames. If more frames arrive between reads,
   * the oldest frames are discarded. The newest frame also becomes the result
   * of GetLatestResults().
   *
   * Use only one queue reading method per camera. The queue reading methods are
   * this method, ReadPoseEstimateQueue(), ReadAcceptedPoseEstimates(), and
   * ReadRawFrameQueue(). If you need multiple pose estimate types or other
   * values from each frame, read the queue here once per loop and call
   * GetPoseEstimate(const LimelightResults&, PoseEstimateType) for each frame.
   * Other getters only read the newest frame and do not consume the queue.
   *
   * @return All buffered frames, oldest first. Empty if no new frame arrived
   */
  std::vector<LimelightResults> ReadResultsQueue();

  /**
   * Reads every frame received since the last queue read and returns one pose
   * estimate for each. This lets your pose estimator use every vision update.
   * Check PoseEstimate::IsValid() on each estimate before you fuse it.
   *
   * This method consumes the queue. Do not use another queue reading method
   * for this camera.
   *
   * @param type Which pose estimate to produce for each frame
   * @return One pose estimate for each frame, oldest first
   */
  std::vector<PoseEstimate> ReadPoseEstimateQueue(PoseEstimateType type);

  /**
   * Reads every frame received since the last queue read. Returns only the pose
   * estimates that passed validation and filtering. Each queued frame is
   * processed one time. The pose estimator decides if the timestamp is still
   * in range.
   *
   * @code
   * for (const auto& estimate : camera.ReadAcceptedPoseEstimates(
   *          limelight::PoseEstimateType::MT2_WPIBLUE)) {
   *   poseEstimator.AddVisionMeasurement(estimate.pose,
   *                                      estimate.timestamp,
   *                                      estimate.stdDevs);
   * }
   * @endcode
   *
   * Telemetry shows the newest estimate and keeps rejection counters. Use
   * ReadPoseEstimateQueue() to inspect every rejected estimate.
   *
   * This method consumes the queue. Do not use another queue reading method
   * for this camera.
   *
   * @param type Which pose estimate to produce for each frame
   * @return The accepted estimates, oldest first. Empty if no new frame arrived
   *         or no estimate passed
   */
  std::vector<PoseEstimate> ReadAcceptedPoseEstimates(PoseEstimateType type);

  /**
   * Returns the newest raw results envelope without decoding it. The result has
   * the MessagePack bytes and the NetworkTables receive timestamp in
   * microseconds (local NetworkTables timebase). This method does not consume
   * the frame queue. Use it with Decode(std::span<const uint8_t>, int64_t) for
   * logging and replay.
   *
   * @return The newest raw frame. The value is empty if no frame has arrived
   */
  wpi::nt::TimestampedRaw GetLatestRawFrame();

  /**
   * Reads every raw envelope received since the last queue read, without
   * decoding. Use this for logging and replay systems. These systems record raw
   * frames and decode them with Decode(std::span<const uint8_t>, int64_t), live
   * or from a log.
   *
   * This method consumes the queue. Do not use another queue reading method
   * for this camera.
   *
   * @return All buffered raw frames, oldest first. Empty if no new frame
   *         arrived
   */
  std::vector<wpi::nt::TimestampedRaw> ReadRawFrameQueue();

  /**
   * @return The full 3D robot pose for the given estimate type. The type
   *         selects the origin and the algorithm
   */
  wpi::math::Pose3d GetRobotPose(PoseEstimateType type);

  /**
   * @return Camera pose in robot space (meters, degrees) as a Pose3d
   */
  wpi::math::Pose3d GetCameraPose_RobotSpace();

  /**
   * Builds a pose estimate of the given type from one results envelope. Applies
   * the PoseEstimateConfig for the algorithm of the estimate. Use this with
   * ReadResultsQueue() when you want to inspect multiple estimate types (for
   * example MT1 and MT2) from the same frame.
   *
   * @param results The results envelope to build from
   * @param type Which pose estimate to produce
   */
  PoseEstimate GetPoseEstimate(const LimelightResults& results,
                               PoseEstimateType type);

  // ---- Control ----

  /**
   * Switches to the given pipeline.
   * @param pipelineIndex Pipeline index (0-9)
   */
  void SetPipelineIndex(int pipelineIndex);

  /**
   * Publishes a pipeline configuration override to this camera, enables or
   * disables it, and flushes NetworkTables immediately. The ten pipelines on
   * the camera do not change. You can switch between them and the override at
   * any time with SetUsePipelineConfigurationOverride().
   *
   * Create the PipelineConfiguration during robot initialization. Publishing is
   * only a NetworkTables write. It does not access the disk. You can switch
   * between several prepared configurations during a match:
   * @code
   * // RobotInit
   * using limelight::Limelight;
   * using limelight::PipelineConfiguration;
   * auto aiming = PipelineConfiguration::FromDeployFolder("aiming");
   * // whenever
   * camera.SetPipelineConfigurationOverride(aiming);
   * @endcode
   *
   * @param config The configuration to publish. The method ignores a
   *        configuration that is not valid and prints a warning
   * @param enable True (default) to enable the override immediately. False to
   *        stage it without enabling it yet
   */
  void SetPipelineConfigurationOverride(const PipelineConfiguration& config,
                                        bool enable = true);

  /**
   * Clears the published pipeline configuration override. Flushes NetworkTables
   * immediately. If the override was running, the camera returns immediately to
   * the pipeline selected by SetPipelineIndex(). Otherwise, it returns when the
   * override is next disabled.
   */
  void ClearPipelineConfigurationOverride();

  /**
   * Enables or disables the pipeline configuration override. While enabled, the
   * camera runs the pipeline published with SetPipelineConfigurationOverride().
   * While disabled, the camera runs the pipeline selected by
   * SetPipelineIndex(). The published override stays on the camera in both
   * states. You can switch between the two at any time.
   *
   * @param use True to run the override. False to run the indexed pipeline
   */
  void SetUsePipelineConfigurationOverride(bool use);

  /**
   * Reads back whether the camera runs the pipeline configuration override. The
   * value comes from the latest results envelope. It can differ from the value
   * requested with SetUsePipelineConfigurationOverride(). For example, the
   * camera web interface can force the override off.
   *
   * @return True if the camera reports that the override is running
   */
  bool IsPipelineConfigurationOverrideEnabled();

  /**
   * @return The camera's pipeline configuration override state from the
   *         latest results envelope
   */
  PipelineConfigurationOverrideState GetPipelineConfigurationOverrideState();

  /**
   * @return True if the camera localizes with the shared field map published
   *         with SetSharedMap(). The value comes from the latest results
   * envelope
   */
  bool IsSharedMapActive();

  /**
   * @return The camera's shared field map state from the latest results
   *         envelope
   */
  SharedMapState GetSharedMapState();

  /**
   * Publishes a shared field map on the "limelightshared" table. Flushes
   * NetworkTables immediately. Publishing is only a NetworkTables write. All
   * file IO and validation happened when the FieldMap was created. While the
   * shared map is not empty, every Limelight on the network localizes with it
   * instead of its uploaded map.
   *
   * @param fieldMap The field map to publish. The method ignores a field map
   *        that is not valid and prints a warning
   */
  static void SetSharedMap(const FieldMap& fieldMap);

  /**
   * Clears the shared field map. Flushes NetworkTables immediately. Every
   * Limelight on the network returns to its own uploaded map.
   */
  static void ClearSharedMap();

  /**
   * Sets the priority AprilTag ID for tx/ty targeting.
   * @param id Priority tag ID
   */
  void SetPriorityTagIDOverride(int id);

  /** Clears the priority AprilTag ID override. tx/ty targeting returns to the
   *  target selection of the pipeline. */
  void ClearPriorityTagIDOverride();

  /**
   * Sets the LED behavior.
   */
  void SetLEDMode(LEDMode mode);

  /**
   * Sets the crop window. The crop window in the web interface must be fully
   * open (as large as possible).
   * @param cropXMin Minimum X value (-1 to 1)
   * @param cropXMax Maximum X value (-1 to 1)
   * @param cropYMin Minimum Y value (-1 to 1)
   * @param cropYMax Maximum Y value (-1 to 1)
   */
  void SetCropWindowOverride(double cropXMin, double cropXMax, double cropYMin,
                             double cropYMax);

  /** Clears the crop window override, returning to the full image. */
  void ClearCropWindowOverride();

  /**
   * Sets the keystone modification for the crop window.
   * @param horizontal Horizontal keystone value (-0.95 to 0.95)
   * @param vertical Vertical keystone value (-0.95 to 0.95)
   */
  void SetKeystoneOverride(double horizontal, double vertical);

  /** Clears the keystone override. */
  void ClearKeystoneOverride();

  /**
   * Moves the 3D targeting point away from the center of the primary in-view
   * fiducial. The offset is in target space (the coordinate system of the
   * target: x = forward, y = left, z = up).
   *
   * @param forward Forward (x) offset from the target in meters
   * @param left Left (y) offset from the target in meters
   * @param up Up (z) offset from the target in meters
   */
  void SetFiducial3DOffsetOverride(wpi::units::meter_t forward,
                                   wpi::units::meter_t left,
                                   wpi::units::meter_t up);

  /**
   * Moves the 3D targeting point away from the center of the primary in-view
   * fiducial. The offset is in target space (the coordinate system of the
   * target). Same as SetFiducial3DOffsetOverride(wpi::units::meter_t,
   * wpi::units::meter_t, wpi::units::meter_t) with a Translation3d.
   *
   * @param offset Offset from the target in meters (x = forward, y = left,
   *        z = up)
   */
  void SetFiducial3DOffsetOverride(const wpi::math::Translation3d& offset);

  /** Clears the fiducial 3D offset override. The 3D targeting point returns to
   *  the center of the primary in-view fiducial. */
  void ClearFiducial3DOffsetOverride();

  /**
   * (ADVANCED) Sets the individual robot orientation of this camera for the
   * MegaTag2 algorithm. Almost all robots should use
   * SetSharedRobotOrientation() instead, which updates every camera in one
   * call.
   *
   * Calling this method opts this camera out of the shared orientation so it
   * reads only its own `robot_orientation_set` topic going forward. Call
   * SetUseSharedOrientation(true) only if you explicitly want this camera to
   * resume following SetSharedRobotOrientation().
   *
   * @param yaw Robot yaw in WPILib blue-alliance coordinates (degrees,
   *        counter-clockwise positive, 0 facing away from the blue alliance
   *        wall)
   * @param flush True to flush NetworkTables immediately. Pass false when you
   *        update several cameras in one loop. Then call FlushNT() one time.
   */
  void SetRobotOrientation(wpi::units::degree_t yaw, bool flush);

  /**
   * (ADVANCED) Sets the full individual robot orientation of this camera for
   * the MegaTag2 algorithm. Almost all robots should use
   * SetSharedRobotOrientation() instead. Calling this method permanently opts
   * this camera out of the shared orientation until
   * SetUseSharedOrientation(true) is called.
   *
   * @param yaw Robot yaw in WPILib blue-alliance coordinates (degrees,
   *        counter-clockwise positive)
   * @param yawRate (optional, may be 0) Angular velocity of robot yaw in
   *        degrees per second
   * @param pitch (optional, may be 0) Robot pitch in degrees
   * @param pitchRate (optional, may be 0) Angular velocity of robot pitch in
   *        degrees per second
   * @param roll (optional, may be 0) Robot roll in degrees
   * @param rollRate (optional, may be 0) Angular velocity of robot roll in
   *        degrees per second
   * @param flush True to flush NetworkTables immediately. Pass false when you
   *        update several cameras in one loop. Then call FlushNT() one time.
   */
  void SetRobotOrientation(wpi::units::degree_t yaw,
                           wpi::units::degrees_per_second_t yawRate,
                           wpi::units::degree_t pitch,
                           wpi::units::degrees_per_second_t pitchRate,
                           wpi::units::degree_t roll,
                           wpi::units::degrees_per_second_t rollRate,
                           bool flush);

  /**
   * (ADVANCED) Controls whether this camera reads the shared orientation from
   * SetSharedRobotOrientation(). Cameras follow the shared orientation by
   * default. Calling SetRobotOrientation() opts a camera out so it uses only
   * its own orientation. Call this method with true to return the camera to the
   * shared orientation.
   *
   * @param useShared True to follow the shared orientation. False to use only
   *        the individual orientation of this camera
   */
  void SetUseSharedOrientation(bool useShared);

  /**
   * Sets the robot orientation for MegaTag2 on the shared "limelightshared"
   * table. Flushes NetworkTables immediately. This is the recommended method
   * for almost all robots: every Limelight on the network reads this table so
   * one call updates all cameras.
   *
   * Each camera follows this shared orientation unless it was opted out by
   * calling SetRobotOrientation() or SetUseSharedOrientation(false). For
   * example, a turret camera can use SetRobotOrientation() while every other
   * camera follows the shared value.
   *
   * @param yaw Robot yaw in WPILib blue-alliance coordinates (degrees,
   *        counter-clockwise positive, 0 facing away from the blue alliance
   *        wall)
   */
  static void SetSharedRobotOrientation(wpi::units::degree_t yaw);

  /**
   * Sets the full shared robot orientation for MegaTag2 on the
   * "limelightshared" table. Flushes NetworkTables immediately. This is the
   * recommended method for almost all robots. Each camera follows this shared
   * orientation unless it was opted out with SetRobotOrientation() or
   * SetUseSharedOrientation(false).
   *
   * @param yaw Robot yaw in WPILib blue-alliance coordinates (degrees,
   *        counter-clockwise positive)
   * @param yawRate (optional, may be 0) Angular velocity of robot yaw in
   *        degrees per second
   * @param pitch (optional, may be 0) Robot pitch in degrees
   * @param pitchRate (optional, may be 0) Angular velocity of robot pitch in
   *        degrees per second
   * @param roll (optional, may be 0) Robot roll in degrees
   * @param rollRate (optional, may be 0) Angular velocity of robot roll in
   *        degrees per second
   */
  static void SetSharedRobotOrientation(
      wpi::units::degree_t yaw, wpi::units::degrees_per_second_t yawRate,
      wpi::units::degree_t pitch, wpi::units::degrees_per_second_t pitchRate,
      wpi::units::degree_t roll, wpi::units::degrees_per_second_t rollRate);

  /**
   * Configures the robot-yaw source for MegaTag2 localization.
   */
  void SetIMUMode(IMUMode mode);

  /**
   * Configures the complementary filter alpha for the IMU assist modes (modes 3
   * and 4).
   * @param alpha Default .001. Higher values converge on the assist source
   *        faster.
   */
  void SetIMUAssistAlpha(double alpha);

  /**
   * Configures the throttle value. The Limelight skips `throttle` frames
   * between processed frames. Set 100-200 while the robot is disabled to reduce
   * heat. Use WithStaleFrameThreshold() with this so GetStatus() does not
   * report the camera as stale.
   *
   * @param throttle Default 0. The camera processes one frame, then skips this
   *        many frames.
   */
  void SetThrottle(int throttle);

  /**
   * Overrides the valid AprilTag IDs for localization. Tags not in this list
   * are ignored for robot pose estimation. They do not get the "fielded" flag.
   * @param validIDs Valid AprilTag IDs to track
   */
  void SetFiducialIDFiltersOverride(std::span<const int> validIDs);

  /** Clears the AprilTag ID filter override. The camera returns to the ID
   *  filters of the pipeline. */
  void ClearFiducialIDFiltersOverride();

  /**
   * Overrides the AprilTag detector's downscaling factor.
   */
  void SetFiducialDownscalingOverride(DownscaleOverride downscale);

  /** Clears the AprilTag downscaling override. The camera returns to the
   *  downscale configured in the current pipeline. */
  void ClearFiducialDownscalingOverride();

  /**
   * Sets the camera pose relative to the robot. You can call this every loop.
   * Use it to track a camera on a moving mechanism (elevator, turret). An
   * all-zero pose is the clear value, so the camera returns to the pose from
   * the web interface.
   *
   * @param forward Forward (x) offset in meters
   * @param left Left (y) offset in meters
   * @param up Up (z) offset in meters
   * @param roll Roll angle in degrees
   * @param pitch Pitch angle in degrees
   * @param yaw Yaw angle in degrees
   * @param flush True to flush NetworkTables immediately. Pass false when you
   *        update several cameras in one loop. Then call FlushNT() one time.
   */
  void SetCameraPose_RobotSpaceOverride(wpi::units::meter_t forward,
                                        wpi::units::meter_t left,
                                        wpi::units::meter_t up,
                                        wpi::units::degree_t roll,
                                        wpi::units::degree_t pitch,
                                        wpi::units::degree_t yaw, bool flush);

  /**
   * Sets the camera pose relative to the robot. The camera applies updates
   * live. See SetCameraPose_RobotSpaceOverride(wpi::units::meter_t,
   * wpi::units::meter_t, wpi::units::meter_t, wpi::units::degree_t,
   * wpi::units::degree_t, wpi::units::degree_t, bool).
   *
   * @param cameraPoseRobotSpace The pose of the camera relative to the robot
   *        center (x = forward, y = left, z = up, in meters). An all-zero pose
   *        is the clear value
   * @param flush True to flush NetworkTables immediately. Pass false when you
   *        update several cameras in one loop. Then call FlushNT() one time.
   */
  void SetCameraPose_RobotSpaceOverride(
      const wpi::math::Pose3d& cameraPoseRobotSpace, bool flush);

  /**
   * Clears the camera pose override. Flushes NetworkTables immediately. The
   * camera returns to the camera pose configured in its web interface.
   */
  void ClearCameraPose_RobotSpaceOverride();

  /**
   * Sends data to a running python snapscript via llrobot.
   */
  void SetPythonScriptData(std::span<const double> outgoingPythonData);

  /**
   * Triggers a snapshot capture. The Limelight firmware rate-limits this.
   */
  void TriggerSnapshot();

  /**
   * Resets the object counter of a counter pipeline to zero. The camera resets
   * when the value changes, so calling this every loop resets every loop.
   */
  void ResetCounter();

  /**
   * Enables or pauses the rewind buffer recording.
   * @param enabled True to enable recording. False to pause. Default true on
   *        supported platforms.
   */
  void SetRewindEnabled(bool enabled);

  /**
   * Triggers a rewind capture with the given duration. The maximum duration is
   * 165 seconds. The camera rate-limits this.
   * @param duration Duration of the rewind capture in seconds (maximum
   *        165)
   */
  void TriggerRewindCapture(wpi::units::second_t duration);

  /**
   * Flushes NetworkTables immediately. These methods call it automatically: the
   * pose-setting constructors, SetSharedRobotOrientation(),
   * SetPipelineConfigurationOverride(), ClearPipelineConfigurationOverride(),
   * SetSharedMap(), ClearSharedMap(), ClearCameraPose_RobotSpaceOverride(), and
   * SetRobotOrientation() / SetCameraPose_RobotSpaceOverride() when their
   * flush argument is true. The other setters and Clear methods do not flush.
   * Call it yourself after a group of them.
   */
  static void FlushNT();

 private:
  static LimelightResults DecodeFrame(std::span<const uint8_t> envelope,
                                      int64_t receiveTimestampMicros);
  void WarnIfProtocolNewer();
  Status ComputeStatus() const;
  const PoseEstimateConfig& ConfigFor(PoseEstimateType type) const;
  static int CountFieldedFiducials(
      const std::vector<FiducialTarget>& fiducials);
  static bool HasNonfiniteData(const PoseEstimate& estimate);
  static bool IsUsableStdDev(double value);
  bool PublishCameraPose(wpi::units::meter_t forward, wpi::units::meter_t left,
                         wpi::units::meter_t up, wpi::units::degree_t roll,
                         wpi::units::degree_t pitch, wpi::units::degree_t yaw);
  void SetRobotOrientationInternal(wpi::units::degree_t yaw,
                                   wpi::units::degrees_per_second_t yawRate,
                                   wpi::units::degree_t pitch,
                                   wpi::units::degrees_per_second_t pitchRate,
                                   wpi::units::degree_t roll,
                                   wpi::units::degrees_per_second_t rollRate,
                                   bool flush);
  void UnpublishTelemetry();
  void PublishPoseTelemetry(const PoseEstimate& estimate,
                            std::span<const double> cameraPoseRobotSpace,
                            bool liveFrame);
  void CountPoseEstimate(const PoseEstimate& estimate);
  void PublishHealthTelemetry();
  static std::string_view StatusName(Status status);
  static std::shared_ptr<wpi::nt::NetworkTable> SharedFieldTable();

  std::string m_name;
  std::shared_ptr<wpi::nt::NetworkTable> m_table;
  std::shared_ptr<wpi::nt::NetworkTable> m_telemetryTable;
  wpi::nt::RawSubscriber m_resultsSubscriber;
  wpi::nt::IntegerSubscriber m_protocolVersionSubscriber;

  LimelightResults m_latestResults;
  int64_t m_lastDecodedTimestamp = -1;

  double m_staleFrameSeconds = STALE_FRAME_SECONDS;
  bool m_protocolWarningPrinted = false;

  PoseEstimateConfig m_megaTag1Config = PoseEstimateConfig::DefaultMT1();
  PoseEstimateConfig m_megaTag2Config = PoseEstimateConfig::DefaultMT2();
  bool m_telemetryEnabled = true;
  std::array<std::unique_ptr<detail::PoseTelemetry>, kPoseEstimateTypeCount>
      m_poseTelemetry;
  std::unique_ptr<detail::PoseCountsTelemetry> m_poseCountsTelemetry;
  std::optional<wpi::nt::StringPublisher> m_fieldTypeTelemetry;
  std::optional<wpi::nt::BooleanPublisher> m_connectedTelemetry;
  std::optional<wpi::nt::BooleanPublisher> m_customCalibrationTelemetry;
  std::optional<wpi::nt::StringPublisher> m_statusTelemetry;
};

}  // namespace limelight

#include "limelight/detail/LimelightImpl.h"
