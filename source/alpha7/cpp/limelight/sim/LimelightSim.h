// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>
#include <string_view>
#include <vector>

#include "limelight/FieldMap.h"
#include "limelight/Limelight.h"
#include "limelight/PipelineConfiguration.h"
#include "limelight/sim/Hardware.h"
#include "wpi/math/geometry/Pose2d.hpp"
#include "wpi/math/geometry/Pose3d.hpp"
#include "wpi/units/angle.hpp"
#include "wpi/units/frequency.hpp"
#include "wpi/units/length.hpp"
#include "wpi/units/time.hpp"

namespace limelight::sim {

/**
 * A simulated Limelight camera for desktop simulation.
 *
 * The sim is a fake camera on NetworkTables. It publishes real results
 * envelopes to the camera's `results_msgpack` topic. It reads the same control
 * keys a camera reads. The Limelight class decodes the envelopes unchanged and
 * does not know it is talking to a simulation.
 *
 * Only AprilTag pipelines are simulated. The sim projects the tags of the field
 * map into the camera image with the preset's calibration and reports the
 * visible ones. MegaTag1 and MegaTag2 pose estimates are the true robot pose
 * plus noise. The noise comes from the camera geometry. Any other pipeline type
 * behaves as a camera that sees nothing.
 *
 * @code
 * // Robot code, identical in sim and on the robot
 * limelight::Limelight camera{"limelight", cameraPoseRobotSpace};
 * limelight::Limelight::SetSharedMap(
 *     limelight::FieldMap::FromDeployFolder("field"));
 *
 * // SimulationInit
 * limelight::sim::LimelightSim sim{camera,
 *                                  limelight::sim::Hardware::LIMELIGHT_4};
 * sim.SetPipeline(0, limelight::PipelineConfiguration::FromDeployFolder(
 *                        "aiming"));
 *
 * // SimulationPeriodic
 * sim.Update(drivetrainSim.GetPose());
 * @endcode
 *
 * Use one instance per physical camera. Construct it only in simulation.
 */
class LimelightSim {
 public:
  /** Root of the visualization topics: `limelight_sim/<name>/`. */
  static constexpr std::string_view VISUALIZATION_TABLE = "limelight_sim";

  /**
   * Creates a simulated camera for an existing Limelight. The camera name comes
   * from the object, so it is defined once.
   *
   * @param camera The camera object robot code uses
   * @param hardware The camera model to simulate
   */
  LimelightSim(const Limelight& camera, const Hardware& hardware);

  /**
   * Creates a simulated camera by name, for tests that run without a Limelight
   * object.
   *
   * @param name The camera's NetworkTables name
   * @param hardware The camera model to simulate
   */
  LimelightSim(std::string_view name, const Hardware& hardware);

  LimelightSim(const LimelightSim&) = delete;
  LimelightSim& operator=(const LimelightSim&) = delete;
  LimelightSim(LimelightSim&&) noexcept;
  LimelightSim& operator=(LimelightSim&&) noexcept;
  ~LimelightSim();

  /**
   * Sets the field map directly. Not needed when robot code publishes the
   * shared map with Limelight::SetSharedMap(), which the sim reads first. A map
   * may carry a low poly field mesh as `glbBase64`. It blocks the camera's
   * view, so a tag behind a structure is hidden.
   *
   * @param map A valid field map
   * @return this, for chaining
   */
  LimelightSim& SetFieldMap(const FieldMap& map) &;

  /** @copydoc SetFieldMap(const FieldMap&)& */
  LimelightSim&& SetFieldMap(const FieldMap& map) &&;

  /**
   * Sets the camera pose in robot space. Not needed when robot code publishes
   * it through the Limelight constructor or
   * Limelight::SetCameraPose_RobotSpaceOverride(), which the sim reads first.
   *
   * @param pose Camera pose relative to the robot center (x forward, y left, z
   *        up)
   * @return this, for chaining
   */
  LimelightSim& SetCameraPose(const wpi::math::Pose3d& pose) &;

  /** @copydoc SetCameraPose(const wpi::math::Pose3d&)& */
  LimelightSim&& SetCameraPose(const wpi::math::Pose3d& pose) &&;

  /**
   * Assigns a pipeline file to a pipeline index, so
   * Limelight::SetPipelineIndex() selects it in sim the way the web UI pipeline
   * at that index would on the robot. Indices without an assignment are
   * AprilTag pipelines with no ID filter. Passing an invalid configuration
   * clears the assignment.
   *
   * @param index Pipeline index, 0-9
   * @param config The pipeline file. An invalid configuration clears the
   *        assignment
   * @return this, for chaining
   */
  LimelightSim& SetPipeline(int index, const PipelineConfiguration& config) &;

  /** @copydoc SetPipeline(int, const PipelineConfiguration&)& */
  LimelightSim&& SetPipeline(int index, const PipelineConfiguration& config) &&;

  /**
   * Clears any pipeline assignment at the given index, returning it to the
   * default AprilTag pipeline.
   *
   * @param index Pipeline index, 0-9
   * @return this, for chaining
   */
  LimelightSim& ClearPipeline(int index) &;

  /** @copydoc ClearPipeline(int)& */
  LimelightSim&& ClearPipeline(int index) &&;

  /**
   * Seeds the noise source so a run is repeatable.
   *
   * @param seed Random seed
   * @return this, for chaining
   */
  LimelightSim& WithSeed(uint64_t seed) &;

  /** @copydoc WithSeed(uint64_t)& */
  LimelightSim&& WithSeed(uint64_t seed) &&;

  /**
   * Sets how far the sim can see a tag.
   *
   * @param distance Maximum tag distance. Default 8 m
   * @return this, for chaining
   */
  LimelightSim& WithMaxRange(wpi::units::meter_t distance) &;

  /** @copydoc WithMaxRange(wpi::units::meter_t)& */
  LimelightSim&& WithMaxRange(wpi::units::meter_t distance) &&;

  /**
   * Sets the steepest angle at which a tag is still detected.
   *
   * @param angle Angle between the tag normal and the line to the camera.
   *        Default 75 deg
   * @return this, for chaining
   */
  LimelightSim& WithMaxViewAngle(wpi::units::degree_t angle) &;

  /** @copydoc WithMaxViewAngle(wpi::units::degree_t)& */
  LimelightSim&& WithMaxViewAngle(wpi::units::degree_t angle) &&;

  /**
   * Sets the corner detection noise in pixels. This is the one knob behind pose
   * error and ambiguity. Zero makes every estimate exact.
   *
   * @param pixels Standard deviation of a corner position in pixels. Default
   *        0.25
   * @return this, for chaining
   */
  LimelightSim& WithPixelNoise(double pixels) &;

  /** @copydoc WithPixelNoise(double)& */
  LimelightSim&& WithPixelNoise(double pixels) &&;

  /**
   * Sets the latency ranges the sim reports.
   *
   * @param captureMin Minimum capture latency. Default 4 ms
   * @param captureMax Maximum capture latency. Default 8 ms
   * @param targetingMin Minimum targeting latency. Default 10 ms
   * @param targetingMax Maximum targeting latency. Default 25 ms
   * @return this, for chaining
   */
  LimelightSim& WithLatency(wpi::units::millisecond_t captureMin,
                            wpi::units::millisecond_t captureMax,
                            wpi::units::millisecond_t targetingMin,
                            wpi::units::millisecond_t targetingMax) &;

  /** @copydoc WithLatency(wpi::units::millisecond_t,
   * wpi::units::millisecond_t, wpi::units::millisecond_t,
   * wpi::units::millisecond_t)& */
  LimelightSim&& WithLatency(wpi::units::millisecond_t captureMin,
                             wpi::units::millisecond_t captureMax,
                             wpi::units::millisecond_t targetingMin,
                             wpi::units::millisecond_t targetingMax) &&;

  /**
   * Overrides the preset's frame rate.
   *
   * @param framesPerSecond Frames per second before throttling
   * @return this, for chaining
   */
  LimelightSim& WithFrameRate(wpi::units::hertz_t framesPerSecond) &;

  /** @copydoc WithFrameRate(wpi::units::hertz_t)& */
  LimelightSim&& WithFrameRate(wpi::units::hertz_t framesPerSecond) &&;

  /**
   * Simulates the camera dropping off the network. While disconnected, the sim
   * publishes nothing, so Limelight::GetStatus() reports Status::STALE and then
   * the camera comes back. Off by default.
   *
   * @param disconnectsPerSecond Average number of disconnections per second
   * @param reconnectDuration How long each disconnection lasts
   * @return this, for chaining
   */
  LimelightSim& WithDisconnections(wpi::units::hertz_t disconnectsPerSecond,
                                   wpi::units::second_t reconnectDuration) &;

  /** @copydoc WithDisconnections(wpi::units::hertz_t, wpi::units::second_t)& */
  LimelightSim&& WithDisconnections(wpi::units::hertz_t disconnectsPerSecond,
                                    wpi::units::second_t reconnectDuration) &&;

  /**
   * Enables or disables the visualization topics under
   * `limelight_sim/<name>/`: the camera pose in field space, the visible tag
   * poses, and the true robot pose, for AdvantageScope and Glass. Enabled by
   * default.
   *
   * @param enabled True to publish
   * @return this, for chaining
   */
  LimelightSim& WithVisualization(bool enabled) &;

  /** @copydoc WithVisualization(bool)& */
  LimelightSim&& WithVisualization(bool enabled) &&;

  /**
   * Makes the robot follow the field mesh: on a bump or a ramp it rises and
   * tilts the way a rigid chassis does. Only Update(const wpi::math::Pose2d&)
   * uses this, since a Pose3d from the team's own physics already carries its
   * tilt. Without a mesh in the map the robot stays flat.
   *
   * @param wheelbase Distance between the front and rear wheel centers
   * @param trackWidth Distance between the left and right wheel centers
   * @return this, for chaining
   */
  LimelightSim& WithGroundContact(wpi::units::meter_t wheelbase,
                                  wpi::units::meter_t trackWidth) &;

  /** @copydoc WithGroundContact(wpi::units::meter_t, wpi::units::meter_t)& */
  LimelightSim&& WithGroundContact(wpi::units::meter_t wheelbase,
                                   wpi::units::meter_t trackWidth) &&;

  /**
   * Advances the simulation with the true robot pose. Call every simulation
   * loop. A frame is published when the frame period has elapsed.
   *
   * @param robotPose True robot pose in the blue-origin field frame
   */
  void Update(const wpi::math::Pose2d& robotPose);

  /**
   * Advances the simulation with the true robot pose. Call every simulation
   * loop. A frame is published when the frame period has elapsed.
   *
   * @param robotPose True robot pose in the blue-origin field frame
   */
  void Update(const wpi::math::Pose3d& robotPose);

  /**
   * Returns the IDs of the tags visible in the most recent frame.
   *
   * @return Tag IDs, in sorted/map order
   */
  const std::vector<int>& GetVisibleTagIds() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace limelight::sim

#include "limelight/sim/detail/LimelightSimImpl.h"
