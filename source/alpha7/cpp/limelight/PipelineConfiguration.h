// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <cstddef>
#include <string>
#include <string_view>

#include "limelight/LoadStatus.h"

namespace limelight {

/**
 * An immutable, validated pipeline configuration override. It holds the
 * contents of a .vpr file. Create it one time during robot initialization.
 * All file IO and size validation happen at that time. Then publish it at
 * any time with SetPipelineConfigurationOverride(const
 * PipelineConfiguration&).
 * @code
 * // RobotInit
 * using limelight::Limelight;
 * using limelight::PipelineConfiguration;
 * auto aiming = PipelineConfiguration::FromDeployDirectory("aiming");
 * auto intake = PipelineConfiguration::FromDeployDirectory("intake");
 * // mid-match
 * camera.SetPipelineConfigurationOverride(aiming);
 * @endcode
 *
 * A failed load produces an instance where IsValid() is false.
 */
class PipelineConfiguration {
 public:
  /**
   * Wraps .vpr contents. Checks the
   * Limelight::MAX_PIPELINE_CONFIGURATION_OVERRIDE_BYTES size cap one time.
   *
   * @param contents The .vpr pipeline file contents
   * @return The wrapped configuration. Not valid when the contents are empty
   *         or too large
   */
  static PipelineConfiguration FromString(std::string_view contents);

  /**
   * Reads a .vpr pipeline file from the deploy directory of the robot program
   * (src/main/deploy in the robot project). If the read fails, this method
   * prints a warning and returns a configuration that is not valid.
   *
   * @param deployRelativePath The pipeline file relative to the deploy
   *        directory, for example "aiming" or "pipelines/aiming.vpr". ".vpr"
   * is added when missing
   * @return The loaded configuration. Check IsValid()
   */
  static PipelineConfiguration FromDeployDirectory(
      std::string_view deployRelativePath);

  /** @return True if this holds a usable configuration */
  bool IsValid() const { return m_status == LoadStatus::OK; }

  /** @return Why this configuration is or is not usable */
  LoadStatus GetLoadStatus() const { return m_status; }

  /** @return The pipeline configuration file contents, or an empty string when
   * this instance is not valid. The simulation reads the file through this
   * accessor. */
  std::string_view GetContents() const { return m_contents; }

  /** @return The configuration's size in bytes, or 0 when invalid */
  size_t GetSizeBytes() const { return m_contents.size(); }

 private:
  friend class Limelight;
  std::string m_contents;
  LoadStatus m_status = LoadStatus::NO_CONTENTS;
};

}  // namespace limelight

#include "limelight/detail/PipelineConfigurationImpl.h"
