// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <stdexcept>
#include <string>
#include <string_view>

#include "limelight/PipelineConfiguration.h"
#include "limelight/detail/Loaders.h"

namespace limelight {

inline PipelineConfiguration PipelineConfiguration::FromString(
    std::string_view contents) {
  if (contents.empty()) {
    throw std::invalid_argument(
        "Pipeline configuration contents must not be empty");
  }
  if (contents.size() > detail::kMaxPipelineConfigurationOverrideBytes) {
    throw std::invalid_argument(
        "Pipeline configuration exceeds " +
        std::to_string(detail::kMaxPipelineConfigurationOverrideBytes) +
        " bytes");
  }
  return PipelineConfiguration{std::string{contents}};
}

inline PipelineConfiguration PipelineConfiguration::FromDeployDirectory(
    std::string_view deployRelativePath) {
  if (deployRelativePath.empty()) {
    throw std::invalid_argument(
        "Pipeline configuration path must not be empty");
  }
  return FromString(detail::ReadDeployFileForNT(
      deployRelativePath, ".vpr",
      detail::kMaxPipelineConfigurationOverrideBytes,
      "pipeline configuration"));
}

}  // namespace limelight
