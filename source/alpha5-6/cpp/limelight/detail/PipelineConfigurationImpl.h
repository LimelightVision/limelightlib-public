// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <string>
#include <string_view>

#include "limelight/PipelineConfiguration.h"
#include "limelight/detail/Loaders.h"

namespace limelight {

inline PipelineConfiguration PipelineConfiguration::FromString(
    std::string_view contents) {
  if (contents.empty()) {
    detail::WarnLoader("pipeline configuration rejected: no contents");
    return PipelineConfiguration{};
  }
  if (contents.size() > detail::kMaxPipelineConfigurationOverrideBytes) {
    detail::WarnLoader(
        "pipeline configuration rejected: larger than " +
        std::to_string(detail::kMaxPipelineConfigurationOverrideBytes) +
        " bytes");
    PipelineConfiguration bad;
    bad.m_status = LoadStatus::TOO_LARGE;
    return bad;
  }
  PipelineConfiguration config;
  config.m_contents = std::string{contents};
  config.m_status = LoadStatus::OK;
  return config;
}

inline PipelineConfiguration PipelineConfiguration::FromDeployDirectory(
    std::string_view deployRelativePath) {
  if (deployRelativePath.empty()) {
    detail::WarnLoader("no pipeline configuration file name given");
    return PipelineConfiguration{};
  }
  detail::LoadedFile loaded = detail::ReadDeployFileForNT(
      deployRelativePath, ".vpr",
      detail::kMaxPipelineConfigurationOverrideBytes, "pipeline configuration");
  if (loaded.status != LoadStatus::OK) {
    PipelineConfiguration bad;
    bad.m_status = loaded.status;
    return bad;
  }
  return FromString(loaded.contents);
}

}  // namespace limelight
