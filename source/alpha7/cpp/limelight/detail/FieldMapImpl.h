// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <stdexcept>
#include <string>
#include <string_view>

#include "limelight/FieldMap.h"
#include "limelight/detail/Loaders.h"

namespace limelight {

inline FieldMap FieldMap::FromString(std::string_view contents) {
  if (contents.empty()) {
    throw std::invalid_argument("Field map contents must not be empty");
  }
  if (contents.size() > detail::kMaxSharedMapBytes) {
    throw std::invalid_argument("Field map exceeds " +
                                std::to_string(detail::kMaxSharedMapBytes) +
                                " bytes");
  }
  return FieldMap{std::string{contents}};
}

inline FieldMap FieldMap::FromDeployDirectory(
    std::string_view deployRelativePath) {
  if (deployRelativePath.empty()) {
    throw std::invalid_argument("Field map path must not be empty");
  }
  return FromString(detail::ReadDeployFileForNT(
      deployRelativePath, ".fmap", detail::kMaxSharedMapBytes, "field map"));
}

}  // namespace limelight
