// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "limelight/sim/detail/Json.h"
#include "wpi/math/geometry/Pose3d.hpp"
#include "wpi/math/geometry/Rotation3d.hpp"
#include "wpi/math/geometry/Transform3d.hpp"
#include "wpi/math/geometry/Translation3d.hpp"
#include "wpi/units/length.hpp"
#include "wpi/util/Base64.hpp"

namespace limelight::sim::detail {

/**
 * One AprilTag entry from a field map. The point of interest is an optional
 * offset from the tag center in the tag frame (forward, left, up, in meters).
 */
struct SimTag {
  int id = -1;
  std::string family;
  double sizeMeters = 0.1651;
  wpi::math::Pose3d poseFieldCenter;
  std::vector<double> poi;
};

/**
 * Field structures as a triangle mesh, read from the optional glbBase64 of a
 * field map: a glTF binary file, base64 encoded like pngBase64. Translucent
 * materials (alphaMode == "BLEND" or alpha < 0.99) do not occlude vision.
 */
class SimFieldGeometry {
 public:
  static constexpr double kEndMarginMeters = 0.005;
  static constexpr size_t kMaxBytes = 128 * 1024;

  struct Mesh {
    std::string name;
    bool occludes = true;
    std::vector<double> vertices;
    std::vector<int> triangles;
    std::array<double, 3> min{};
    std::array<double, 3> max{};

    size_t TriangleCount() const { return triangles.size() / 3; }
  };

  std::vector<Mesh> meshes;
  std::vector<std::string> warnings;

  static SimFieldGeometry Parse(const JsonObject& map) {
    SimFieldGeometry geometry;
    std::string encoded = JsonString(map, "glbBase64", "");
    if (encoded.empty()) {
      return geometry;
    }
    std::string_view data = encoded;
    if (data.starts_with("data:")) {
      size_t comma = data.find(',');
      if (comma != std::string_view::npos) {
        data.remove_prefix(comma + 1);
      }
    }
    std::vector<uint8_t> bytes;
    if (!DecodeBase64(data, bytes)) {
      geometry.warnings.push_back("glbBase64 is not valid base64");
      return geometry;
    }
    if (bytes.size() > kMaxBytes) {
      geometry.warnings.push_back(
          "field mesh is " + std::to_string(bytes.size() / 1024) +
          " KB, above the " + std::to_string(kMaxBytes / 1024) + " KB limit");
      return geometry;
    }
    geometry.Read(bytes);
    return geometry;
  }

  void Read(std::span<const uint8_t> bytes) {
    try {
      if (bytes.size() < 20 || ReadU32(bytes, 0) != kMagic) {
        warnings.push_back("glbBase64 is not a glTF binary file");
        return;
      }
      JsonValue jsonRoot;
      bool hasJson = false;
      std::span<const uint8_t> bin;
      bool hasBin = false;
      size_t offset = 12;
      while (offset + 8 <= bytes.size()) {
        int32_t signedLength = ReadI32(bytes, offset);
        uint32_t type = ReadU32(bytes, offset + 4);
        size_t start = offset + 8;
        if (signedLength < 0 ||
            static_cast<size_t>(signedLength) > bytes.size() - start) {
          warnings.push_back("glTF chunk has invalid length");
          break;
        }
        size_t length = static_cast<size_t>(signedLength);
        if (type == kChunkJson) {
          std::string_view text{
              reinterpret_cast<const char*>(bytes.data() + start), length};
          jsonRoot = ParseJson(text);
          if (!jsonRoot.is_object()) {
            warnings.push_back("glTF JSON chunk is not an object");
            return;
          }
          hasJson = true;
        } else if (type == kChunkBin) {
          bin = bytes.subspan(start, length);
          hasBin = true;
        }
        offset = start + length;
      }
      if (!hasJson) {
        warnings.push_back("glTF file has no JSON chunk");
        return;
      }
      const JsonObject& json = jsonRoot.get_object();
      if (!List(json, "extensionsRequired").empty()) {
        warnings.push_back("glTF file requires unsupported extensions");
        return;
      }
      const JsonArray& nodes = List(json, "nodes");
      const JsonArray& meshList = List(json, "meshes");
      const JsonArray& accessors = List(json, "accessors");
      const JsonArray& views = List(json, "bufferViews");
      const JsonArray& materials = List(json, "materials");
      const JsonArray& scenes = List(json, "scenes");

      int remaining = 1024;
      if (!scenes.empty()) {
        int sceneIndex = JsonInt(json, "scene", 0);
        if (sceneIndex >= 0 &&
            static_cast<size_t>(sceneIndex) < scenes.size() &&
            scenes[sceneIndex].is_object()) {
          const JsonObject& scene = scenes[sceneIndex].get_object();
          for (double rootIdx : JsonNumbers(scene, "nodes")) {
            Visit(nodes, SafeInt(rootIdx), Identity(), meshList, accessors,
                  views, materials, bin, hasBin, 0, remaining);
          }
          return;
        }
      }

      std::set<int> children;
      for (const JsonValue& nodeVal : nodes) {
        if (!nodeVal.is_object()) {
          continue;
        }
        for (double child : JsonNumbers(nodeVal.get_object(), "children")) {
          children.insert(SafeInt(child));
        }
      }
      for (size_t i = 0; i < nodes.size(); ++i) {
        if (!children.contains(static_cast<int>(i))) {
          Visit(nodes, static_cast<int>(i), Identity(), meshList, accessors,
                views, materials, bin, hasBin, 0, remaining);
        }
      }
    } catch (const std::exception& ex) {
      warnings.push_back(std::string{"glTF file could not be read: "} +
                         ex.what());
      meshes.clear();
    }
  }

  bool Blocks(const wpi::math::Translation3d& from,
              const wpi::math::Translation3d& to) const {
    std::array<double, 3> p{from.X().value(), from.Y().value(),
                            from.Z().value()};
    std::array<double, 3> d{to.X().value() - from.X().value(),
                            to.Y().value() - from.Y().value(),
                            to.Z().value() - from.Z().value()};
    double length = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (length < 2.0 * kEndMarginMeters) {
      return false;
    }
    double tMin = kEndMarginMeters / length;
    double tMax = 1.0 - kEndMarginMeters / length;
    for (const Mesh& mesh : meshes) {
      if (!mesh.occludes || !SegmentTouchesBox(p, d, mesh.min, mesh.max)) {
        continue;
      }
      const auto& v = mesh.vertices;
      const auto& t = mesh.triangles;
      for (size_t i = 0; i + 2 < t.size(); i += 3) {
        double hit = HitTriangle(p, d, v, static_cast<size_t>(3 * t[i]),
                                 static_cast<size_t>(3 * t[i + 1]),
                                 static_cast<size_t>(3 * t[i + 2]));
        if (hit > tMin && hit < tMax) {
          return true;
        }
      }
    }
    return false;
  }

  std::vector<std::string> TagsHiddenByMeshes(
      std::span<const SimTag> tags) const {
    std::vector<std::string> problems;
    if (meshes.empty()) {
      return problems;
    }
    for (const SimTag& tag : tags) {
      double half = tag.sizeMeters > 0.0 ? tag.sizeMeters / 2.0 : 0.08;
      wpi::math::Translation3d normal =
          wpi::math::Translation3d{wpi::units::meter_t{1.0},
                                   wpi::units::meter_t{0.0},
                                   wpi::units::meter_t{0.0}}
              .RotateBy(tag.poseFieldCenter.Rotation());
      wpi::math::Translation3d from =
          tag.poseFieldCenter.Translation() + normal * 1.0;
      for (const wpi::math::Translation3d& corner : TagCorners(tag, half)) {
        if (Blocks(from, corner)) {
          problems.push_back("tag " + std::to_string(tag.id) +
                             " is hidden by the field mesh");
          break;
        }
      }
    }
    return problems;
  }

  static std::array<wpi::math::Translation3d, 4> TagCorners(const SimTag& tag,
                                                            double half) {
    const std::array<std::array<double, 3>, 4> offsets{{{0.0, half, -half},
                                                        {0.0, -half, -half},
                                                        {0.0, -half, half},
                                                        {0.0, half, half}}};
    std::array<wpi::math::Translation3d, 4> out;
    for (size_t i = 0; i < 4; ++i) {
      out[i] =
          tag.poseFieldCenter
              .TransformBy(wpi::math::Transform3d{
                  wpi::math::Translation3d{wpi::units::meter_t{offsets[i][0]},
                                           wpi::units::meter_t{offsets[i][1]},
                                           wpi::units::meter_t{offsets[i][2]}},
                  wpi::math::Rotation3d{}})
              .Translation();
    }
    return out;
  }

 private:
  static constexpr uint32_t kMagic = 0x46546C67u;
  static constexpr uint32_t kChunkJson = 0x4E4F534Au;
  static constexpr uint32_t kChunkBin = 0x004E4942u;

  static bool DecodeBase64(std::string_view input, std::vector<uint8_t>& out) {
    std::string cleaned;
    cleaned.reserve(input.size());
    for (char ch : input) {
      if (!std::isspace(static_cast<unsigned char>(ch))) {
        cleaned.push_back(ch);
      }
    }
    while (cleaned.size() % 4 != 0) {
      cleaned.push_back('=');
    }
    out.clear();
    if (cleaned.empty()) {
      return true;
    }
    size_t consumed = wpi::util::Base64Decode(cleaned, &out);
    return consumed == cleaned.size();
  }

  static uint16_t ReadU16(std::span<const uint8_t> buf, size_t offset) {
    return static_cast<uint16_t>(static_cast<uint16_t>(buf[offset]) |
                                 (static_cast<uint16_t>(buf[offset + 1]) << 8));
  }

  static uint32_t ReadU32(std::span<const uint8_t> buf, size_t offset) {
    return static_cast<uint32_t>(buf[offset]) |
           (static_cast<uint32_t>(buf[offset + 1]) << 8) |
           (static_cast<uint32_t>(buf[offset + 2]) << 16) |
           (static_cast<uint32_t>(buf[offset + 3]) << 24);
  }

  static int32_t ReadI32(std::span<const uint8_t> buf, size_t offset) {
    uint32_t raw = ReadU32(buf, offset);
    int32_t out = 0;
    std::memcpy(&out, &raw, sizeof(out));
    return out;
  }

  static float ReadF32(std::span<const uint8_t> buf, size_t offset) {
    uint32_t raw = ReadU32(buf, offset);
    float out = 0.0f;
    std::memcpy(&out, &raw, sizeof(out));
    return out;
  }

  static const JsonArray& List(const JsonObject& obj, std::string_view key) {
    static const JsonArray kEmpty;
    const JsonValue* v = JsonFind(obj, key);
    return (v != nullptr && v->is_array()) ? v->get_array() : kEmpty;
  }

  static std::array<double, 16> Identity() {
    return {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  }

  static std::array<double, 16> Multiply(const std::array<double, 16>& a,
                                         const std::array<double, 16>& b) {
    std::array<double, 16> out{};
    for (int col = 0; col < 4; ++col) {
      for (int row = 0; row < 4; ++row) {
        double sum = 0.0;
        for (int k = 0; k < 4; ++k) {
          sum += a[k * 4 + row] * b[col * 4 + k];
        }
        out[col * 4 + row] = sum;
      }
    }
    return out;
  }

  static std::array<double, 16> LocalMatrix(const JsonObject& node) {
    std::vector<double> matrix = JsonNumbers(node, "matrix");
    if (matrix.size() == 16) {
      std::array<double, 16> out{};
      std::copy_n(matrix.begin(), 16, out.begin());
      return out;
    }
    std::vector<double> t = JsonNumbers(node, "translation");
    std::vector<double> q = JsonNumbers(node, "rotation");
    std::vector<double> s = JsonNumbers(node, "scale");
    double tx = t.size() == 3 ? t[0] : 0.0;
    double ty = t.size() == 3 ? t[1] : 0.0;
    double tz = t.size() == 3 ? t[2] : 0.0;
    double sx = s.size() == 3 ? s[0] : 1.0;
    double sy = s.size() == 3 ? s[1] : 1.0;
    double sz = s.size() == 3 ? s[2] : 1.0;
    double qx = q.size() == 4 ? q[0] : 0.0;
    double qy = q.size() == 4 ? q[1] : 0.0;
    double qz = q.size() == 4 ? q[2] : 0.0;
    double qw = q.size() == 4 ? q[3] : 1.0;
    double qNorm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (qNorm > 1e-12) {
      qx /= qNorm;
      qy /= qNorm;
      qz /= qNorm;
      qw /= qNorm;
    } else {
      qx = 0.0;
      qy = 0.0;
      qz = 0.0;
      qw = 1.0;
    }
    std::array<double, 16> m{};
    m[0] = (1.0 - 2.0 * (qy * qy + qz * qz)) * sx;
    m[1] = (2.0 * (qx * qy + qz * qw)) * sx;
    m[2] = (2.0 * (qx * qz - qy * qw)) * sx;
    m[4] = (2.0 * (qx * qy - qz * qw)) * sy;
    m[5] = (1.0 - 2.0 * (qx * qx + qz * qz)) * sy;
    m[6] = (2.0 * (qy * qz + qx * qw)) * sy;
    m[8] = (2.0 * (qx * qz + qy * qw)) * sz;
    m[9] = (2.0 * (qy * qz - qx * qw)) * sz;
    m[10] = (1.0 - 2.0 * (qx * qx + qy * qy)) * sz;
    m[12] = tx;
    m[13] = ty;
    m[14] = tz;
    m[15] = 1.0;
    return m;
  }

  void Visit(const JsonArray& nodes, int index,
             const std::array<double, 16>& parent, const JsonArray& meshList,
             const JsonArray& accessors, const JsonArray& views,
             const JsonArray& materials, std::span<const uint8_t> bin,
             bool hasBin, int depth, int& remaining) {
    if (depth > 32 || remaining-- <= 0 || index < 0 ||
        static_cast<size_t>(index) >= nodes.size() ||
        !nodes[index].is_object()) {
      return;
    }
    const JsonObject& node = nodes[index].get_object();
    std::array<double, 16> world = Multiply(parent, LocalMatrix(node));
    int meshIndex = JsonInt(node, "mesh", -1);
    if (meshIndex >= 0 && static_cast<size_t>(meshIndex) < meshList.size() &&
        meshList[meshIndex].is_object()) {
      const JsonObject& mesh = meshList[meshIndex].get_object();
      std::string defaultName =
          JsonString(node, "name", "mesh" + std::to_string(meshIndex));
      std::string name = JsonString(mesh, "name", defaultName);
      for (const JsonValue& primVal : List(mesh, "primitives")) {
        if (primVal.is_object()) {
          AddPrimitive(name, primVal.get_object(), world, accessors, views,
                       materials, bin, hasBin);
        }
      }
    }
    for (double child : JsonNumbers(node, "children")) {
      Visit(nodes, SafeInt(child), world, meshList, accessors, views, materials,
            bin, hasBin, depth + 1, remaining);
    }
  }

  void AddPrimitive(const std::string& name, const JsonObject& primitive,
                    const std::array<double, 16>& world,
                    const JsonArray& accessors, const JsonArray& views,
                    const JsonArray& materials, std::span<const uint8_t> bin,
                    bool hasBin) {
    if (JsonNumber(primitive, "mode", 4.0) != 4.0) {
      return;
    }
    const JsonValue* attrVal = JsonFind(primitive, "attributes");
    if (attrVal == nullptr || !attrVal->is_object()) {
      return;
    }
    int positionIndex = JsonInt(attrVal->get_object(), "POSITION", -1);
    if (positionIndex < 0 || !hasBin) {
      return;
    }
    std::vector<float> positions = Floats(accessors, views, bin, positionIndex);
    size_t vertexCount = positions.size() / 3;
    if (vertexCount == 0) {
      return;
    }
    std::vector<double> vertices(positions.size());
    std::array<double, 3> minBounds{std::numeric_limits<double>::max(),
                                    std::numeric_limits<double>::max(),
                                    std::numeric_limits<double>::max()};
    std::array<double, 3> maxBounds{-std::numeric_limits<double>::max(),
                                    -std::numeric_limits<double>::max(),
                                    -std::numeric_limits<double>::max()};
    for (size_t v = 0; v < vertexCount; ++v) {
      double gx = positions[3 * v];
      double gy = positions[3 * v + 1];
      double gz = positions[3 * v + 2];
      double wx = world[0] * gx + world[4] * gy + world[8] * gz + world[12];
      double wy = world[1] * gx + world[5] * gy + world[9] * gz + world[13];
      double wz = world[2] * gx + world[6] * gy + world[10] * gz + world[14];
      std::array<double, 3> field{wx, -wz, wy};
      for (size_t axis = 0; axis < 3; ++axis) {
        vertices[3 * v + axis] = field[axis];
        minBounds[axis] = std::min(minBounds[axis], field[axis]);
        maxBounds[axis] = std::max(maxBounds[axis], field[axis]);
      }
    }

    std::vector<int> triangles;
    int indicesIndex = JsonInt(primitive, "indices", -1);
    if (indicesIndex >= 0) {
      triangles = Ints(accessors, views, bin, indicesIndex);
    } else {
      triangles.resize(vertexCount);
      for (size_t i = 0; i < vertexCount; ++i) {
        triangles[i] = static_cast<int>(i);
      }
    }
    triangles.resize(triangles.size() - (triangles.size() % 3));
    for (int idx : triangles) {
      if (idx < 0 || static_cast<size_t>(idx) >= vertexCount) {
        warnings.push_back("mesh " + name + " has out-of-range vertex index " +
                           std::to_string(idx));
        return;
      }
    }

    bool occludes = true;
    int materialIndex = JsonInt(primitive, "material", -1);
    if (materialIndex >= 0 &&
        static_cast<size_t>(materialIndex) < materials.size() &&
        materials[materialIndex].is_object()) {
      const JsonObject& material = materials[materialIndex].get_object();
      std::string alphaMode = JsonString(material, "alphaMode", "OPAQUE");
      double alpha = 1.0;
      const JsonValue* pbrVal = JsonFind(material, "pbrMetallicRoughness");
      if (pbrVal != nullptr && pbrVal->is_object()) {
        std::vector<double> color =
            JsonNumbers(pbrVal->get_object(), "baseColorFactor");
        if (color.size() >= 4) {
          alpha = color[3];
        }
      }
      occludes = (alphaMode != "BLEND") && alpha >= 0.99;
    }

    if (!triangles.empty()) {
      meshes.push_back(Mesh{name, occludes, std::move(vertices),
                            std::move(triangles), minBounds, maxBounds});
    }
  }

  static bool JsonSize(const JsonObject& obj, std::string_view key, size_t max,
                       size_t& out) {
    double v = JsonNumber(obj, key, 0);
    if (!std::isfinite(v) || v < 0.0 || v > static_cast<double>(max)) {
      return false;
    }
    out = static_cast<size_t>(v);
    return true;
  }

  std::vector<float> Floats(const JsonArray& accessors, const JsonArray& views,
                            std::span<const uint8_t> bin, int index) {
    if (index < 0 || static_cast<size_t>(index) >= accessors.size() ||
        !accessors[index].is_object()) {
      return {};
    }
    const JsonObject& accessor = accessors[index].get_object();
    if (JsonFind(accessor, "sparse") != nullptr) {
      warnings.push_back("glTF sparse position accessors are not supported");
      return {};
    }
    int viewIndex = JsonInt(accessor, "bufferView", -1);
    if (viewIndex < 0 || static_cast<size_t>(viewIndex) >= views.size() ||
        !views[viewIndex].is_object()) {
      return {};
    }
    if (JsonInt(accessor, "componentType", 5126) != 5126 ||
        JsonString(accessor, "type", "VEC3") != "VEC3") {
      warnings.push_back("glTF position accessor must be FLOAT VEC3");
      return {};
    }
    const JsonObject& view = views[viewIndex].get_object();
    constexpr size_t kComponents = 3;
    constexpr size_t kElemBytes = 4 * kComponents;
    size_t count = 0;
    size_t viewOff = 0;
    size_t accOff = 0;
    size_t rawStride = 0;
    if (!JsonSize(accessor, "count", bin.size(), count) ||
        !JsonSize(view, "byteOffset", bin.size(), viewOff) ||
        !JsonSize(accessor, "byteOffset", bin.size(), accOff) ||
        !JsonSize(view, "byteStride", bin.size(), rawStride)) {
      warnings.push_back("glTF position accessor exceeds buffer bounds");
      return {};
    }
    if (count == 0) {
      return {};
    }
    size_t stride = rawStride > 0 ? rawStride : kElemBytes;
    if (bin.size() < kElemBytes || stride < kElemBytes ||
        viewOff > bin.size() - accOff ||
        viewOff + accOff > bin.size() - kElemBytes ||
        count - 1 > (bin.size() - viewOff - accOff - kElemBytes) / stride) {
      warnings.push_back("glTF position accessor exceeds buffer bounds");
      return {};
    }
    size_t start = viewOff + accOff;
    std::vector<float> out(count * kComponents);
    for (size_t i = 0; i < count; ++i) {
      for (size_t c = 0; c < kComponents; ++c) {
        out[i * kComponents + c] = ReadF32(bin, start + i * stride + 4 * c);
      }
    }
    return out;
  }

  std::vector<int> Ints(const JsonArray& accessors, const JsonArray& views,
                        std::span<const uint8_t> bin, int index) {
    if (index < 0 || static_cast<size_t>(index) >= accessors.size() ||
        !accessors[index].is_object()) {
      return {};
    }
    const JsonObject& accessor = accessors[index].get_object();
    if (JsonFind(accessor, "sparse") != nullptr) {
      warnings.push_back("glTF sparse index accessors are not supported");
      return {};
    }
    int viewIndex = JsonInt(accessor, "bufferView", -1);
    if (viewIndex < 0 || static_cast<size_t>(viewIndex) >= views.size() ||
        !views[viewIndex].is_object()) {
      return {};
    }
    const JsonObject& view = views[viewIndex].get_object();
    int componentType = JsonInt(accessor, "componentType", 5123);
    size_t elemSize =
        componentType == 5121 ? 1 : (componentType == 5125 ? 4 : 2);
    size_t count = 0;
    size_t viewOff = 0;
    size_t accOff = 0;
    if (!JsonSize(accessor, "count", bin.size(), count) ||
        !JsonSize(view, "byteOffset", bin.size(), viewOff) ||
        !JsonSize(accessor, "byteOffset", bin.size(), accOff)) {
      warnings.push_back("glTF index accessor exceeds buffer bounds");
      return {};
    }
    if (count == 0) {
      return {};
    }
    if (viewOff > bin.size() - accOff ||
        count > (bin.size() - viewOff - accOff) / elemSize) {
      warnings.push_back("glTF index accessor exceeds buffer bounds");
      return {};
    }
    size_t start = viewOff + accOff;
    std::vector<int> out(count);
    for (size_t i = 0; i < count; ++i) {
      size_t off = start + i * elemSize;
      out[i] =
          componentType == 5121
              ? static_cast<int>(bin[off])
              : (componentType == 5125 ? static_cast<int>(ReadI32(bin, off))
                                       : static_cast<int>(ReadU16(bin, off)));
    }
    return out;
  }

  static bool SegmentTouchesBox(const std::array<double, 3>& p,
                                const std::array<double, 3>& d,
                                const std::array<double, 3>& minBounds,
                                const std::array<double, 3>& maxBounds) {
    double tEnter = 0.0;
    double tExit = 1.0;
    for (size_t axis = 0; axis < 3; ++axis) {
      if (std::abs(d[axis]) < 1e-12) {
        if (p[axis] < minBounds[axis] || p[axis] > maxBounds[axis]) {
          return false;
        }
        continue;
      }
      double t1 = (minBounds[axis] - p[axis]) / d[axis];
      double t2 = (maxBounds[axis] - p[axis]) / d[axis];
      tEnter = std::max(tEnter, std::min(t1, t2));
      tExit = std::min(tExit, std::max(t1, t2));
      if (tEnter > tExit) {
        return false;
      }
    }
    return true;
  }

  static double HitTriangle(const std::array<double, 3>& p,
                            const std::array<double, 3>& d,
                            const std::vector<double>& v, size_t a, size_t b,
                            size_t c) {
    double e1x = v[b] - v[a];
    double e1y = v[b + 1] - v[a + 1];
    double e1z = v[b + 2] - v[a + 2];
    double e2x = v[c] - v[a];
    double e2y = v[c + 1] - v[a + 1];
    double e2z = v[c + 2] - v[a + 2];
    double hx = d[1] * e2z - d[2] * e2y;
    double hy = d[2] * e2x - d[0] * e2z;
    double hz = d[0] * e2y - d[1] * e2x;
    double det = e1x * hx + e1y * hy + e1z * hz;
    if (std::abs(det) < 1e-12) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    double inv = 1.0 / det;
    double sx = p[0] - v[a];
    double sy = p[1] - v[a + 1];
    double sz = p[2] - v[a + 2];
    double u = inv * (sx * hx + sy * hy + sz * hz);
    if (u < 0.0 || u > 1.0) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    double qx = sy * e1z - sz * e1y;
    double qy = sz * e1x - sx * e1z;
    double qz = sx * e1y - sy * e1x;
    double w = inv * (d[0] * qx + d[1] * qy + d[2] * qz);
    if (w < 0.0 || u + w > 1.0) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return inv * (e2x * qx + e2y * qy + e2z * qz);
  }
};

}  // namespace limelight::sim::detail
