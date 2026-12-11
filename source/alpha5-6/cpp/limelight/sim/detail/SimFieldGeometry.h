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
    int rgb = 0x9A9A9A;
    bool occludes = true;
    std::vector<double> vertices;
    std::vector<int> triangles;
    std::array<double, 3> min{};
    std::array<double, 3> max{};

    size_t TriangleCount() const { return triangles.size() / 3; }
  };

  std::vector<Mesh> meshes;
  std::vector<std::string> warnings;

  static SimFieldGeometry Parse(const JsonValue::Object& map) {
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
          if (!jsonRoot.IsObject()) {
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
      const JsonValue::Object& json = jsonRoot.AsObject();
      if (!List(json, "extensionsRequired").empty()) {
        warnings.push_back("glTF file requires unsupported extensions");
        return;
      }
      const JsonValue::Array& nodes = List(json, "nodes");
      const JsonValue::Array& meshList = List(json, "meshes");
      const JsonValue::Array& accessors = List(json, "accessors");
      const JsonValue::Array& views = List(json, "bufferViews");
      const JsonValue::Array& materials = List(json, "materials");
      const JsonValue::Array& scenes = List(json, "scenes");

      if (!scenes.empty()) {
        int sceneIndex = static_cast<int>(JsonNumber(json, "scene", 0));
        if (sceneIndex >= 0 &&
            static_cast<size_t>(sceneIndex) < scenes.size() &&
            scenes[sceneIndex].IsObject()) {
          const JsonValue::Object& scene = scenes[sceneIndex].AsObject();
          for (double rootIdx : JsonNumbers(scene, "nodes")) {
            Visit(nodes, static_cast<int>(rootIdx), Identity(), meshList,
                  accessors, views, materials, bin, hasBin, 0);
          }
          return;
        }
      }

      std::set<int> children;
      for (const JsonValue& nodeVal : nodes) {
        if (!nodeVal.IsObject()) {
          continue;
        }
        for (double child : JsonNumbers(nodeVal.AsObject(), "children")) {
          children.insert(static_cast<int>(child));
        }
      }
      for (size_t i = 0; i < nodes.size(); ++i) {
        if (!children.contains(static_cast<int>(i))) {
          Visit(nodes, static_cast<int>(i), Identity(), meshList, accessors,
                views, materials, bin, hasBin, 0);
        }
      }
    } catch (const std::exception& ex) {
      warnings.push_back(std::string{"glTF file could not be read: "} +
                         ex.what());
      meshes.clear();
    }
  }

  double GroundHeight(double x, double y, double fromZ) const {
    std::array<double, 3> p{x, y, fromZ};
    std::array<double, 3> d{0.0, 0.0, -(fromZ + 0.5)};
    double best = 0.0;
    for (const Mesh& mesh : meshes) {
      if (!SegmentTouchesBox(p, d, mesh.min, mesh.max)) {
        continue;
      }
      const auto& v = mesh.vertices;
      const auto& t = mesh.triangles;
      for (size_t i = 0; i + 2 < t.size(); i += 3) {
        double hit = HitTriangle(p, d, v, static_cast<size_t>(3 * t[i]),
                                 static_cast<size_t>(3 * t[i + 1]),
                                 static_cast<size_t>(3 * t[i + 2]));
        if (hit >= 0.0 && hit <= 1.0) {
          best = std::max(best, p[2] + hit * d[2]);
        }
      }
    }
    return best;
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

  static int Base64Value(unsigned char c) {
    if (c >= 'A' && c <= 'Z') {
      return c - 'A';
    }
    if (c >= 'a' && c <= 'z') {
      return c - 'a' + 26;
    }
    if (c >= '0' && c <= '9') {
      return c - '0' + 52;
    }
    if (c == '+') {
      return 62;
    }
    if (c == '/') {
      return 63;
    }
    return -1;
  }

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
    out.reserve((cleaned.size() / 4) * 3);
    for (size_t i = 0; i < cleaned.size(); i += 4) {
      int a = Base64Value(static_cast<unsigned char>(cleaned[i]));
      int b = Base64Value(static_cast<unsigned char>(cleaned[i + 1]));
      bool padC = cleaned[i + 2] == '=';
      bool padD = cleaned[i + 3] == '=';
      int c =
          padC ? 0 : Base64Value(static_cast<unsigned char>(cleaned[i + 2]));
      int d =
          padD ? 0 : Base64Value(static_cast<unsigned char>(cleaned[i + 3]));
      if (a < 0 || b < 0 || c < 0 || d < 0 || (padC && !padD)) {
        return false;
      }
      if ((padC || padD) && i + 4 < cleaned.size()) {
        return false;
      }
      uint32_t triple =
          (static_cast<uint32_t>(a) << 18) | (static_cast<uint32_t>(b) << 12) |
          (static_cast<uint32_t>(c) << 6) | static_cast<uint32_t>(d);
      out.push_back(static_cast<uint8_t>((triple >> 16) & 0xFFu));
      if (!padC) {
        out.push_back(static_cast<uint8_t>((triple >> 8) & 0xFFu));
      }
      if (!padD) {
        out.push_back(static_cast<uint8_t>(triple & 0xFFu));
      }
    }
    return true;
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

  static const JsonValue::Array& List(const JsonValue::Object& obj,
                                      std::string_view key) {
    static const JsonValue::Array kEmpty;
    const JsonValue* v = JsonFind(obj, key);
    return (v != nullptr && v->IsArray()) ? v->AsArray() : kEmpty;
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

  static std::array<double, 16> LocalMatrix(const JsonValue::Object& node) {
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

  static int Channel(double linear) {
    double clamped = std::clamp(linear, 0.0, 1.0);
    return static_cast<int>(std::llround(std::pow(clamped, 1.0 / 2.2) * 255.0));
  }

  void Visit(const JsonValue::Array& nodes, int index,
             const std::array<double, 16>& parent,
             const JsonValue::Array& meshList,
             const JsonValue::Array& accessors, const JsonValue::Array& views,
             const JsonValue::Array& materials, std::span<const uint8_t> bin,
             bool hasBin, int depth) {
    if (depth > 32 || index < 0 || static_cast<size_t>(index) >= nodes.size() ||
        !nodes[index].IsObject()) {
      return;
    }
    const JsonValue::Object& node = nodes[index].AsObject();
    std::array<double, 16> world = Multiply(parent, LocalMatrix(node));
    int meshIndex = static_cast<int>(JsonNumber(node, "mesh", -1));
    if (meshIndex >= 0 && static_cast<size_t>(meshIndex) < meshList.size() &&
        meshList[meshIndex].IsObject()) {
      const JsonValue::Object& mesh = meshList[meshIndex].AsObject();
      std::string defaultName =
          JsonString(node, "name", "mesh" + std::to_string(meshIndex));
      std::string name = JsonString(mesh, "name", defaultName);
      for (const JsonValue& primVal : List(mesh, "primitives")) {
        if (primVal.IsObject()) {
          AddPrimitive(name, primVal.AsObject(), world, accessors, views,
                       materials, bin, hasBin);
        }
      }
    }
    for (double child : JsonNumbers(node, "children")) {
      Visit(nodes, static_cast<int>(child), world, meshList, accessors, views,
            materials, bin, hasBin, depth + 1);
    }
  }

  void AddPrimitive(const std::string& name, const JsonValue::Object& primitive,
                    const std::array<double, 16>& world,
                    const JsonValue::Array& accessors,
                    const JsonValue::Array& views,
                    const JsonValue::Array& materials,
                    std::span<const uint8_t> bin, bool hasBin) {
    if (JsonNumber(primitive, "mode", 4.0) != 4.0) {
      return;
    }
    const JsonValue* attrVal = JsonFind(primitive, "attributes");
    if (attrVal == nullptr || !attrVal->IsObject()) {
      return;
    }
    int positionIndex =
        static_cast<int>(JsonNumber(attrVal->AsObject(), "POSITION", -1));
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
    int indicesIndex = static_cast<int>(JsonNumber(primitive, "indices", -1));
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

    int rgb = 0x9A9A9A;
    bool occludes = true;
    int materialIndex = static_cast<int>(JsonNumber(primitive, "material", -1));
    if (materialIndex >= 0 &&
        static_cast<size_t>(materialIndex) < materials.size() &&
        materials[materialIndex].IsObject()) {
      const JsonValue::Object& material = materials[materialIndex].AsObject();
      std::string alphaMode = JsonString(material, "alphaMode", "OPAQUE");
      double alpha = 1.0;
      const JsonValue* pbrVal = JsonFind(material, "pbrMetallicRoughness");
      if (pbrVal != nullptr && pbrVal->IsObject()) {
        std::vector<double> color =
            JsonNumbers(pbrVal->AsObject(), "baseColorFactor");
        if (color.size() >= 3) {
          rgb = (Channel(color[0]) << 16) | (Channel(color[1]) << 8) |
                Channel(color[2]);
        }
        if (color.size() >= 4) {
          alpha = color[3];
        }
      }
      occludes = (alphaMode != "BLEND") && alpha >= 0.99;
    }

    if (!triangles.empty()) {
      meshes.push_back(Mesh{name, rgb, occludes, std::move(vertices),
                            std::move(triangles), minBounds, maxBounds});
    }
  }

  std::vector<float> Floats(const JsonValue::Array& accessors,
                            const JsonValue::Array& views,
                            std::span<const uint8_t> bin, int index) {
    if (index < 0 || static_cast<size_t>(index) >= accessors.size() ||
        !accessors[index].IsObject()) {
      return {};
    }
    const JsonValue::Object& accessor = accessors[index].AsObject();
    if (JsonFind(accessor, "sparse") != nullptr) {
      warnings.push_back("glTF sparse position accessors are not supported");
      return {};
    }
    int viewIndex = static_cast<int>(JsonNumber(accessor, "bufferView", -1));
    if (viewIndex < 0 || static_cast<size_t>(viewIndex) >= views.size() ||
        !views[viewIndex].IsObject()) {
      return {};
    }
    int componentType =
        static_cast<int>(JsonNumber(accessor, "componentType", 5126));
    if (componentType != 5126 ||
        JsonString(accessor, "type", "VEC3") != "VEC3") {
      warnings.push_back("glTF position accessor must be FLOAT VEC3");
      return {};
    }
    const JsonValue::Object& view = views[viewIndex].AsObject();
    int count = static_cast<int>(JsonNumber(accessor, "count", 0));
    if (count <= 0) {
      return {};
    }
    constexpr int kComponents = 3;
    int64_t start = static_cast<int64_t>(JsonNumber(view, "byteOffset", 0)) +
                    static_cast<int64_t>(JsonNumber(accessor, "byteOffset", 0));
    int64_t rawStride = static_cast<int64_t>(JsonNumber(view, "byteStride", 0));
    int64_t stride = rawStride > 0 ? rawStride : 4 * kComponents;
    if (start < 0 || stride < 4 * kComponents ||
        start + static_cast<int64_t>(count - 1) * stride + 4 * kComponents >
            static_cast<int64_t>(bin.size())) {
      warnings.push_back("glTF position accessor exceeds buffer bounds");
      return {};
    }
    std::vector<float> out(static_cast<size_t>(count) * kComponents);
    for (int i = 0; i < count; ++i) {
      for (int c = 0; c < kComponents; ++c) {
        size_t off = static_cast<size_t>(start + i * stride + 4 * c);
        out[static_cast<size_t>(i * kComponents + c)] = ReadF32(bin, off);
      }
    }
    return out;
  }

  std::vector<int> Ints(const JsonValue::Array& accessors,
                        const JsonValue::Array& views,
                        std::span<const uint8_t> bin, int index) {
    if (index < 0 || static_cast<size_t>(index) >= accessors.size() ||
        !accessors[index].IsObject()) {
      return {};
    }
    const JsonValue::Object& accessor = accessors[index].AsObject();
    if (JsonFind(accessor, "sparse") != nullptr) {
      warnings.push_back("glTF sparse index accessors are not supported");
      return {};
    }
    int viewIndex = static_cast<int>(JsonNumber(accessor, "bufferView", -1));
    if (viewIndex < 0 || static_cast<size_t>(viewIndex) >= views.size() ||
        !views[viewIndex].IsObject()) {
      return {};
    }
    const JsonValue::Object& view = views[viewIndex].AsObject();
    int count = static_cast<int>(JsonNumber(accessor, "count", 0));
    if (count <= 0) {
      return {};
    }
    int componentType =
        static_cast<int>(JsonNumber(accessor, "componentType", 5123));
    int64_t elemSize = 2;
    if (componentType == 5121) {
      elemSize = 1;
    } else if (componentType == 5125) {
      elemSize = 4;
    }
    int64_t start = static_cast<int64_t>(JsonNumber(view, "byteOffset", 0)) +
                    static_cast<int64_t>(JsonNumber(accessor, "byteOffset", 0));
    if (start < 0 || start + static_cast<int64_t>(count) * elemSize >
                         static_cast<int64_t>(bin.size())) {
      warnings.push_back("glTF index accessor exceeds buffer bounds");
      return {};
    }
    std::vector<int> out(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
      size_t off = static_cast<size_t>(start + i * elemSize);
      if (componentType == 5121) {
        out[i] = static_cast<int>(bin[off]);
      } else if (componentType == 5125) {
        out[i] = static_cast<int>(ReadI32(bin, off));
      } else {
        out[i] = static_cast<int>(ReadU16(bin, off));
      }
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
