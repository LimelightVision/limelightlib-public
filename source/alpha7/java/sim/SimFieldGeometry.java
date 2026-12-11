// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

package com.limelightvision.sim;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Base64;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Field structures as a triangle mesh, read from the optional {@code glbBase64} of a field map: a
 * glTF binary file, base64 encoded like {@code pngBase64}. One mesh serves two jobs. Rays from the
 * camera to the tag corners hide tags behind opaque structures (translucent materials do not
 * occlude vision). Rays down from the wheels give the robot its tilt. The material colors are read
 * with the triangles. The simulation does not use them at present.
 *
 * <p>The reader takes the subset a low poly field needs: nodes with a matrix or a translation,
 * rotation, and scale, triangle primitives with a {@code POSITION} accessor and optional indices,
 * and a flat base color per material. Textures, animations, skins, Draco, and external buffers are
 * ignored. glTF is Y up. The field frame is Z up with the origin at field center and +X toward red,
 * so the reader turns each vertex from (x, y, z) into (x, -z, y). Blender's default glTF export
 * with "+Y up" produces exactly that.
 *
 * <p>A tag is hidden when the line from the camera to any of its corners crosses a triangle. Each
 * mesh has a bounding box, so most rays never reach the triangles.
 */
final class SimFieldGeometry {
  /** How far off the segment ends the test starts, so a camera or tag on a surface is not hit. */
  private static final double END_MARGIN_METERS = 0.005;

  /**
   * Decoded files above this size are refused. The library caps a shared map at 256 KB with the
   * floor drawing and the base64 overhead included, and this leaves room for both.
   */
  static final int MAX_BYTES = 128 * 1024;

  private static final int MAGIC = 0x46546C67;
  private static final int CHUNK_JSON = 0x4E4F534A;
  private static final int CHUNK_BIN = 0x004E4942;

  /**
   * One mesh: triangles in field coordinates, a flat color, whether it blocks vision rays, and
   * bounds. The simulation does not use the color at present.
   */
  record Mesh(
      String name,
      int rgb,
      boolean occludes,
      double[] vertices,
      int[] triangles,
      double[] min,
      double[] max) {
    int triangleCount() {
      return triangles.length / 3;
    }
  }

  final List<Mesh> meshes = new ArrayList<>();

  /** Problems found while reading, one line each, for the caller to report. Empty when clean. */
  final List<String> warnings = new ArrayList<>();

  /** Reads the optional glbBase64 of a parsed field map. A map without one has no structures. */
  static SimFieldGeometry parse(Map<String, Object> map) {
    SimFieldGeometry geometry = new SimFieldGeometry();
    String encoded = Json.string(map, "glbBase64", "");
    if (encoded.isEmpty()) {
      return geometry;
    }
    byte[] bytes;
    try {
      String data = encoded;
      int comma = data.indexOf(',');
      if (data.startsWith("data:") && comma >= 0) {
        data = data.substring(comma + 1);
      }
      data = data.replaceAll("\\s+", "");
      data = data + "=".repeat((4 - data.length() % 4) % 4);
      bytes = Base64.getDecoder().decode(data);
    } catch (IllegalArgumentException ex) {
      geometry.warnings.add("glbBase64 is not valid base64");
      return geometry;
    }
    if (bytes.length > MAX_BYTES) {
      geometry.warnings.add(
          "field mesh is "
              + bytes.length / 1024
              + " KB, above the "
              + MAX_BYTES / 1024
              + " KB limit");
      return geometry;
    }
    geometry.read(bytes);
    return geometry;
  }

  /** Reads a glTF binary file. Anything unexpected becomes a warning and an empty mesh list. */
  @SuppressWarnings({"unchecked", "PMD.AvoidCatchingGenericException"}) // bad bytes throw anything
  void read(byte[] bytes) {
    try {
      ByteBuffer buffer = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
      if (bytes.length < 20 || buffer.getInt(0) != MAGIC) {
        warnings.add("glbBase64 is not a glTF binary file");
        return;
      }
      Map<String, Object> json = null;
      ByteBuffer bin = null;
      int offset = 12;
      while (offset + 8 <= bytes.length) {
        int length = buffer.getInt(offset);
        int type = buffer.getInt(offset + 4);
        int start = offset + 8;
        if (length < 0 || length > bytes.length - start) {
          warnings.add("glTF chunk has invalid length");
          break;
        }
        if (type == CHUNK_JSON) {
          json =
              (Map<String, Object>)
                  Json.parse(new String(bytes, start, length, StandardCharsets.UTF_8));
        } else if (type == CHUNK_BIN) {
          bin = ByteBuffer.wrap(bytes, start, length).slice().order(ByteOrder.LITTLE_ENDIAN);
        }
        offset = start + length;
      }
      if (json == null) {
        warnings.add("glTF file has no JSON chunk");
        return;
      }
      if (!list(json, "extensionsRequired").isEmpty()) {
        warnings.add("glTF file requires unsupported extensions");
        return;
      }
      List<Object> nodes = list(json, "nodes");
      List<Object> meshList = list(json, "meshes");
      List<Object> accessors = list(json, "accessors");
      List<Object> views = list(json, "bufferViews");
      List<Object> materials = list(json, "materials");
      List<Object> scenes = list(json, "scenes");

      if (!scenes.isEmpty()) {
        int sceneIndex = (int) Json.number(json, "scene", 0);
        if (sceneIndex >= 0 && sceneIndex < scenes.size()) {
          Map<String, Object> scene = (Map<String, Object>) scenes.get(sceneIndex);
          for (double root : Json.numbers(scene, "nodes")) {
            visit(nodes, (int) root, identity(), meshList, accessors, views, materials, bin, 0);
          }
          return;
        }
      }

      // Roots are nodes nobody lists as a child.
      Set<Integer> children = new HashSet<>();
      for (Object node : nodes) {
        for (double child : Json.numbers((Map<String, Object>) node, "children")) {
          children.add((int) child);
        }
      }
      for (int i = 0; i < nodes.size(); i++) {
        if (!children.contains(i)) {
          visit(nodes, i, identity(), meshList, accessors, views, materials, bin, 0);
        }
      }
    } catch (RuntimeException ex) {
      warnings.add("glTF file could not be read: " + ex.getMessage());
      meshes.clear();
    }
  }

  @SuppressWarnings("unchecked")
  private void visit(
      List<Object> nodes,
      int index,
      double[] parent,
      List<Object> meshList,
      List<Object> accessors,
      List<Object> views,
      List<Object> materials,
      ByteBuffer bin,
      int depth) {
    if (depth > 32 || index < 0 || index >= nodes.size()) {
      return;
    }
    Map<String, Object> node = (Map<String, Object>) nodes.get(index);
    double[] world = multiply(parent, localMatrix(node));
    double meshIndex = Json.number(node, "mesh", -1);
    if (meshIndex >= 0 && meshIndex < meshList.size()) {
      Map<String, Object> mesh = (Map<String, Object>) meshList.get((int) meshIndex);
      String name = Json.string(mesh, "name", Json.string(node, "name", "mesh" + (int) meshIndex));
      for (Object primitive : list(mesh, "primitives")) {
        addPrimitive(
            name, (Map<String, Object>) primitive, world, accessors, views, materials, bin);
      }
    }
    for (double child : Json.numbers(node, "children")) {
      visit(nodes, (int) child, world, meshList, accessors, views, materials, bin, depth + 1);
    }
  }

  @SuppressWarnings("unchecked")
  private void addPrimitive(
      String name,
      Map<String, Object> primitive,
      double[] world,
      List<Object> accessors,
      List<Object> views,
      List<Object> materials,
      ByteBuffer bin) {
    if (Json.number(primitive, "mode", 4) != 4) {
      return; // Only triangle lists
    }
    Object attributes = primitive.get("attributes");
    if (!(attributes instanceof Map<?, ?> attributeMap)) {
      return;
    }
    double positionIndex = Json.number((Map<String, Object>) attributeMap, "POSITION", -1);
    if (positionIndex < 0 || bin == null) {
      return;
    }
    float[] positions = floats(accessors, views, bin, (int) positionIndex);
    int vertexCount = positions.length / 3;
    if (vertexCount == 0) {
      return;
    }
    double[] vertices = new double[positions.length];
    double[] min = {Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE};
    double[] max = {-Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
    for (int v = 0; v < vertexCount; v++) {
      double gx = positions[3 * v];
      double gy = positions[3 * v + 1];
      double gz = positions[3 * v + 2];
      // Node transform in glTF space, then glTF Y up to field Z up.
      double wx = world[0] * gx + world[4] * gy + world[8] * gz + world[12];
      double wy = world[1] * gx + world[5] * gy + world[9] * gz + world[13];
      double wz = world[2] * gx + world[6] * gy + world[10] * gz + world[14];
      double[] field = {wx, -wz, wy};
      for (int axis = 0; axis < 3; axis++) {
        vertices[3 * v + axis] = field[axis];
        min[axis] = Math.min(min[axis], field[axis]);
        max[axis] = Math.max(max[axis], field[axis]);
      }
    }
    int[] triangles;
    double indicesIndex = Json.number(primitive, "indices", -1);
    if (indicesIndex >= 0) {
      triangles = ints(accessors, views, bin, (int) indicesIndex);
    } else {
      triangles = new int[vertexCount];
      for (int i = 0; i < vertexCount; i++) {
        triangles[i] = i;
      }
    }
    triangles = java.util.Arrays.copyOf(triangles, triangles.length - triangles.length % 3);
    for (int idx : triangles) {
      if (idx < 0 || idx >= vertexCount) {
        warnings.add("mesh " + name + " has out-of-range vertex index " + idx);
        return;
      }
    }
    int rgb = 0x9A9A9A;
    boolean occludes = true;
    double materialIndex = Json.number(primitive, "material", -1);
    if (materialIndex >= 0 && materialIndex < materials.size()) {
      Map<String, Object> material = (Map<String, Object>) materials.get((int) materialIndex);
      String alphaMode = Json.string(material, "alphaMode", "OPAQUE");
      double alpha = 1.0;
      Object pbr = material.get("pbrMetallicRoughness");
      if (pbr instanceof Map<?, ?> pbrMap) {
        double[] color = Json.numbers((Map<String, Object>) pbrMap, "baseColorFactor");
        if (color.length >= 3) {
          rgb = (channel(color[0]) << 16) | (channel(color[1]) << 8) | channel(color[2]);
        }
        if (color.length >= 4) {
          alpha = color[3];
        }
      }
      occludes = !"BLEND".equals(alphaMode) && alpha >= 0.99;
    }
    if (triangles.length > 0) {
      meshes.add(new Mesh(name, rgb, occludes, vertices, triangles, min, max));
    }
  }

  /** sRGB-ish: glTF base colors are linear, and a gamma lift keeps them from going dark. */
  private static int channel(double linear) {
    return (int) Math.round(Math.pow(Math.max(0, Math.min(1, linear)), 1 / 2.2) * 255);
  }

  // ---- ray tests ------------------------------------------------------------------------------

  /**
   * Height of the highest surface under a point, looking down from the given height. The floor is 0
   * when nothing is hit, so a robot off the mesh still stands on the carpet. Casting from just
   * above the wheel keeps overhead structure, like a trench beam, out of the answer.
   */
  double groundHeight(double x, double y, double fromZ) {
    double[] p = {x, y, fromZ};
    double[] d = {0, 0, -(fromZ + 0.5)};
    double best = 0;
    for (Mesh mesh : meshes) {
      if (!segmentTouchesBox(p, d, mesh.min(), mesh.max())) {
        continue;
      }
      double[] v = mesh.vertices();
      int[] t = mesh.triangles();
      for (int i = 0; i + 2 < t.length; i += 3) {
        double hit = hitTriangle(p, d, v, 3 * t[i], 3 * t[i + 1], 3 * t[i + 2]);
        if (hit >= 0 && hit <= 1) {
          best = Math.max(best, p[2] + hit * d[2]);
        }
      }
    }
    return best;
  }

  /** True when the open segment from one point to the other crosses any opaque triangle. */
  boolean blocks(Translation3d from, Translation3d to) {
    double[] p = {from.getX(), from.getY(), from.getZ()};
    double[] d = {to.getX() - from.getX(), to.getY() - from.getY(), to.getZ() - from.getZ()};
    double length = Math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (length < 2 * END_MARGIN_METERS) {
      return false;
    }
    double tMin = END_MARGIN_METERS / length;
    double tMax = 1 - END_MARGIN_METERS / length;
    for (Mesh mesh : meshes) {
      if (!mesh.occludes() || !segmentTouchesBox(p, d, mesh.min(), mesh.max())) {
        continue;
      }
      double[] v = mesh.vertices();
      int[] t = mesh.triangles();
      for (int i = 0; i + 2 < t.length; i += 3) {
        double hit = hitTriangle(p, d, v, 3 * t[i], 3 * t[i + 1], 3 * t[i + 2]);
        if (hit > tMin && hit < tMax) {
          return true;
        }
      }
    }
    return false;
  }

  /**
   * Tags the mesh would hide from a camera standing a meter in front of them. Such a tag is buried
   * in a structure, so the modeler needs to know. This uses the same ray test as detection, so a
   * tag on a tower is fine as long as its face is clear.
   */
  List<String> tagsHiddenByMeshes(SimFieldMap map) {
    List<String> problems = new ArrayList<>();
    if (meshes.isEmpty()) {
      return problems;
    }
    for (SimFieldMap.Tag tag : map.tags) {
      double half = tag.sizeMeters() > 0 ? tag.sizeMeters() / 2 : 0.08;
      Translation3d normal =
          new Translation3d(1, 0, 0).rotateBy(tag.poseFieldCenter().getRotation());
      Translation3d from = tag.poseFieldCenter().getTranslation().plus(normal.times(1.0));
      for (Translation3d corner : tagCorners(tag, half)) {
        if (blocks(from, corner)) {
          problems.add("tag " + tag.id() + " is hidden by the field mesh");
          break;
        }
      }
    }
    return problems;
  }

  /** Corners of a tag in field-center coordinates, in the same order the sim uses. */
  static Translation3d[] tagCorners(SimFieldMap.Tag tag, double half) {
    double[][] offsets = {{0, half, -half}, {0, -half, -half}, {0, -half, half}, {0, half, half}};
    Translation3d[] out = new Translation3d[4];
    for (int i = 0; i < 4; i++) {
      out[i] =
          tag.poseFieldCenter()
              .transformBy(
                  new Transform3d(
                      new Translation3d(offsets[i][0], offsets[i][1], offsets[i][2]),
                      new Rotation3d()))
              .getTranslation();
    }
    return out;
  }

  /** Slab test of the segment against an axis-aligned box. */
  private static boolean segmentTouchesBox(double[] p, double[] d, double[] min, double[] max) {
    double tEnter = 0;
    double tExit = 1;
    for (int axis = 0; axis < 3; axis++) {
      if (Math.abs(d[axis]) < 1e-12) {
        if (p[axis] < min[axis] || p[axis] > max[axis]) {
          return false;
        }
        continue;
      }
      double t1 = (min[axis] - p[axis]) / d[axis];
      double t2 = (max[axis] - p[axis]) / d[axis];
      tEnter = Math.max(tEnter, Math.min(t1, t2));
      tExit = Math.min(tExit, Math.max(t1, t2));
      if (tEnter > tExit) {
        return false;
      }
    }
    return true;
  }

  /** Moller-Trumbore. Returns the segment parameter of the hit, or NaN. Both faces count. */
  private static double hitTriangle(double[] p, double[] d, double[] v, int a, int b, int c) {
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
    if (Math.abs(det) < 1e-12) {
      return Double.NaN;
    }
    double inv = 1 / det;
    final double sx = p[0] - v[a];
    final double sy = p[1] - v[a + 1];
    final double sz = p[2] - v[a + 2];
    double u = inv * (sx * hx + sy * hy + sz * hz);
    if (u < 0 || u > 1) {
      return Double.NaN;
    }
    final double qx = sy * e1z - sz * e1y;
    final double qy = sz * e1x - sx * e1z;
    final double qz = sx * e1y - sy * e1x;
    double w = inv * (d[0] * qx + d[1] * qy + d[2] * qz);
    if (w < 0 || u + w > 1) {
      return Double.NaN;
    }
    return inv * (e2x * qx + e2y * qy + e2z * qz);
  }

  // ---- glTF helpers ---------------------------------------------------------------------------

  private static List<Object> list(Map<String, Object> map, String key) {
    Object value = map.get(key);
    return value instanceof List<?> l ? (List<Object>) l : List.of();
  }

  private static double[] identity() {
    return new double[] {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  }

  /** Column-major 4x4 product a * b, glTF's own layout. */
  private static double[] multiply(double[] a, double[] b) {
    double[] out = new double[16];
    for (int col = 0; col < 4; col++) {
      for (int row = 0; row < 4; row++) {
        double sum = 0;
        for (int k = 0; k < 4; k++) {
          sum += a[k * 4 + row] * b[col * 4 + k];
        }
        out[col * 4 + row] = sum;
      }
    }
    return out;
  }

  /** A node's own transform: the matrix when given, else translation, rotation, scale. */
  private static double[] localMatrix(Map<String, Object> node) {
    double[] matrix = Json.numbers(node, "matrix");
    if (matrix.length == 16) {
      return matrix;
    }
    double[] t = Json.numbers(node, "translation");
    double[] q = Json.numbers(node, "rotation");
    double[] s = Json.numbers(node, "scale");
    final double tx = t.length == 3 ? t[0] : 0;
    final double ty = t.length == 3 ? t[1] : 0;
    final double tz = t.length == 3 ? t[2] : 0;
    double sx = s.length == 3 ? s[0] : 1;
    final double sy = s.length == 3 ? s[1] : 1;
    final double sz = s.length == 3 ? s[2] : 1;
    double qx = q.length == 4 ? q[0] : 0;
    double qy = q.length == 4 ? q[1] : 0;
    double qz = q.length == 4 ? q[2] : 0;
    double qw = q.length == 4 ? q[3] : 1;
    double qNorm = Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (qNorm > 1e-12) {
      qx /= qNorm;
      qy /= qNorm;
      qz /= qNorm;
      qw /= qNorm;
    } else {
      qx = 0;
      qy = 0;
      qz = 0;
      qw = 1;
    }
    // Rotation matrix from the quaternion, columns scaled, translation in the last column.
    double[] m = new double[16];
    m[0] = (1 - 2 * (qy * qy + qz * qz)) * sx;
    m[1] = (2 * (qx * qy + qz * qw)) * sx;
    m[2] = (2 * (qx * qz - qy * qw)) * sx;
    m[4] = (2 * (qx * qy - qz * qw)) * sy;
    m[5] = (1 - 2 * (qx * qx + qz * qz)) * sy;
    m[6] = (2 * (qy * qz + qx * qw)) * sy;
    m[8] = (2 * (qx * qz + qy * qw)) * sz;
    m[9] = (2 * (qy * qz - qx * qw)) * sz;
    m[10] = (1 - 2 * (qx * qx + qy * qy)) * sz;
    m[12] = tx;
    m[13] = ty;
    m[14] = tz;
    m[15] = 1;
    return m;
  }

  @SuppressWarnings("unchecked")
  private float[] floats(List<Object> accessors, List<Object> views, ByteBuffer bin, int index) {
    if (index < 0 || index >= accessors.size()) {
      return new float[0];
    }
    Map<String, Object> accessor = (Map<String, Object>) accessors.get(index);
    if (accessor.containsKey("sparse")) {
      warnings.add("glTF sparse position accessors are not supported");
      return new float[0];
    }
    int viewIndex = (int) Json.number(accessor, "bufferView", -1);
    if (viewIndex < 0 || viewIndex >= views.size()) {
      return new float[0];
    }
    int componentType = (int) Json.number(accessor, "componentType", 5126);
    if (componentType != 5126 || !"VEC3".equals(Json.string(accessor, "type", "VEC3"))) {
      warnings.add("glTF position accessor must be FLOAT VEC3");
      return new float[0];
    }
    Map<String, Object> view = (Map<String, Object>) views.get(viewIndex);
    int count = (int) Json.number(accessor, "count", 0);
    if (count <= 0) {
      return new float[0];
    }
    int components = 3;
    int start = (int) (Json.number(view, "byteOffset", 0) + Json.number(accessor, "byteOffset", 0));
    int rawStride = (int) Json.number(view, "byteStride", 0);
    int stride = rawStride > 0 ? rawStride : 4 * components;
    if (start < 0
        || stride < 4 * components
        || start + (long) (count - 1) * stride + 4L * components > bin.limit()) {
      warnings.add("glTF position accessor exceeds buffer bounds");
      return new float[0];
    }
    float[] out = new float[count * components];
    for (int i = 0; i < count; i++) {
      for (int c = 0; c < components; c++) {
        out[i * components + c] = bin.getFloat(start + i * stride + 4 * c);
      }
    }
    return out;
  }

  @SuppressWarnings("unchecked")
  private int[] ints(List<Object> accessors, List<Object> views, ByteBuffer bin, int index) {
    if (index < 0 || index >= accessors.size()) {
      return new int[0];
    }
    Map<String, Object> accessor = (Map<String, Object>) accessors.get(index);
    if (accessor.containsKey("sparse")) {
      warnings.add("glTF sparse index accessors are not supported");
      return new int[0];
    }
    int viewIndex = (int) Json.number(accessor, "bufferView", -1);
    if (viewIndex < 0 || viewIndex >= views.size()) {
      return new int[0];
    }
    Map<String, Object> view = (Map<String, Object>) views.get(viewIndex);
    int count = (int) Json.number(accessor, "count", 0);
    if (count <= 0) {
      return new int[0];
    }
    int componentType = (int) Json.number(accessor, "componentType", 5123);
    int elemSize =
        switch (componentType) {
          case 5121 -> 1;
          case 5125 -> 4;
          default -> 2;
        };
    int start = (int) (Json.number(view, "byteOffset", 0) + Json.number(accessor, "byteOffset", 0));
    if (start < 0 || start + (long) count * elemSize > bin.limit()) {
      warnings.add("glTF index accessor exceeds buffer bounds");
      return new int[0];
    }
    int[] out = new int[count];
    for (int i = 0; i < count; i++) {
      out[i] =
          switch (componentType) {
            case 5121 -> bin.get(start + i) & 0xFF;
            case 5125 -> bin.getInt(start + 4 * i);
            default -> bin.getShort(start + 2 * i) & 0xFFFF;
          };
    }
    return out;
  }
}
