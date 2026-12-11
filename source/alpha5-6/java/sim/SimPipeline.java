// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

package com.limelightvision.sim;

import java.util.Map;

/** The parts of a .vpr pipeline file the simulation uses. Keys match the camera's file format. */
final class SimPipeline {
  static final String FIDUCIAL_TYPE = "pipe_fiducial";

  final String type;
  final double tagSizeMeters;
  final int[] idFilter;
  final double cropXMin;
  final double cropXMax;
  final double cropYMin;
  final double cropYMax;

  /** Point of interest set in the pipeline: forward, left, up from the tag center, in meters. */
  final double[] poi;

  /** True when the pipeline uses each tag's point of interest from the field map. */
  final boolean useMapPoi;

  /**
   * Which target comes first and so provides tx, ty, and tdist. 0 largest, 1 smallest, 2 highest, 3
   * lowest, 4 rightmost, 5 leftmost, 6 closest to the image center.
   */
  final int sortMode;

  /** True when the pipeline also posts the classic NetworkTables values next to the envelope. */
  final boolean classicNt;

  /** True when the envelope carries the pixel corners of each target. */
  final boolean sendCorners;

  /** Crosshair A: x and y in normalized image coordinates (-1 to 1, y up) and its area (0 to 1). */
  final double crossAx;

  final double crossAy;
  final double crossAa;

  /** Crosshair B, used only in dual crosshair mode. */
  final double crossBx;

  final double crossBy;
  final double crossBa;

  /** True for dual crosshair mode: the crosshair moves between A and B with the target area. */
  final boolean dualCrosshair;

  /**
   * Keystone of the crop region, -0.95 to 0.95. Horizontal shrinks the right edge when positive and
   * the left edge when negative. Vertical shrinks the bottom edge when positive and the top edge
   * when negative. Zero is a plain rectangle.
   */
  final double perspectiveH;

  final double perspectiveV;

  private SimPipeline(String type, Map<String, Object> m) {
    this.type = type;
    tagSizeMeters = Json.number(m, "fiducial_size", 165.1) / 1000.0;
    double[] filters = Json.numbers(m, "fiducial_idfilters");
    idFilter = new int[filters.length];
    for (int i = 0; i < idFilter.length; i++) {
      idFilter[i] = (int) filters[i];
    }
    cropXMin = Json.number(m, "crop_x_min", -1);
    cropXMax = Json.number(m, "crop_x_max", 1);
    cropYMin = Json.number(m, "crop_y_min", -1);
    cropYMax = Json.number(m, "crop_y_max", 1);
    poi =
        new double[] {Json.number(m, "tsf", 0), Json.number(m, "tss", 0), Json.number(m, "tsu", 0)};
    useMapPoi = Json.number(m, "use_fmap_poi", 0) != 0;
    sortMode = (int) Json.number(m, "contour_sort_final", 0);
    classicNt = Json.number(m, "enable_classic_nt", 0) != 0;
    sendCorners = Json.number(m, "send_corners", 0) != 0;
    crossAx = Json.number(m, "cross_a_x", 0);
    crossAy = Json.number(m, "cross_a_y", 0);
    crossAa = Json.number(m, "cross_a_a", 1);
    crossBx = Json.number(m, "cross_b_x", 0);
    crossBy = Json.number(m, "cross_b_y", 0);
    crossBa = Json.number(m, "cross_b_a", 1);
    dualCrosshair = Json.number(m, "calibration_type", 0) != 0;
    perspectiveH = Json.number(m, "crop_perspective_h", 0);
    perspectiveV = Json.number(m, "crop_perspective_v", 0);
  }

  /** The pipeline the sim assumes when a team gives it nothing: AprilTags with defaults. */
  static SimPipeline defaultAprilTag() {
    return new SimPipeline(FIDUCIAL_TYPE, Map.of());
  }

  /** Parses .vpr contents. Bad JSON becomes an unknown pipeline type, which detects nothing. */
  static SimPipeline parse(String contents) {
    SimPipeline parsed = tryParse(contents);
    return parsed != null ? parsed : new SimPipeline("pipe_unknown", Map.of());
  }

  /** Parses .vpr contents, returning null when the text is not a valid JSON object. */
  @SuppressWarnings("unchecked")
  static SimPipeline tryParse(String contents) {
    Object root;
    try {
      root = Json.parse(contents);
    } catch (IllegalArgumentException ex) {
      return null;
    }
    if (!(root instanceof Map<?, ?> map)) {
      return null;
    }
    Map<String, Object> m = (Map<String, Object>) map;
    return new SimPipeline(Json.string(m, "pipeline_type", "pipe_color"), m);
  }

  boolean isAprilTag() {
    return FIDUCIAL_TYPE.equals(type);
  }

  boolean allowsId(int id) {
    if (idFilter.length == 0) {
      return true;
    }
    for (int allowed : idFilter) {
      if (allowed == id) {
        return true;
      }
    }
    return false;
  }

  /**
   * The crosshair position for a target of the given normalized area (0 to 1), in normalized image
   * coordinates. In dual mode it moves between A and B with the area, the way the camera does.
   */
  double[] crosshair(double normalizedArea) {
    if (!dualCrosshair || crossAa == crossBa) {
      return new double[] {crossAx, crossAy};
    }
    double fraction = (normalizedArea - crossAa) / (crossBa - crossAa);
    fraction = Math.max(0, Math.min(1, fraction));
    return new double[] {
      crossAx + fraction * (crossBx - crossAx), crossAy + fraction * (crossBy - crossAy)
    };
  }
}
