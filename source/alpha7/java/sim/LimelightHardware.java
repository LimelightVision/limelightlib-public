// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

package com.limelightvision.sim;

import java.util.Arrays;

/**
 * Camera hardware presets for the simulation. Each preset carries an idealized calibration derived
 * from the camera firmware's default calibration for that model: the model's focal length and
 * radial distortion at the processing resolution, with a centered principal point and zero
 * tangential distortion, plus a nominal frame rate. The simulation projects tags with this
 * calibration and reports it in the results envelope.
 */
public enum LimelightHardware {
  /** Limelight 3. */
  LIMELIGHT_3(
      "Limelight 3",
      4,
      1280,
      960,
      90,
      false,
      new double[] {1038.04, 0, 639.5, 0, 1038.04, 479.5, 0, 0, 1},
      new double[] {0.186092, -0.623505, 0, 0, 0.618679}),
  /** Limelight 3A. */
  LIMELIGHT_3A(
      "Limelight 3A",
      7,
      1280,
      960,
      50,
      false,
      new double[] {1222.42, 0, 639.5, 0, 1222.42, 479.5, 0, 0, 1},
      new double[] {0.177168, -0.457341, 0, 0, 0.178259}),
  /** Limelight 3G. */
  LIMELIGHT_3G(
      "Limelight 3G",
      8,
      1280,
      800,
      120,
      false,
      new double[] {733.73, 0, 639.5, 0, 733.73, 399.5, 0, 0, 1},
      new double[] {0.133086, -0.211367, 0, 0, 0.0562197}),
  /** Limelight 4. */
  LIMELIGHT_4(
      "Limelight 4",
      6,
      1280,
      800,
      120,
      true,
      new double[] {733.73, 0, 639.5, 0, 733.73, 399.5, 0, 0, 1},
      new double[] {0.133086, -0.211367, 0, 0, 0.0562197}),
  /** Limelight 2+. */
  LIMELIGHT_2_PLUS(
      "Limelight 2+",
      2,
      1280,
      960,
      90,
      false,
      new double[] {1038.04, 0, 639.5, 0, 1038.04, 479.5, 0, 0, 1},
      new double[] {0.186092, -0.623505, 0, 0, 0.618679}),
  /** Arducam OV9281 USB on a Systemcore USB port. */
  ARDUCAM_OV9281_USB(
      "Arducam OV9281 USB",
      11,
      1280,
      800,
      100,
      false,
      new double[] {911.63, 0, 639.5, 0, 911.63, 399.5, 0, 0, 1},
      new double[] {0.0572282, -0.0807053, 0, 0, 0.00562735}),
  /** Arducam OV9782 / goBILDA Global on a Systemcore USB port. */
  ARDUCAM_OV9782_GOBILDA_GLOBAL(
      "Arducam OV9782 / goBILDA Global",
      11,
      1280,
      800,
      30,
      false,
      new double[] {909.96, 0, 639.5, 0, 909.96, 399.5, 0, 0, 1},
      new double[] {0.0429258, -0.0716939, 0, 0, 0.0351366}),
  /** Arducam OV2311 USB on a Systemcore USB port. */
  ARDUCAM_OV2311_USB(
      "Arducam OV2311 USB",
      11,
      1600,
      1200,
      30,
      false,
      new double[] {909.56, 0, 799.5, 0, 909.56, 599.5, 0, 0, 1},
      new double[] {0.0524869, -0.0838425, 0, 0, 0.0261757}),
  /** Innomaker OV9281 USB on a Systemcore USB port. */
  INNOMAKER_OV9281_USB(
      "Innomaker OV9281 USB",
      11,
      1280,
      800,
      30,
      false,
      new double[] {911.63, 0, 639.5, 0, 911.63, 399.5, 0, 0, 1},
      new double[] {0.0572282, -0.0807053, 0, 0, 0.00562735}),
  /** Logitech C930 on a Systemcore USB port. */
  LOGITECH_C930(
      "Logitech C930",
      11,
      1280,
      720,
      30,
      false,
      new double[] {764.91, 0, 639.5, 0, 764.91, 359.5, 0, 0, 1},
      new double[] {0.102846, -0.246179, 0, 0, 0.115151}),
  /** Logitech C270 (720P, Model B) on a Systemcore USB port. */
  LOGITECH_C270_720P_MODEL_B(
      "Logitech C270 (720P, Model B)",
      11,
      1280,
      720,
      30,
      false,
      new double[] {1017.97, 0, 639.5, 0, 1017.97, 359.5, 0, 0, 1},
      new double[] {0.150353, -0.395398, 0, 0, 0.295397}),
  /** Logitech C270 (960p, Model A) on a Systemcore USB port. */
  LOGITECH_C270_960P_MODEL_A(
      "Logitech C270 (960p, Model A)",
      11,
      1280,
      960,
      30,
      false,
      new double[] {1414.91, 0, 639.5, 0, 1414.91, 479.5, 0, 0, 1},
      new double[] {-0.00772438, 1.01085, 0, 0, -3.44199}),
  /** Logi C270 HD (720p, Model C) on a Systemcore USB port. */
  LOGI_C270_HD_720P_MODEL_C(
      "Logi C270 HD (720p, Model C)",
      11,
      1280,
      720,
      30,
      false,
      new double[] {1017.97, 0, 639.5, 0, 1017.97, 359.5, 0, 0, 1},
      new double[] {0.150353, -0.395398, 0, 0, 0.295397}),
  /** Logitech C310 on a Systemcore USB port. */
  LOGITECH_C310(
      "Logitech C310",
      11,
      1280,
      960,
      30,
      false,
      new double[] {1428.71, 0, 639.5, 0, 1428.71, 479.5, 0, 0, 1},
      new double[] {0.0128236, 0.973018, 0, 0, -3.77275}),
  /** Logitech C920 on a Systemcore USB port. */
  LOGITECH_C920(
      "Logitech C920",
      11,
      1280,
      720,
      30,
      false,
      new double[] {943.79, 0, 639.5, 0, 943.79, 359.5, 0, 0, 1},
      new double[] {0.0461102, -0.205109, 0, 0, 0.180565}),
  /** Logitech Brio 101 on a Systemcore USB port. */
  LOGITECH_BRIO_101(
      "Logitech Brio 101",
      11,
      1920,
      1080,
      30,
      false,
      new double[] {1976.24, 0, 959.5, 0, 1976.24, 539.5, 0, 0, 1},
      new double[] {0.134246, -0.435181, 0, 0, 0.0251572}),
  /** Logitech Brio 100 on a Systemcore USB port. */
  LOGITECH_BRIO_100(
      "Logitech Brio 100",
      11,
      1920,
      1080,
      30,
      false,
      new double[] {1976.24, 0, 959.5, 0, 1976.24, 539.5, 0, 0, 1},
      new double[] {0.134246, -0.435181, 0, 0, 0.0251572}),
  /** NexiGo N60 FHD on a Systemcore USB port. */
  NEXIGO_N60_FHD(
      "NexiGo N60 FHD",
      11,
      1280,
      720,
      30,
      false,
      new double[] {984.63, 0, 639.5, 0, 984.63, 359.5, 0, 0, 1},
      new double[] {-0.368234, 0.140131, 0, 0, -0.0292}),
  /** Logitech C922 Pro Stream on a Systemcore USB port. */
  LOGITECH_C922_PRO_STREAM(
      "Logitech C922 Pro Stream",
      11,
      640,
      480,
      30,
      false,
      new double[] {631.57, 0, 319.5, 0, 631.57, 239.5, 0, 0, 1},
      new double[] {0.0462719, -0.278088, 0, 0, 0.442558}),
  /** Logitech 1080P Pro Stream on a Systemcore USB port. */
  LOGITECH_1080P_PRO_STREAM(
      "Logitech 1080P Pro Stream",
      11,
      1280,
      720,
      30,
      false,
      new double[] {952.65, 0, 639.5, 0, 952.65, 359.5, 0, 0, 1},
      new double[] {0.0483612, -0.216756, 0, 0, 0.214917}),
  /** Waveshare OV9281 USB on a Systemcore USB port. */
  WAVESHARE_OV9281_USB(
      "Waveshare OV9281 USB",
      11,
      1280,
      720,
      60,
      false,
      new double[] {553.43, 0, 639.5, 0, 553.43, 359.5, 0, 0, 1},
      new double[] {-0.0828276, 0.106575, 0, 0, -0.0520991}),
  /** UC60 / goBILDA Rolling on a Systemcore USB port. */
  UC60_GOBILDA_ROLLING(
      "UC60 / goBILDA Rolling",
      11,
      1280,
      720,
      30,
      false,
      new double[] {959.79, 0, 639.5, 0, 959.79, 359.5, 0, 0, 1},
      new double[] {0.108022, -0.27471, 0, 0, 0.180799}),
  /** ThriftyBot ThriftyCam on a Systemcore USB port. */
  THRIFTYBOT_THRIFTYCAM(
      "ThriftyBot ThriftyCam",
      11,
      1600,
      1304,
      60,
      false,
      new double[] {1377.29, 0, 799.5, 0, 1377.29, 651.5, 0, 0, 1},
      new double[] {-0.0170546, -0.0354667, 0, 0, 0.0650215}),
  /** ThriftyBot ThriftiestCam on a Systemcore USB port. */
  THRIFTYBOT_THRIFTIESTCAM(
      "ThriftyBot ThriftiestCam",
      11,
      1280,
      800,
      120,
      false,
      new double[] {738.16, 0, 639.5, 0, 738.16, 399.5, 0, 0, 1},
      new double[] {0.123602, -0.200682, 0, 0, 0.0551351}),
  /** Microsoft LifeCam HD-3000 on a Systemcore USB port. */
  MICROSOFT_LIFECAM_HD_3000(
      "Microsoft LifeCam HD-3000",
      11,
      1280,
      720,
      30,
      false,
      new double[] {1117.93, 0, 639.5, 0, 1117.93, 359.5, 0, 0, 1},
      new double[] {0.159433, -1.21423, 0, 0, 2.27954}),
  /** Sony PS3 Eye on a Systemcore USB port. */
  SONY_PS3_EYE(
      "Sony PS3 Eye",
      11,
      640,
      480,
      30,
      false,
      new double[] {543.34, 0, 319.5, 0, 543.34, 239.5, 0, 0, 1},
      new double[] {-0.112718, 0.183095, 0, 0, -0.0740009});

  private final String label;
  private final int hardwareType;
  private final int widthPixels;
  private final int heightPixels;
  private final double frameRate;
  private final boolean imu;
  private final double[] cameraMatrix;
  private final double[] distortion;

  LimelightHardware(
      String label,
      int hardwareType,
      int widthPixels,
      int heightPixels,
      double frameRate,
      boolean imu,
      double[] cameraMatrix,
      double[] distortion) {
    this.label = label;
    this.hardwareType = hardwareType;
    this.widthPixels = widthPixels;
    this.heightPixels = heightPixels;
    this.frameRate = frameRate;
    this.imu = imu;
    this.cameraMatrix = cameraMatrix;
    this.distortion = distortion;
  }

  /**
   * Returns the human-readable camera name.
   *
   * @return Human-readable camera name.
   */
  public String getLabel() {
    return label;
  }

  /**
   * Returns the hardware type number the camera reports in the results envelope.
   *
   * @return LimelightHardware type identifier.
   */
  public int getHardwareType() {
    return hardwareType;
  }

  /**
   * Returns the processing resolution width in pixels.
   *
   * @return Width in pixels.
   */
  public int getWidthPixels() {
    return widthPixels;
  }

  /**
   * Returns the processing resolution height in pixels.
   *
   * @return Height in pixels.
   */
  public int getHeightPixels() {
    return heightPixels;
  }

  /**
   * Returns the nominal frame rate in frames per second (Hz).
   *
   * @return Nominal frame rate in Hz.
   */
  public double getFrameRateHz() {
    return frameRate;
  }

  /**
   * Returns true if this camera has a built-in IMU.
   *
   * @return True if camera has a built-in IMU.
   */
  public boolean hasIMU() {
    return imu;
  }

  /**
   * Returns a copy of the 3x3 row-major camera matrix at the processing resolution.
   *
   * @return Copy of 3x3 row-major camera matrix.
   */
  public double[] getCameraMatrix() {
    return Arrays.copyOf(cameraMatrix, cameraMatrix.length);
  }

  /**
   * Returns a copy of the OpenCV distortion coefficients.
   *
   * @return Copy of distortion coefficients.
   */
  public double[] getDistortion() {
    return Arrays.copyOf(distortion, distortion.length);
  }
}
