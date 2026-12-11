// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <array>
#include <string_view>

#include "wpi/units/frequency.hpp"

namespace limelight::sim {

/**
 * Camera hardware presets for the simulation. Each preset carries the default
 * calibration the camera firmware ships for that model: the camera matrix and
 * distortion coefficients at the processing resolution, plus a nominal frame
 * rate. The simulation projects tags with this calibration. It also reports
 * the calibration in the results envelope, so GetCameraIntrinsics() returns
 * what a real camera of that model reports before a custom calibration is
 * uploaded.
 *
 * This table is generated from the firmware's default calibration data. Do not
 * edit the values by hand.
 */
class Hardware {
 public:
  /** Limelight 3. */
  static const Hardware LIMELIGHT_3;
  /** Limelight 3A. */
  static const Hardware LIMELIGHT_3A;
  /** Limelight 3G. */
  static const Hardware LIMELIGHT_3G;
  /** Limelight 4. */
  static const Hardware LIMELIGHT_4;
  /** Limelight 2+. */
  static const Hardware LIMELIGHT_2_PLUS;
  /** Arducam OV9281 USB on a Systemcore USB port. */
  static const Hardware ARDUCAM_OV9281_USB;
  /** Arducam OV9782 / goBILDA Global on a Systemcore USB port. */
  static const Hardware ARDUCAM_OV9782_GOBILDA_GLOBAL;
  /** Arducam OV2311 USB on a Systemcore USB port. */
  static const Hardware ARDUCAM_OV2311_USB;
  /** Innomaker OV9281 USB on a Systemcore USB port. */
  static const Hardware INNOMAKER_OV9281_USB;
  /** Logitech C930 on a Systemcore USB port. */
  static const Hardware LOGITECH_C930;
  /** Logitech C270 (720P, Model B) on a Systemcore USB port. */
  static const Hardware LOGITECH_C270_720P_MODEL_B;
  /** Logitech C270 (960p, Model A) on a Systemcore USB port. */
  static const Hardware LOGITECH_C270_960P_MODEL_A;
  /** Logi C270 HD (720p, Model C) on a Systemcore USB port. */
  static const Hardware LOGI_C270_HD_720P_MODEL_C;
  /** Logitech C310 on a Systemcore USB port. */
  static const Hardware LOGITECH_C310;
  /** Logitech C920 on a Systemcore USB port. */
  static const Hardware LOGITECH_C920;
  /** Logitech Brio 101 on a Systemcore USB port. */
  static const Hardware LOGITECH_BRIO_101;
  /** Logitech Brio 100 on a Systemcore USB port. */
  static const Hardware LOGITECH_BRIO_100;
  /** NexiGo N60 FHD on a Systemcore USB port. */
  static const Hardware NEXIGO_N60_FHD;
  /** Logitech C922 Pro Stream on a Systemcore USB port. */
  static const Hardware LOGITECH_C922_PRO_STREAM;
  /** Logitech 1080P Pro Stream on a Systemcore USB port. */
  static const Hardware LOGITECH_1080P_PRO_STREAM;
  /** Waveshare OV9281 USB on a Systemcore USB port. */
  static const Hardware WAVESHARE_OV9281_USB;
  /** UC60 / goBILDA Rolling on a Systemcore USB port. */
  static const Hardware UC60_GOBILDA_ROLLING;
  /** ThriftyBot ThriftiestCam on a Systemcore USB port. */
  static const Hardware THRIFTYBOT_THRIFTIESTCAM;
  /** Microsoft LifeCam HD-3000 on a Systemcore USB port. */
  static const Hardware MICROSOFT_LIFECAM_HD_3000;
  /** Sony PS3 Eye on a Systemcore USB port. */
  static const Hardware SONY_PS3_EYE;

  /**
   * Constructs a hardware model description. Prefer the static presets unless
   * supplying custom calibration data.
   */
  constexpr Hardware(std::string_view label, int hardwareType, int widthPixels,
                     int heightPixels, wpi::units::hertz_t frameRate, bool imu,
                     std::array<double, 9> cameraMatrix,
                     std::array<double, 5> distortion)
      : m_label(label),
        m_hardwareType(hardwareType),
        m_widthPixels(widthPixels),
        m_heightPixels(heightPixels),
        m_frameRate(frameRate),
        m_imu(imu),
        m_cameraMatrix(cameraMatrix),
        m_distortion(distortion) {}

  /** @return Human-readable camera name. */
  constexpr std::string_view GetLabel() const { return m_label; }

  /** @return Hardware type number the camera reports in the results envelope.
   */
  constexpr int GetHardwareType() const { return m_hardwareType; }

  /** @return Processing resolution width in pixels. */
  constexpr int GetWidthPixels() const { return m_widthPixels; }

  /** @return Processing resolution height in pixels. */
  constexpr int GetHeightPixels() const { return m_heightPixels; }

  /** @return Nominal frame rate. */
  constexpr wpi::units::hertz_t GetFrameRate() const { return m_frameRate; }

  /** @return True if this camera has a built-in IMU. */
  constexpr bool HasImu() const { return m_imu; }

  /** @return 3x3 row-major camera matrix at the processing resolution. */
  constexpr const std::array<double, 9>& GetCameraMatrix() const {
    return m_cameraMatrix;
  }

  /** @return OpenCV distortion coefficients [k1, k2, p1, p2, k3]. */
  constexpr const std::array<double, 5>& GetDistortion() const {
    return m_distortion;
  }

 private:
  std::string_view m_label;
  int m_hardwareType;
  int m_widthPixels;
  int m_heightPixels;
  wpi::units::hertz_t m_frameRate;
  bool m_imu;
  std::array<double, 9> m_cameraMatrix;
  std::array<double, 5> m_distortion;
};

inline constexpr Hardware Hardware::LIMELIGHT_3{
    "Limelight 3",
    4,
    1280,
    960,
    wpi::units::hertz_t{90.0},
    false,
    {1038.54, 0, 609.345, 0, 1037.54, 469.07, 0, 0, 1},
    {0.186092, -0.623505, -0.00025751, -0.00047913, 0.618679}};

inline constexpr Hardware Hardware::LIMELIGHT_3A{
    "Limelight 3A",
    7,
    1280,
    960,
    wpi::units::hertz_t{50.0},
    false,
    {1221.44, 0, 637.226, 0, 1223.4, 502.549, 0, 0, 1},
    {0.177168, -0.457341, 0.00275273, 0.000360028, 0.178259}};

inline constexpr Hardware Hardware::LIMELIGHT_3G{
    "Limelight 3G",
    8,
    1280,
    800,
    wpi::units::hertz_t{120.0},
    false,
    {733.969, 0, 633.409, 0, 733.487, 416.257, 0, 0, 1},
    {0.133086, -0.211367, -0.000242067, 0.000466406, 0.0562197}};

inline constexpr Hardware Hardware::LIMELIGHT_4{
    "Limelight 4",
    6,
    1280,
    800,
    wpi::units::hertz_t{120.0},
    true,
    {733.969, 0, 633.409, 0, 733.487, 416.257, 0, 0, 1},
    {0.133086, -0.211367, -0.000242067, 0.000466406, 0.0562197}};

inline constexpr Hardware Hardware::LIMELIGHT_2_PLUS{
    "Limelight 2+",
    2,
    1280,
    960,
    wpi::units::hertz_t{90.0},
    false,
    {1038.54, 0, 609.345, 0, 1037.54, 469.07, 0, 0, 1},
    {0.186092, -0.623505, -0.00025751, -0.00047913, 0.618679}};

inline constexpr Hardware Hardware::ARDUCAM_OV9281_USB{
    "Arducam OV9281 USB",
    11,
    1280,
    800,
    wpi::units::hertz_t{100.0},
    false,
    {911.989, 0, 641.467, 0, 911.271, 392.041, 0, 0, 1},
    {0.0572282, -0.0807053, -0.00031192, -0.000617275, 0.00562735}};

inline constexpr Hardware Hardware::ARDUCAM_OV9782_GOBILDA_GLOBAL{
    "Arducam OV9782 / goBILDA Global",
    11,
    1280,
    800,
    wpi::units::hertz_t{30.0},
    false,
    {910.305, 0, 651.542, 0, 909.624, 364.774, 0, 0, 1},
    {0.0429258, -0.0716939, 0.000369803, 0.000292545, 0.0351366}};

inline constexpr Hardware Hardware::ARDUCAM_OV2311_USB{
    "Arducam OV2311 USB",
    11,
    1600,
    1200,
    wpi::units::hertz_t{30.0},
    false,
    {909.736, 0, 794.083, 0, 909.377, 632.506, 0, 0, 1},
    {0.0524869, -0.0838425, -5.17559e-05, -0.000263356, 0.0261757}};

inline constexpr Hardware Hardware::INNOMAKER_OV9281_USB{
    "Innomaker OV9281 USB",
    11,
    1280,
    800,
    wpi::units::hertz_t{30.0},
    false,
    {911.989, 0, 641.467, 0, 911.271, 392.041, 0, 0, 1},
    {0.0572282, -0.0807053, -0.00031192, -0.000617275, 0.00562735}};

inline constexpr Hardware Hardware::LOGITECH_C930{
    "Logitech C930",
    11,
    1280,
    720,
    wpi::units::hertz_t{30.0},
    false,
    {765.28, 0, 655.85, 0, 764.546, 364.072, 0, 0, 1},
    {0.102846, -0.246179, -0.00027028, -0.000257371, 0.115151}};

inline constexpr Hardware Hardware::LOGITECH_C270_720P_MODEL_B{
    "Logitech C270 (720P, Model B)",
    11,
    1280,
    720,
    wpi::units::hertz_t{30.0},
    false,
    {1018.13, 0, 633.25, 0, 1017.81, 368.673, 0, 0, 1},
    {0.150353, -0.395398, -0.00257427, -0.00114177, 0.295397}};

inline constexpr Hardware Hardware::LOGITECH_C270_960P_MODEL_A{
    "Logitech C270 (960p, Model A)",
    11,
    1280,
    960,
    wpi::units::hertz_t{30.0},
    false,
    {1415.38, 0, 621.044, 0, 1414.44, 481.756, 0, 0, 1},
    {-0.00772438, 1.01085, -0.00205892, 0.00104466, -3.44199}};

inline constexpr Hardware Hardware::LOGI_C270_HD_720P_MODEL_C{
    "Logi C270 HD (720p, Model C)",
    11,
    1280,
    720,
    wpi::units::hertz_t{30.0},
    false,
    {1018.13, 0, 633.25, 0, 1017.81, 368.673, 0, 0, 1},
    {0.150353, -0.395398, -0.00257427, -0.00114177, 0.295397}};

inline constexpr Hardware Hardware::LOGITECH_C310{
    "Logitech C310",
    11,
    1280,
    960,
    wpi::units::hertz_t{30.0},
    false,
    {1431.09, 0, 663.859, 0, 1426.34, 470.043, 0, 0, 1},
    {0.0128236, 0.973018, -0.000273107, -0.00439521, -3.77275}};

inline constexpr Hardware Hardware::LOGITECH_C920{
    "Logitech C920",
    11,
    1280,
    720,
    wpi::units::hertz_t{30.0},
    false,
    {943.569, 0, 633.674, 0, 944.02, 353.009, 0, 0, 1},
    {0.0461102, -0.205109, -0.00101391, -0.00261828, 0.180565}};

inline constexpr Hardware Hardware::LOGITECH_BRIO_101{
    "Logitech Brio 101",
    11,
    1920,
    1080,
    wpi::units::hertz_t{30.0},
    false,
    {1978.06, 0, 954.259, 0, 1974.43, 527.617, 0, 0, 1},
    {0.134246, -0.435181, 0.00027849, 0.00206625, 0.0251572}};

inline constexpr Hardware Hardware::LOGITECH_BRIO_100{
    "Logitech Brio 100",
    11,
    1920,
    1080,
    wpi::units::hertz_t{30.0},
    false,
    {1978.06, 0, 954.259, 0, 1974.43, 527.617, 0, 0, 1},
    {0.134246, -0.435181, 0.00027849, 0.00206625, 0.0251572}};

inline constexpr Hardware Hardware::NEXIGO_N60_FHD{
    "NexiGo N60 FHD",
    11,
    1280,
    720,
    wpi::units::hertz_t{30.0},
    false,
    {985.084, 0, 653.204, 0, 984.181, 325.351, 0, 0, 1},
    {-0.368234, 0.140131, 0.00101202, -0.000350195, -0.0292}};

inline constexpr Hardware Hardware::LOGITECH_C922_PRO_STREAM{
    "Logitech C922 Pro Stream",
    11,
    640,
    480,
    wpi::units::hertz_t{30.0},
    false,
    {631.898, 0, 321.654, 0, 631.244, 230.142, 0, 0, 1},
    {0.0462719, -0.278088, -0.00149739, -0.00176584, 0.442558}};

inline constexpr Hardware Hardware::LOGITECH_1080P_PRO_STREAM{
    "Logitech 1080P Pro Stream",
    11,
    1280,
    720,
    wpi::units::hertz_t{30.0},
    false,
    {952.674, 0, 624.39, 0, 952.632, 377.386, 0, 0, 1},
    {0.0483612, -0.216756, -0.000846575, -0.00353375, 0.214917}};

inline constexpr Hardware Hardware::WAVESHARE_OV9281_USB{
    "Waveshare OV9281 USB",
    11,
    1280,
    720,
    wpi::units::hertz_t{60.0},
    false,
    {553.443, 0, 638.383, 0, 553.41, 376.848, 0, 0, 1},
    {-0.0828276, 0.106575, 0.00038163, 0.000207987, -0.0520991}};

inline constexpr Hardware Hardware::UC60_GOBILDA_ROLLING{
    "UC60 / goBILDA Rolling",
    11,
    1280,
    720,
    wpi::units::hertz_t{30.0},
    false,
    {960.904, 0, 650.436, 0, 958.68, 373.068, 0, 0, 1},
    {0.108022, -0.27471, -0.00155397, -0.000853748, 0.180799}};

inline constexpr Hardware Hardware::THRIFTYBOT_THRIFTIESTCAM{
    "ThriftyBot ThriftiestCam",
    11,
    1280,
    800,
    wpi::units::hertz_t{120.0},
    false,
    {738.363, 0, 662.988, 0, 737.953, 381.215, 0, 0, 1},
    {0.123602, -0.200682, 0.00111032, 0.000652625, 0.0551351}};

inline constexpr Hardware Hardware::MICROSOFT_LIFECAM_HD_3000{
    "Microsoft LifeCam HD-3000",
    11,
    1280,
    720,
    wpi::units::hertz_t{30.0},
    false,
    {1118.49, 0, 655.621, 0, 1117.37, 357.233, 0, 0, 1},
    {0.159433, -1.21423, -0.00233189, -0.00235644, 2.27954}};

inline constexpr Hardware Hardware::SONY_PS3_EYE{
    "Sony PS3 Eye",
    11,
    640,
    480,
    wpi::units::hertz_t{30.0},
    false,
    {543.857, 0, 297.18, 0, 542.813, 244.389, 0, 0, 1},
    {-0.112718, 0.183095, -0.00201489, -0.00101165, -0.0740009}};

}  // namespace limelight::sim
