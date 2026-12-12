// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

package com.limelightvision;

import java.util.Arrays;

/** Decodes MessagePack results envelopes into {@link LimelightResults}. */
final class ResultsDecoder {
  private ResultsDecoder() {}

  static void decodeResults(MsgPackReader r, LimelightResults.Builder out) {
    int n = r.expectMapHeader();
    for (int i = 0; i < n; i++) {
      String key = r.readString();
      switch (key) {
        case "v":
          out.valid = r.readLong() != 0;
          break;
        case "ts":
          out.timestampMillis = r.readDouble();
          break;
        case "ts_us":
          out.timestampMicros = r.readLong();
          break;
        case "ts_sys":
          out.systemTimestampMicros = r.readLong();
          break;
        case "ts_nt":
          out.ntTimestampMicros = r.readLong();
          break;
        case "fidx":
          out.frameIndex = r.readLong();
          break;
        case "tl":
          out.targetingLatencyMillis = r.readDouble();
          break;
        case "cl":
          out.captureLatencyMillis = r.readDouble();
          break;
        case "pID":
          out.pipelineIndex = r.readDouble();
          break;
        case "pTYPE":
          out.pipelineType = r.readString();
          break;
        case "focus_metric":
          out.focusMetric = r.readDouble();
          break;
        case "stdev_mt1":
          out.stdDevsMT1 = r.readPoseArray();
          break;
        case "stdev_mt2":
          out.stdDevsMT2 = r.readPoseArray();
          break;
        case "botpose":
          out.robotPoseMT1 = r.readPoseArray();
          break;
        case "botpose_wpired":
          out.robotPoseMT1WpiRed = r.readPoseArray();
          break;
        case "botpose_wpiblue":
          out.robotPoseMT1WpiBlue = r.readPoseArray();
          break;
        case "botpose_orb":
          out.robotPoseMT2 = r.readPoseArray();
          break;
        case "botpose_orb_wpired":
          out.robotPoseMT2WpiRed = r.readPoseArray();
          break;
        case "botpose_orb_wpiblue":
          out.robotPoseMT2WpiBlue = r.readPoseArray();
          break;
        case "botpose_tagcount":
          out.reportedTagCount = (int) r.readLong();
          break;
        case "botpose_span":
          out.tagSpanMeters = r.readDouble();
          break;
        case "botpose_avgdist":
          out.avgTagDistanceMeters = r.readDouble();
          break;
        case "botpose_avgarea":
          out.avgTagAreaPercent = r.readDouble();
          break;
        case "t6c_rs":
          out.cameraPoseRobotSpace = r.readPoseArray();
          break;
        case "PythonOut":
          out.pythonOutput = r.readDoubleArray();
          break;
        case "tx":
          out.txDegrees = r.readDouble();
          break;
        case "ty":
          out.tyDegrees = r.readDouble();
          break;
        case "txnc":
          out.txDegreesNoCrosshair = r.readDouble();
          break;
        case "tync":
          out.tyDegreesNoCrosshair = r.readDouble();
          break;
        case "ta":
          out.targetAreaPercent = r.readDouble();
          break;
        case "tdist":
          out.targetDistanceMeters = r.readDouble();
          break;
        case "Retro":
          out.retroTargets = decodeRetroTargets(r);
          break;
        case "Fiducial":
          out.fiducialTargets = decodeFiducialTargets(r);
          break;
        case "Detector":
          out.detectorTargets = decodeDetectorTargets(r);
          break;
        case "Classifier":
          out.classifierTargets = decodeClassifierTargets(r);
          break;
        case "ClassifierRejected":
          out.classifierTargetsRejected = decodeClassifierTargets(r);
          break;
        case "Barcode":
          out.barcodeTargets = decodeBarcodeTargets(r);
          break;
        case "Counter":
          out.counterTargets = decodeCounterTargets(r);
          break;
        case "OCR":
          out.ocrTargets = decodeOCRTargets(r);
          break;
        case "imu":
          decodeIMU(r, out.imu);
          break;
        case "hw":
          decodeHardware(r, out.hardware);
          break;
        case "rewind":
          decodeRewind(r, out.rewind);
          break;
        case "botorient":
          decodeBotOrientation(r, out.robotOrientation);
          break;
        case "intrinsics":
          decodeIntrinsics(r, out.intrinsics);
          break;
        case "imgsrc":
          out.imageSource = (int) r.readLong();
          break;
        case "hwtype":
          out.hardwareType = (int) r.readLong();
          break;
        case "uirefresh":
          out.uiRefresh = (int) r.readLong();
          break;
        case "ignorent":
          out.ignoreNT = r.readLong() != 0;
          break;
        case "ntconnected":
          out.ntConnected = r.readLong() != 0;
          break;
        case "codepipeline":
          out.pipelineConfigurationOverrideActive = r.readLong() != 0;
          break;
        case "codepipelinestate":
          out.pipelineConfigurationOverrideState = parseOverrideState(r.readString());
          break;
        case "codemap":
          out.sharedMapActive = r.readLong() != 0;
          break;
        case "codemapstate":
          out.sharedMapState = parseSharedMapState(r.readString());
          break;
        default:
          r.skipValue();
          break;
      }
    }
  }

  private static PipelineConfigurationOverrideState parseOverrideState(String s) {
    switch (s) {
      case "off":
        return PipelineConfigurationOverrideState.OFF;
      case "active":
        return PipelineConfigurationOverrideState.ACTIVE;
      case "forcedOff":
        return PipelineConfigurationOverrideState.FORCED_OFF;
      case "noString":
        return PipelineConfigurationOverrideState.NO_STRING;
      case "parseError":
        return PipelineConfigurationOverrideState.PARSE_ERROR;
      default:
        return PipelineConfigurationOverrideState.UNKNOWN;
    }
  }

  private static SharedMapState parseSharedMapState(String s) {
    switch (s) {
      case "off":
        return SharedMapState.OFF;
      case "active":
        return SharedMapState.ACTIVE;
      case "parseError":
        return SharedMapState.PARSE_ERROR;
      default:
        return SharedMapState.UNKNOWN;
    }
  }

  private static RetroTarget[] decodeRetroTargets(MsgPackReader r) {
    int n = r.readArrayHeader();
    RetroTarget[] out = new RetroTarget[n];
    int count = 0;
    for (int i = 0; i < n; i++) {
      if (!r.nextIsMap()) {
        r.skipValue(); // not a target map, skip the element
        continue;
      }
      RetroTarget t = new RetroTarget();
      int fields = r.readMapHeader();
      for (int f = 0; f < fields; f++) {
        String key = r.readString();
        if (decodeCommonTargetKey(t, key, r)) {
          continue;
        }
        switch (key) {
          case "t6c_ts":
            t.cameraPoseTargetSpace = r.readPoseArray();
            break;
          case "t6t_cs":
            t.targetPoseCameraSpace = r.readPoseArray();
            break;
          case "t6t_rs":
            t.targetPoseRobotSpace = r.readPoseArray();
            break;
          case "t6r_ts":
            t.robotPoseTargetSpace = r.readPoseArray();
            break;
          case "t6r_fs":
            t.robotPoseFieldSpace = r.readPoseArray();
            break;
          default:
            r.skipValue();
            break;
        }
      }
      out[count++] = t;
    }
    return count == n ? out : Arrays.copyOf(out, count);
  }

  private static FiducialTarget[] decodeFiducialTargets(MsgPackReader r) {
    int n = r.readArrayHeader();
    FiducialTarget[] out = new FiducialTarget[n];
    int count = 0;
    for (int i = 0; i < n; i++) {
      if (!r.nextIsMap()) {
        r.skipValue(); // not a target map, skip the element
        continue;
      }
      FiducialTarget t = new FiducialTarget();
      int fields = r.readMapHeader();
      for (int f = 0; f < fields; f++) {
        String key = r.readString();
        if (decodeCommonTargetKey(t, key, r)) {
          continue;
        }
        switch (key) {
          case "fID":
            t.fiducialId = (int) r.readLong();
            break;
          case "fam":
            t.family = r.readString();
            break;
          case "skew":
            t.skew = r.readDoubleArray();
            break;
          case "ambig":
            t.ambiguity = r.readDouble();
            break;
          case "fielded":
            t.fielded = r.readLong() != 0;
            break;
          case "cnoise":
            t.cornerNoisePixels = r.readDouble();
            break;
          case "cnoise_n":
            t.cornerNoiseFrameCount = (int) r.readLong();
            break;
          case "tiltsig":
            t.tiltSigmaDegrees = r.readDouble();
            break;
          case "t6c_ts":
            t.cameraPoseTargetSpace = r.readPoseArray();
            break;
          case "t6t_cs":
            t.targetPoseCameraSpace = r.readPoseArray();
            break;
          case "t6t_rs":
            t.targetPoseRobotSpace = r.readPoseArray();
            break;
          case "t6r_ts":
            t.robotPoseTargetSpace = r.readPoseArray();
            break;
          case "t6r_fs":
            t.robotPoseFieldSpace = r.readPoseArray();
            break;
          case "t6r_fs_orb":
            t.robotPoseFieldSpaceMT2 = r.readPoseArray();
            break;
          default:
            r.skipValue();
            break;
        }
      }
      out[count++] = t;
    }
    return count == n ? out : Arrays.copyOf(out, count);
  }

  private static DetectorTarget[] decodeDetectorTargets(MsgPackReader r) {
    int n = r.readArrayHeader();
    DetectorTarget[] out = new DetectorTarget[n];
    int count = 0;
    for (int i = 0; i < n; i++) {
      if (!r.nextIsMap()) {
        r.skipValue(); // not a target map, skip the element
        continue;
      }
      DetectorTarget t = new DetectorTarget();
      int fields = r.readMapHeader();
      for (int f = 0; f < fields; f++) {
        String key = r.readString();
        if (decodeCommonTargetKey(t, key, r)) {
          continue;
        }
        switch (key) {
          case "classID":
            t.classId = (int) r.readLong();
            break;
          case "class":
            t.className = r.readString();
            break;
          case "conf":
            t.confidence = r.readDouble();
            break;
          case "tID":
            t.trackId = (int) r.readLong();
            break;
          default:
            r.skipValue();
            break;
        }
      }
      out[count++] = t;
    }
    return count == n ? out : Arrays.copyOf(out, count);
  }

  private static ClassifierTarget[] decodeClassifierTargets(MsgPackReader r) {
    int n = r.readArrayHeader();
    ClassifierTarget[] out = new ClassifierTarget[n];
    int count = 0;
    for (int i = 0; i < n; i++) {
      if (!r.nextIsMap()) {
        r.skipValue(); // not a target map, skip the element
        continue;
      }
      ClassifierTarget t = new ClassifierTarget();
      int fields = r.readMapHeader();
      for (int f = 0; f < fields; f++) {
        String key = r.readString();
        switch (key) {
          case "classID":
            t.classId = (int) r.readLong();
            break;
          case "class":
            t.className = r.readString();
            break;
          case "conf":
            t.confidence = r.readDouble();
            break;
          default:
            r.skipValue();
            break;
        }
      }
      out[count++] = t;
    }
    return count == n ? out : Arrays.copyOf(out, count);
  }

  private static BarcodeTarget[] decodeBarcodeTargets(MsgPackReader r) {
    int n = r.readArrayHeader();
    BarcodeTarget[] out = new BarcodeTarget[n];
    int count = 0;
    for (int i = 0; i < n; i++) {
      if (!r.nextIsMap()) {
        r.skipValue(); // not a target map, skip the element
        continue;
      }
      BarcodeTarget t = new BarcodeTarget();
      int fields = r.readMapHeader();
      for (int f = 0; f < fields; f++) {
        String key = r.readString();
        if (decodeCommonTargetKey(t, key, r)) {
          continue;
        }
        switch (key) {
          case "fam":
            t.family = r.readString();
            break;
          case "data":
            t.data = r.readString();
            break;
          default:
            r.skipValue();
            break;
        }
      }
      out[count++] = t;
    }
    return count == n ? out : Arrays.copyOf(out, count);
  }

  private static CounterTarget[] decodeCounterTargets(MsgPackReader r) {
    int n = r.readArrayHeader();
    CounterTarget[] out = new CounterTarget[n];
    int count = 0;
    for (int i = 0; i < n; i++) {
      if (!r.nextIsMap()) {
        r.skipValue(); // not a target map, skip the element
        continue;
      }
      CounterTarget t = new CounterTarget();
      int fields = r.readMapHeader();
      for (int f = 0; f < fields; f++) {
        String key = r.readString();
        switch (key) {
          case "classID":
            t.classId = (int) r.readLong();
            break;
          case "class":
            t.className = r.readString();
            break;
          case "count":
            t.count = (int) r.readLong();
            break;
          default:
            r.skipValue();
            break;
        }
      }
      out[count++] = t;
    }
    return count == n ? out : Arrays.copyOf(out, count);
  }

  private static OCRTarget[] decodeOCRTargets(MsgPackReader r) {
    int n = r.readArrayHeader();
    OCRTarget[] out = new OCRTarget[n];
    int count = 0;
    for (int i = 0; i < n; i++) {
      if (!r.nextIsMap()) {
        r.skipValue(); // not a target map, skip the element
        continue;
      }
      OCRTarget t = new OCRTarget();
      int fields = r.readMapHeader();
      for (int f = 0; f < fields; f++) {
        String key = r.readString();
        switch (key) {
          case "valid":
            t.valid = r.readLong() != 0;
            break;
          case "regionId":
            t.regionId = (int) r.readLong();
            break;
          case "text":
            t.text = r.readString();
            break;
          case "confidence":
            t.confidence = r.readDouble();
            break;
          case "numericValue":
            t.numericValue = r.readDouble();
            break;
          case "hasNumericValue":
            t.hasNumericValue = r.readLong() != 0;
            break;
          case "digitCount":
            t.digitCount = (int) r.readLong();
            break;
          case "unit":
            t.unit = r.readString();
            break;
          case "isCounter":
            t.isCounter = r.readLong() != 0;
            break;
          case "ratePerMin":
            t.ratePerMin = r.readDouble();
            break;
          case "alarmState":
            t.alarmState = (int) r.readLong();
            break;
          case "alarmString":
            t.alarmString = r.readString();
            break;
          case "bbox":
            t.boundingBox = r.readDoubleArray();
            break;
          case "processingTimeMs":
            t.processingTimeMillis = r.readDouble();
            break;
          default:
            r.skipValue();
            break;
        }
      }
      out[count++] = t;
    }
    return count == n ? out : Arrays.copyOf(out, count);
  }

  private static void decodeIMU(MsgPackReader r, IMUData imu) {
    int n = r.readMapHeader();
    for (int i = 0; i < n; i++) {
      String key = r.readString();
      switch (key) {
        case "quat":
          {
            double[] q = r.readDoubleArray();
            if (q.length >= 4) {
              imu.quaternion = q;
            }
            break;
          }
        case "yaw_offset":
          imu.yawOffsetDegrees = r.readDouble();
          break;
        // The "yaw" key carries the same fused yaw as data[0]. The array is the single source.
        case "data":
          {
            double[] d = r.readDoubleArray();
            if (d.length >= 10) {
              imu.robotYawDegrees = d[0];
              imu.rollDegrees = d[1];
              imu.pitchDegrees = d[2];
              imu.yawDegrees = d[3];
              imu.gyroXDegreesPerSecond = d[4];
              imu.gyroYDegreesPerSecond = d[5];
              imu.gyroZDegreesPerSecond = d[6];
              imu.accelX = d[7];
              imu.accelY = d[8];
              imu.accelZ = d[9];
            }
            break;
          }
        default:
          r.skipValue();
          break;
      }
    }
  }

  private static void decodeHardware(MsgPackReader r, HardwareData hw) {
    int n = r.readMapHeader();
    for (int i = 0; i < n; i++) {
      String key = r.readString();
      switch (key) {
        case "temp":
          hw.cpuTempCelsius = r.readDouble();
          break;
        case "cpu":
          hw.cpuUsagePercent = r.readDouble();
          break;
        case "ram":
          hw.ramUsagePercent = r.readDouble();
          break;
        case "fps":
          hw.fps = r.readDouble();
          break;
        case "dfree":
          hw.diskFreeMB = r.readLong();
          break;
        case "dtot":
          hw.diskTotalMB = r.readLong();
          break;
        case "cid":
          hw.cameraId = r.readString();
          break;
        case "hailo":
          {
            int m = r.readMapHeader();
            for (int j = 0; j < m; j++) {
              String hkey = r.readString();
              switch (hkey) {
                case "present":
                  hw.accelPresent = r.readLong() != 0;
                  break;
                case "type":
                  hw.accelType = r.readString();
                  break;
                case "temp":
                  hw.accelTempCelsius = r.readDouble();
                  break;
                case "power":
                  hw.accelPowerWatts = r.readDouble();
                  break;
                case "throttle":
                  hw.accelThrottling = r.readLong() != 0;
                  break;
                default:
                  r.skipValue();
                  break;
              }
            }
            break;
          }
        default:
          r.skipValue();
          break;
      }
    }
  }

  private static void decodeRewind(MsgPackReader r, RewindData rw) {
    int n = r.readMapHeader();
    for (int i = 0; i < n; i++) {
      String key = r.readString();
      switch (key) {
        case "enabled":
          rw.enabled = r.readLong() != 0;
          break;
        case "storedSeconds":
          rw.storedSeconds = r.readDouble();
          break;
        case "frameCount":
          rw.frameCount = r.readLong();
          break;
        case "bufferUsage":
          rw.bufferUsage = r.readDouble();
          break;
        case "flushing":
          rw.flushing = r.readLong() != 0;
          break;
        case "latpen":
          rw.latencyPenaltyMicros = (int) r.readLong();
          break;
        default:
          r.skipValue();
          break;
      }
    }
  }

  private static void decodeIntrinsics(MsgPackReader r, CameraIntrinsics intrinsics) {
    int n = r.readMapHeader();
    for (int i = 0; i < n; i++) {
      String key = r.readString();
      switch (key) {
        case "customcal":
          intrinsics.customCalibration = r.readLong() != 0;
          break;
        case "hfov":
          intrinsics.hfovDegrees = r.readDouble();
          break;
        case "vfov":
          intrinsics.vfovDegrees = r.readDouble();
          break;
        case "resw":
          intrinsics.resolutionWidthPixels = r.readDouble();
          break;
        case "resh":
          intrinsics.resolutionHeightPixels = r.readDouble();
          break;
        case "cameramatrix":
          intrinsics.cameraMatrix = r.readDoubleArray();
          break;
        case "distcoeffs":
          intrinsics.distortionCoefficients = r.readDoubleArray();
          break;
        default:
          r.skipValue();
          break;
      }
    }
  }

  private static void decodeBotOrientation(MsgPackReader r, RobotOrientationData bo) {
    int n = r.readMapHeader();
    for (int i = 0; i < n; i++) {
      String key = r.readString();
      switch (key) {
        case "imumode":
          bo.imuMode = IMUMode.fromNtValue((int) r.readLong());
          break;
        case "alpha":
          bo.alpha = r.readDouble();
          break;
        case "interpbotyaw":
          bo.interpolatedYawDegrees = r.readDouble();
          break;
        default:
          r.skipValue();
          break;
      }
    }
  }

  private static boolean decodeCommonTargetKey(
      LimelightTarget target, String key, MsgPackReader r) {
    switch (key) {
      case "tx":
        target.txDegrees = r.readDouble();
        return true;
      case "ty":
        target.tyDegrees = r.readDouble();
        return true;
      case "tx_nocross":
        target.txDegreesNoCrosshair = r.readDouble();
        return true;
      case "ty_nocross":
        target.tyDegreesNoCrosshair = r.readDouble();
        return true;
      case "txp":
        target.txPixels = r.readDouble();
        return true;
      case "typ":
        target.tyPixels = r.readDouble();
        return true;
      case "ta":
        target.targetAreaPercent = r.readDouble();
        return true;
      case "pts":
        target.corners = r.readPointArray();
        return true;
      default:
        return false;
    }
  }
}
