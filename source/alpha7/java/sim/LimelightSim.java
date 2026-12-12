// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

package com.limelightvision.sim;

import com.limelightvision.FieldMap;
import com.limelightvision.Limelight;
import com.limelightvision.PipelineConfiguration;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Random;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.IntegerArrayPublisher;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.NetworkTablesJNI;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.RawPublisher;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;

/**
 * A simulated Limelight camera for desktop simulation.
 *
 * <p>The sim is a fake camera on NetworkTables. It publishes real results envelopes to the camera's
 * {@code results_msgpack} topic. It reads the same control keys a camera reads. The {@link
 * Limelight} class decodes the envelopes unchanged and does not know it is talking to a simulation.
 *
 * <p>Only AprilTag pipelines are simulated. The sim projects the tags of the field map into the
 * camera image with the preset's calibration and reports the visible ones. MegaTag1 and MegaTag2
 * pose estimates are the true robot pose plus noise. The noise comes from the camera geometry. Any
 * other pipeline type behaves as a camera that sees nothing.
 *
 * <p>The field map, the camera pose in robot space, and any pipeline configuration override come
 * from what the robot code already published. The sim-specific inputs are the hardware preset, an
 * index-to-file mapping for teams that use indexed pipelines, and the true robot pose each loop:
 *
 * {@snippet :
 * // Robot code, identical in sim and on the robot
 * Limelight camera = new Limelight("limelight", cameraPoseRobotSpace);
 * Limelight.setSharedMap(FieldMap.fromDeployFolder("field"));
 *
 * // simulationInit
 * LimelightSim sim = new LimelightSim(camera, Hardware.LIMELIGHT_4);
 * sim.setPipeline(0, PipelineConfiguration.fromDeployFolder("aiming"));
 *
 * // simulationPeriodic
 * sim.update(drivetrainSim.getPose());
 * }
 *
 * <p>Use one instance per physical camera. Construct it only in simulation.
 */
public final class LimelightSim implements AutoCloseable {
  /** Root of the visualization topics: {@code limelight_sim/<name>/}. */
  public static final String VISUALIZATION_TABLE = "limelight_sim";

  private static final double TAG_HALF_SIZE_FALLBACK = 0.1651 / 2;

  /** Scales pixel noise over the edge asymmetry into ambiguity. Fit to typical camera reports. */
  private static final double AMBIGUITY_GAIN = 0.35;

  /** Ambiguity below which a single tag never flips. */
  private static final double FLIP_THRESHOLD = 0.2;

  /**
   * A tag's solution holds for this many frames before it is drawn again. Corner noise in real
   * video is correlated from frame to frame, so a flipped solution stays for a while instead of
   * flapping every frame.
   */
  private static final int FLIP_HOLD_MIN_FRAMES = 5;

  private static final int FLIP_HOLD_MAX_FRAMES = 25;

  /** Degrees of tx and ty noise per pixel of corner noise. Small: the center is well known. */
  private static final double ANGLE_NOISE_PER_PIXEL = 0.05;

  /** Range error is the difference of two noisy corner positions, so sqrt(2) pixel noise. */
  private static final double RANGE_GAIN = Math.sqrt(2);

  /** How much recent robot pose history to retain for latency-compensated frame capture. */
  private static final double POSE_HISTORY_WINDOW_SECONDS = 0.5;

  private static final int MAX_POSE_HISTORY = 100;

  private record PoseSample(double timeSeconds, Pose3d pose) {}

  private final String name;
  private final Hardware hardware;
  private final SimCamera cameraModel;
  private final NetworkTable table;
  private final NetworkTable sharedTable;
  private final RawPublisher resultsPublisher;
  private final IntegerPublisher protocolPublisher;

  /** JSON and MessagePack sizes of the last envelope. The sim has no JSON, so that size is 0. */
  private final DoubleArrayPublisher payloadsPublisher;

  /** 1 while a code pipeline override is applied, the way the camera reports it. */
  private final IntegerPublisher codePipelineEnabledPublisher;

  private final Map<Integer, SimPipeline> pipelines = new HashMap<>();

  /** Per tag: whether its solution is flipped, and the frame index at which to draw again. */
  private final Map<Integer, long[]> flipStates = new HashMap<>();

  private final Random random = new Random();
  private final List<PoseSample> poseHistory = new ArrayList<>();

  private SimFieldMap fieldMap;
  private SimFieldMap explicitFieldMap;
  private String lastSharedMapRaw = "";
  private boolean sharedMapActive;
  private String sharedMapState = "off";

  private String lastOverrideRaw = "";
  private SimPipeline cachedOverridePipeline;
  private boolean overrideParseError;
  private boolean overrideActive;
  private String overrideState = "off";

  private Pose3d cameraPoseRobotSpace;
  private double frameRate;
  private double maxRangeMeters = 8.0;
  private double maxViewAngleDegrees = 75.0;
  private double pixelNoiseSigma = 0.25;
  private static final double MT2_NOISE_FACTOR = 0.5;
  private double captureLatencyMinMs = 4;
  private double captureLatencyMaxMs = 8;
  private double targetingLatencyMinMs = 10;
  private double targetingLatencyMaxMs = 25;
  private double disconnectsPerSecond = 0;

  /** Wheel footprint for ground contact, meters. Zero means the robot stays flat on the floor. */
  private double wheelbaseMeters;

  private double trackWidthMeters;

  /** Last contact height of each wheel. The next ray starts a little above it. */
  private final double[] wheelHeights = new double[4];

  private double lastGroundX = Double.NaN;
  private double lastGroundY = Double.NaN;

  /** How far above the last contact a wheel's ray starts: about two inches, one step of climb. */
  private static final double WHEEL_RAY_START_METERS = 0.0508;

  /**
   * Ray start height on first contact or teleport; clears ramps while staying below overhead beams.
   */
  private static final double WHEEL_SPAWN_RAY_START_METERS = 0.35;

  private static final double TELEPORT_THRESHOLD_METERS = 0.25;

  private double reconnectSeconds = 2.0;
  private double disconnectedUntilSeconds = Double.NEGATIVE_INFINITY;
  private boolean visualization = true;
  private boolean warnedNoMap;
  private boolean warnedNoCameraPose;

  private long frameIndex;
  private double lastFrameSeconds = Double.NEGATIVE_INFINITY;
  private int[] visibleTagIds = new int[0];

  private StructPublisher<Pose3d> cameraPosePublisher;
  private StructArrayPublisher<Pose3d> visibleTagsPublisher;
  private IntegerArrayPublisher visibleTagIdsPublisher;
  private StructPublisher<Pose2d> robotPosePublisher;

  /** The true robot pose in 3D: height, roll, and pitch from ground contact, or flat. */
  private StructPublisher<Pose3d> robotPose3dPublisher;

  /**
   * Every tag in the map, so a dashboard can draw the map with the IDs. Sent when the map changes.
   */
  private StructArrayPublisher<Pose3d> mapTagsPublisher;

  private IntegerArrayPublisher mapTagIdsPublisher;
  private SimFieldMap publishedMap;

  /**
   * Creates a simulated camera for an existing {@link Limelight}. The camera name comes from the
   * object, so it is defined once.
   *
   * @param camera The camera object robot code uses
   * @param hardware The camera model to simulate
   */
  public LimelightSim(Limelight camera, Hardware hardware) {
    this(Objects.requireNonNull(camera, "camera").getName(), hardware);
  }

  /**
   * Creates a simulated camera by name, for tests that run without a {@link Limelight} object.
   *
   * @param name The camera's NetworkTables name
   * @param hardware The camera model to simulate
   */
  public LimelightSim(String name, Hardware hardware) {
    Objects.requireNonNull(hardware, "hardware");
    if (name == null || name.isEmpty()) {
      name = "limelight";
    }
    this.name = name;
    this.hardware = hardware;
    this.cameraModel = new SimCamera(hardware);
    this.frameRate = hardware.getFrameRate();
    NetworkTableInstance instance = NetworkTableInstance.getDefault();
    table = instance.getTable(name);
    sharedTable = instance.getTable("limelightshared");
    resultsPublisher =
        table.getRawTopic("results_msgpack").publish("msgpack", PubSubOption.SEND_ALL);
    protocolPublisher = table.getIntegerTopic("protover").publish();
    protocolPublisher.set(Limelight.SUPPORTED_PROTOCOL_VERSION);
    payloadsPublisher = table.getDoubleArrayTopic("payloads").publish();
    codePipelineEnabledPublisher = table.getIntegerTopic("getcodepipeline_enabled").publish();
  }

  /**
   * Sets the field map directly. Not needed when robot code publishes the shared map with {@link
   * Limelight#setSharedMap}, which the sim reads first. A map may carry a low poly field mesh as
   * {@code glbBase64}. It blocks the camera's view, so a tag behind a structure is hidden.
   *
   * @param map A valid field map
   * @return this, for chaining
   */
  public LimelightSim setFieldMap(FieldMap map) {
    if (map != null && map.isValid()) {
      SimFieldMap parsed = parseFieldMap(map.getContents(), "setFieldMap");
      if (parsed != null) {
        explicitFieldMap = parsed;
        if (!sharedMapActive) {
          fieldMap = parsed;
        }
      }
    }
    return this;
  }

  /**
   * Sets the camera pose in robot space. Not needed when robot code publishes it through the {@link
   * Limelight} constructor or {@link Limelight#setCameraPose_RobotSpaceOverride}, which the sim
   * reads first.
   *
   * @param pose Camera pose relative to the robot center, x forward, y left, z up
   * @return this, for chaining
   */
  public LimelightSim setCameraPose(Pose3d pose) {
    cameraPoseRobotSpace = pose;
    return this;
  }

  /**
   * Assigns a pipeline file to a pipeline index, so {@link Limelight#setPipelineIndex} selects it
   * in sim the way the web UI pipeline at that index would on the robot. Indices without an
   * assignment are AprilTag pipelines with no ID filter.
   *
   * @param index Pipeline index, 0-9
   * @param config The pipeline file. An invalid configuration clears the assignment
   * @return this, for chaining
   */
  public LimelightSim setPipeline(int index, PipelineConfiguration config) {
    if (config == null || !config.isValid()) {
      pipelines.remove(index);
    } else {
      pipelines.put(index, SimPipeline.parse(config.getContents()));
    }
    return this;
  }

  /**
   * Clears any pipeline assignment at the given index, returning it to the default AprilTag
   * pipeline.
   *
   * @param index Pipeline index, 0-9
   * @return this, for chaining
   */
  public LimelightSim clearPipeline(int index) {
    pipelines.remove(index);
    return this;
  }

  /**
   * Seeds the noise source so a run is repeatable.
   *
   * @param seed Random seed
   * @return this, for chaining
   */
  public LimelightSim withSeed(long seed) {
    random.setSeed(seed);
    return this;
  }

  /**
   * Sets how far the sim can see a tag.
   *
   * @param meters Maximum tag distance. Default 8
   * @return this, for chaining
   */
  public LimelightSim withMaxRange(double meters) {
    if (Double.isFinite(meters) && meters > 0) {
      maxRangeMeters = meters;
    }
    return this;
  }

  /**
   * Sets the steepest angle at which a tag is still detected.
   *
   * @param degrees Angle between the tag normal and the line to the camera. Default 75
   * @return this, for chaining
   */
  public LimelightSim withMaxViewAngle(double degrees) {
    if (Double.isFinite(degrees)) {
      maxViewAngleDegrees = Math.max(0, Math.min(90, degrees));
    }
    return this;
  }

  /**
   * Sets the corner detection noise in pixels. This is the one knob behind pose error and
   * ambiguity. Position error grows with distance divided by the focal length. Heading error and
   * ambiguity grow as a tag gets smaller in the image. Several tags average the error down.
   * MegaTag2 uses half this noise for position. Its heading comes from the published robot
   * orientation. Zero makes every estimate exact.
   *
   * @param pixels Standard deviation of a corner position in pixels. Default 0.25
   * @return this, for chaining
   */
  public LimelightSim withPixelNoise(double pixels) {
    if (Double.isFinite(pixels)) {
      pixelNoiseSigma = Math.max(0, pixels);
    }
    return this;
  }

  /**
   * Sets the latency ranges the sim reports.
   *
   * @param captureMinMs Minimum capture latency. Default 4
   * @param captureMaxMs Maximum capture latency. Default 8
   * @param targetingMinMs Minimum targeting latency. Default 10
   * @param targetingMaxMs Maximum targeting latency. Default 25
   * @return this, for chaining
   */
  public LimelightSim withLatency(
      double captureMinMs, double captureMaxMs, double targetingMinMs, double targetingMaxMs) {
    if (Double.isFinite(captureMinMs) && Double.isFinite(captureMaxMs)) {
      double lo = Math.max(0, Math.min(captureMinMs, captureMaxMs));
      double hi = Math.max(0, Math.max(captureMinMs, captureMaxMs));
      captureLatencyMinMs = lo;
      captureLatencyMaxMs = hi;
    }
    if (Double.isFinite(targetingMinMs) && Double.isFinite(targetingMaxMs)) {
      double lo = Math.max(0, Math.min(targetingMinMs, targetingMaxMs));
      double hi = Math.max(0, Math.max(targetingMinMs, targetingMaxMs));
      targetingLatencyMinMs = lo;
      targetingLatencyMaxMs = hi;
    }
    return this;
  }

  /**
   * Overrides the preset's frame rate.
   *
   * @param framesPerSecond Frames per second before throttling
   * @return this, for chaining
   */
  public LimelightSim withFrameRate(double framesPerSecond) {
    if (Double.isFinite(framesPerSecond) && framesPerSecond > 0) {
      frameRate = framesPerSecond;
    }
    return this;
  }

  /**
   * Simulates the camera dropping off the network. While disconnected, the sim publishes nothing,
   * so {@link Limelight#getStatus} reports {@code STALE} and then the camera comes back. Off by
   * default.
   *
   * @param disconnectsPerSecond Average number of disconnections per second, for example 0.01 for
   *     about one every 100 seconds
   * @param reconnectSeconds How long each disconnection lasts
   * @return this, for chaining
   */
  public LimelightSim withDisconnections(double disconnectsPerSecond, double reconnectSeconds) {
    if (Double.isFinite(disconnectsPerSecond)) {
      this.disconnectsPerSecond = Math.max(0, disconnectsPerSecond);
    }
    if (Double.isFinite(reconnectSeconds)) {
      this.reconnectSeconds = Math.max(0, reconnectSeconds);
    }
    return this;
  }

  /**
   * Enables or disables the visualization topics under {@code limelight_sim/<name>/}: the camera
   * pose in field space, the visible tag poses, and the true robot pose, for AdvantageScope and
   * Glass. Enabled by default.
   *
   * @param enabled True to publish
   * @return this, for chaining
   */
  public LimelightSim withVisualization(boolean enabled) {
    visualization = enabled;
    return this;
  }

  /**
   * Makes the robot follow the field mesh: on a bump or a ramp it rises and tilts the way a rigid
   * chassis does. The four wheels are placed from the footprint around the robot center. A ray down
   * at each wheel finds the surface, a plane through the four contact heights gives the chassis
   * height, roll, and pitch, and the camera rides that pose. Only {@link #update(Pose2d)} uses
   * this, since a Pose3d from the team's own physics already carries its tilt. Without a mesh in
   * the map the robot stays flat.
   *
   * @param wheelbaseMeters Distance between the front and rear wheel centers
   * @param trackWidthMeters Distance between the left and right wheel centers
   * @return this, for chaining
   */
  public LimelightSim withGroundContact(double wheelbaseMeters, double trackWidthMeters) {
    if (Double.isFinite(wheelbaseMeters)) {
      this.wheelbaseMeters = Math.max(0, wheelbaseMeters);
    }
    if (Double.isFinite(trackWidthMeters)) {
      this.trackWidthMeters = Math.max(0, trackWidthMeters);
    }
    return this;
  }

  /** The 3D pose of a robot standing on the mesh at a 2D pose, or the flat pose without a mesh. */
  private Pose3d groundContact(Pose2d robotPose) {
    if (wheelbaseMeters <= 0
        || trackWidthMeters <= 0
        || fieldMap == null
        || fieldMap.geometry.meshes.isEmpty()) {
      return new Pose3d(robotPose);
    }
    boolean resetRayStart =
        Double.isNaN(lastGroundX)
            || Math.hypot(robotPose.getX() - lastGroundX, robotPose.getY() - lastGroundY)
                > TELEPORT_THRESHOLD_METERS;
    lastGroundX = robotPose.getX();
    lastGroundY = robotPose.getY();
    Pose3d center = blueToCenter(new Pose3d(robotPose));
    double yaw = robotPose.getRotation().getRadians();
    double halfL = wheelbaseMeters / 2;
    double halfW = trackWidthMeters / 2;
    // Wheels in robot frame, then in the field, then their contact heights.
    double[][] wheels = {{halfL, halfW}, {halfL, -halfW}, {-halfL, halfW}, {-halfL, -halfW}};
    for (int i = 0; i < 4; i++) {
      double fx = center.getX() + wheels[i][0] * Math.cos(yaw) - wheels[i][1] * Math.sin(yaw);
      double fy = center.getY() + wheels[i][0] * Math.sin(yaw) + wheels[i][1] * Math.cos(yaw);
      double fromZ =
          resetRayStart ? WHEEL_SPAWN_RAY_START_METERS : wheelHeights[i] + WHEEL_RAY_START_METERS;
      wheelHeights[i] = fieldMap.geometry.groundHeight(fx, fy, fromZ);
    }
    // Least squares plane z = a x + b y + c over the four wheels in the robot frame. With the
    // wheels symmetric about the center, a and b fall out of the height differences.
    double a =
        (wheelHeights[0] + wheelHeights[1] - wheelHeights[2] - wheelHeights[3]) / (4 * halfL);
    double b =
        (wheelHeights[0] + wheelHeights[2] - wheelHeights[1] - wheelHeights[3]) / (4 * halfW);
    double c = (wheelHeights[0] + wheelHeights[1] + wheelHeights[2] + wheelHeights[3]) / 4;
    // Slope up toward +x is a nose-up pitch, which is negative pitch in WPILib. Slope up toward
    // +y rolls the robot to the right, which is positive roll.
    Rotation3d tilt = new Rotation3d(Math.atan(b), -Math.atan(a), 0);
    return new Pose3d(
        new Translation3d(robotPose.getX(), robotPose.getY(), c),
        tilt.rotateBy(new Rotation3d(0, 0, yaw)));
  }

  /**
   * Advances the simulation with the true robot pose. Call every simulation loop. A frame is
   * published when the frame period has elapsed.
   *
   * @param robotPose True robot pose in the blue-origin field frame
   */
  public void update(Pose2d robotPose) {
    Objects.requireNonNull(robotPose, "robotPose");
    refreshFieldMap();
    update(groundContact(robotPose));
  }

  /**
   * Advances the simulation with the true robot pose. Call every simulation loop. A frame is
   * published when the frame period has elapsed.
   *
   * @param robotPose True robot pose in the blue-origin field frame
   */
  public void update(Pose3d robotPose) {
    Objects.requireNonNull(robotPose, "robotPose");
    long nowTicks = NetworkTablesJNI.now();
    double nowSeconds = nowTicks / Limelight.NT_TICKS_PER_SECOND;
    if (nowSeconds < lastFrameSeconds) {
      lastFrameSeconds = Double.NEGATIVE_INFINITY;
      disconnectedUntilSeconds = Double.NEGATIVE_INFINITY;
      poseHistory.clear();
    }
    recordPoseSample(nowSeconds, robotPose);
    int throttle = (int) Math.max(0, table.getEntry("throttle_set").getDouble(0));
    double period = (throttle + 1) / Math.max(1.0, frameRate);
    if (nowSeconds - lastFrameSeconds < period) {
      return;
    }
    double dt = Double.isFinite(lastFrameSeconds) ? (nowSeconds - lastFrameSeconds) : period;
    lastFrameSeconds = nowSeconds;
    if (nowSeconds < disconnectedUntilSeconds) {
      return;
    }
    if (disconnectsPerSecond > 0
        && random.nextDouble() < 1.0 - Math.exp(-disconnectsPerSecond * dt)) {
      disconnectedUntilSeconds = nowSeconds + reconnectSeconds;
      return;
    }
    frameIndex++;

    refreshFieldMap();
    final Pose3d cameraRobot = currentCameraPose();
    final SimPipeline pipeline = currentPipeline();
    final int pipelineIndex =
        (int) Math.max(0, Math.min(9, table.getEntry("pipeline").getDouble(0)));

    Frame frame = new Frame();
    frame.captureLatencyMs = uniform(captureLatencyMinMs, captureLatencyMaxMs);
    frame.targetingLatencyMs = uniform(targetingLatencyMinMs, targetingLatencyMaxMs);
    double captureSeconds =
        nowSeconds - (frame.captureLatencyMs + frame.targetingLatencyMs) / 1000.0;
    frame.robotPoseBlue = samplePoseAt(captureSeconds, robotPose);
    frame.cameraPoseRobot = cameraRobot;
    frame.pipelineIndex = pipelineIndex;
    frame.pipelineType = pipeline.type;
    frame.sendCorners = pipeline.sendCorners;
    frame.crosshairs =
        new double[] {pipeline.crossAx, pipeline.crossAy, pipeline.crossBx, pipeline.crossBy};

    if (fieldMap != null && pipeline.isAprilTag()) {
      observe(frame, pipeline);
    }
    visibleTagIds = frame.visibleIds();

    if (visualization) {
      publishVisualization(frame);
    }
    byte[] envelope = encode(frame, nowSeconds);
    resultsPublisher.set(envelope, nowTicks);
    payloadsPublisher.set(new double[] {0, envelope.length});
    codePipelineEnabledPublisher.set(overrideActive ? 1 : 0);
    publishClassic(frame, pipeline);
  }

  private void recordPoseSample(double timeSeconds, Pose3d pose) {
    if (!poseHistory.isEmpty()
        && timeSeconds < poseHistory.get(poseHistory.size() - 1).timeSeconds) {
      poseHistory.clear();
    }
    poseHistory.add(new PoseSample(timeSeconds, pose));
    double cutoff = timeSeconds - POSE_HISTORY_WINDOW_SECONDS;
    while (poseHistory.size() > MAX_POSE_HISTORY
        || poseHistory.size() > 2 && poseHistory.get(1).timeSeconds < cutoff) {
      poseHistory.remove(0);
    }
  }

  private Pose3d samplePoseAt(double targetSeconds, Pose3d fallback) {
    if (poseHistory.isEmpty()) {
      return fallback;
    }
    if (targetSeconds <= poseHistory.get(0).timeSeconds) {
      return poseHistory.get(0).pose;
    }
    PoseSample newest = poseHistory.get(poseHistory.size() - 1);
    if (targetSeconds >= newest.timeSeconds) {
      return newest.pose;
    }
    for (int i = poseHistory.size() - 1; i > 0; i--) {
      PoseSample after = poseHistory.get(i);
      PoseSample before = poseHistory.get(i - 1);
      if (targetSeconds >= before.timeSeconds) {
        double span = after.timeSeconds - before.timeSeconds;
        if (span <= 1e-12) {
          return after.pose;
        }
        return before.pose.interpolate(after.pose, (targetSeconds - before.timeSeconds) / span);
      }
    }
    return fallback;
  }

  /**
   * Posts the plain NetworkTables values a real camera posts next to the envelope. tx and ty are
   * always posted, so the simplest consumers keep working. The rest of the classic set follows the
   * pipeline's {@code enable_classic_nt} flag, off by default, with the same keys and array layouts
   * as the camera.
   */
  private void publishClassic(Frame frame, SimPipeline pipeline) {
    Observation primary = primaryTarget(frame);
    table.getEntry("tx").setDouble(primary == null ? 0.0 : primary.tx);
    table.getEntry("ty").setDouble(primary == null ? 0.0 : primary.ty);
    if (!pipeline.classicNt) {
      return;
    }
    boolean valid = primary != null;
    final boolean hasTags = !frame.observations.isEmpty();
    int count = frame.observations.size();
    double tl = frame.targetingLatencyMs;
    double cl = frame.captureLatencyMs;
    double[] sides = primary == null ? new double[4] : sidesAndExtents(primary.corners);
    table.getEntry("tv").setDouble(valid ? 1 : 0);
    table.getEntry("tl").setDouble(tl);
    table.getEntry("cl").setDouble(cl);
    table.getEntry("txnc").setDouble(primary == null ? 0.0 : primary.txnc);
    table.getEntry("tync").setDouble(primary == null ? 0.0 : primary.tync);
    table.getEntry("tdist").setDouble(primary == null ? 0.0 : primary.poiDistance);
    table.getEntry("ta").setDouble(primary == null ? 0.0 : primary.area);
    table.getEntry("tid").setDouble(primary == null ? -1 : primary.tag.id());
    table
        .getEntry("t2d")
        .setDoubleArray(
            new double[] {
              valid ? 1 : 0,
              count,
              tl,
              cl,
              primary == null ? 0.0 : primary.tx,
              primary == null ? 0.0 : primary.ty,
              primary == null ? 0.0 : primary.txnc,
              primary == null ? 0.0 : primary.tync,
              primary == null ? 0.0 : primary.area,
              primary == null ? -1 : primary.tag.id(),
              -1,
              -1,
              sides[0],
              sides[1],
              sides[2],
              sides[3],
              0.0,
              primary == null ? 0.0 : primary.poiDistance
            });
    table.getEntry("getpipe").setDouble(frame.pipelineIndex);
    table.getEntry("getpipetype").setString(frame.pipelineType);
    table.getEntry("hw").setDoubleArray(new double[] {45.0, 30.0, 40.0, frameRate});
    table.getEntry("hb").setDouble(frameIndex);
    table.getEntry("tcclass").setString("");
    table.getEntry("tdclass").setString("");
    table.getEntry("tc").setDoubleArray(new double[3]);
    table.getEntry("crosshairs").setDoubleArray(frame.crosshairs);
    if (frame.sendCorners) {
      if (primary != null) {
        double[] flat = new double[8];
        for (int i = 0; i < 4; i++) {
          flat[2 * i] = primary.corners[i][0];
          flat[2 * i + 1] = primary.corners[i][1];
        }
        table.getEntry("tcornxy").setDoubleArray(flat);
      } else {
        table.getEntry("tcornxy").setDoubleArray(new double[0]);
      }
    }
    table.getEntry("json").setString("");
    table.getEntry("rawtargets").setDoubleArray(new double[0]);
    table.getEntry("rawdetections").setDoubleArray(new double[0]);
    double[] rawFiducials = rawFiducials(frame);
    table.getEntry("rawfiducials").setDoubleArray(rawFiducials);
    double[] stdDevs = new double[12];
    if (hasTags) {
      System.arraycopy(frame.mt1StdDevs, 0, stdDevs, 0, 6);
      System.arraycopy(frame.mt2StdDevs, 0, stdDevs, 6, 6);
    }
    table.getEntry("stddevs").setDoubleArray(stdDevs);
    double yawDegrees =
        hardware.hasImu() ? Math.toDegrees(frame.robotPoseBlue.getRotation().getZ()) : 0.0;
    table
        .getEntry("imu")
        .setDoubleArray(new double[] {yawDegrees, 0, 0, yawDegrees, 0, 0, 0, 0, 0, 9.81});
    table.getEntry("imu_yaw_offset").setDouble(0.0);
    Pose3d centerMt1 = hasTags ? blueToCenter(frame.mt1PoseBlue) : null;
    Pose3d centerMt2 = hasTags ? blueToCenter(frame.mt2PoseBlue) : null;
    table.getEntry("botpose").setDoubleArray(classicBotPose(frame, centerMt1, rawFiducials));
    table
        .getEntry("botpose_wpiblue")
        .setDoubleArray(classicBotPose(frame, hasTags ? frame.mt1PoseBlue : null, rawFiducials));
    table
        .getEntry("botpose_wpired")
        .setDoubleArray(
            classicBotPose(frame, hasTags ? blueToRed(frame.mt1PoseBlue) : null, rawFiducials));
    table.getEntry("botpose_orb").setDoubleArray(classicBotPose(frame, centerMt2, rawFiducials));
    table
        .getEntry("botpose_orb_wpiblue")
        .setDoubleArray(classicBotPose(frame, hasTags ? frame.mt2PoseBlue : null, rawFiducials));
    table
        .getEntry("botpose_orb_wpired")
        .setDoubleArray(
            classicBotPose(frame, hasTags ? blueToRed(frame.mt2PoseBlue) : null, rawFiducials));
    table
        .getEntry("camerapose_targetspace")
        .setDoubleArray(poseArray(primary == null ? null : primary.cameraTagEstimate));
    table
        .getEntry("targetpose_cameraspace")
        .setDoubleArray(poseArray(primary == null ? null : primary.tagCameraEstimate));
    table
        .getEntry("botpose_targetspace")
        .setDoubleArray(poseArray(primary == null ? null : primary.robotTagEstimate));
    table
        .getEntry("targetpose_robotspace")
        .setDoubleArray(poseArray(primary == null ? null : primary.tagRobotEstimate));
    table.getEntry("camerapose_robotspace").setDoubleArray(poseArray(frame.cameraPoseRobot));
  }

  /** Long side, short side, horizontal extent, and vertical extent of a target, in pixels. */
  private static double[] sidesAndExtents(double[][] c) {
    double minX = Double.MAX_VALUE;
    double maxX = -Double.MAX_VALUE;
    double minY = Double.MAX_VALUE;
    double maxY = -Double.MAX_VALUE;
    for (double[] p : c) {
      minX = Math.min(minX, p[0]);
      maxX = Math.max(maxX, p[0]);
      minY = Math.min(minY, p[1]);
      maxY = Math.max(maxY, p[1]);
    }
    double top = Math.hypot(c[3][0] - c[2][0], c[3][1] - c[2][1]);
    double left = Math.hypot(c[0][0] - c[3][0], c[0][1] - c[3][1]);
    return new double[] {Math.max(top, left), Math.min(top, left), maxX - minX, maxY - minY};
  }

  /** Seven values per tag: id, txnc, tync, ta, distance to camera, distance to robot, ambiguity. */
  private static double[] rawFiducials(Frame frame) {
    double[] out = new double[7 * frame.observations.size()];
    int i = 0;
    for (Observation o : frame.observations) {
      out[i++] = o.tag.id();
      out[i++] = o.txnc;
      out[i++] = o.tync;
      out[i++] = o.area;
      out[i++] = o.distance;
      out[i++] = o.tagRobot.getTranslation().getNorm();
      out[i++] = o.ambiguity;
    }
    return out;
  }

  /** The classic 11-value pose array plus the raw fiducials, the way the camera posts it. */
  private static double[] classicBotPose(Frame frame, Pose3d pose, double[] rawFiducials) {
    double[] out = new double[11 + rawFiducials.length];
    System.arraycopy(poseArray(pose), 0, out, 0, 6);
    out[6] = frame.captureLatencyMs + frame.targetingLatencyMs;
    out[7] = frame.observations.size();
    out[8] = frame.span;
    out[9] = frame.avgDistance;
    out[10] = frame.avgArea;
    System.arraycopy(rawFiducials, 0, out, 11, rawFiducials.length);
    return out;
  }

  /**
   * Returns the IDs of the tags visible in the most recent frame.
   *
   * @return Tag IDs, in map order
   */
  public int[] getVisibleTagIds() {
    return visibleTagIds.clone();
  }

  @Override
  public void close() {
    resultsPublisher.close();
    protocolPublisher.close();
    payloadsPublisher.close();
    codePipelineEnabledPublisher.close();
    if (cameraPosePublisher != null) {
      cameraPosePublisher.close();
      visibleTagsPublisher.close();
      visibleTagIdsPublisher.close();
      robotPosePublisher.close();
      robotPose3dPublisher.close();
      mapTagsPublisher.close();
      mapTagIdsPublisher.close();
    }
  }

  // ---- inputs from NetworkTables ------------------------------------------------------------

  private void refreshFieldMap() {
    String shared = sharedTable.getEntry("map_set").getString("");
    if (!shared.isEmpty()) {
      if (!shared.equals(lastSharedMapRaw)) {
        lastSharedMapRaw = shared;
        SimFieldMap parsed = parseFieldMap(shared, "shared map");
        if (parsed != null) {
          fieldMap = parsed;
          sharedMapActive = true;
          sharedMapState = "active";
        } else {
          sharedMapActive = false;
          sharedMapState = "parseError";
        }
      }
      return;
    }
    if (!lastSharedMapRaw.isEmpty()) {
      lastSharedMapRaw = "";
      sharedMapActive = false;
      sharedMapState = "off";
      fieldMap = explicitFieldMap;
    }
    if (fieldMap == null && !warnedNoMap) {
      warnedNoMap = true;
      DriverStationErrors.reportWarning(
          "LimelightSim - "
              + name
              + ": no field map. Publish one with Limelight.setSharedMap or call setFieldMap. "
              + "The sim will see no tags until then.",
          false);
    }
  }

  private SimFieldMap parseFieldMap(String contents, String source) {
    try {
      SimFieldMap parsed = SimFieldMap.parse(contents);
      List<String> problems = new ArrayList<>(parsed.geometry.warnings);
      problems.addAll(parsed.geometry.tagsHiddenByMeshes(parsed));
      for (String problem : problems) {
        DriverStationErrors.reportWarning(
            "LimelightSim - " + name + ": field mesh in the " + source + ": " + problem, false);
      }
      return parsed;
    } catch (IllegalArgumentException ex) {
      DriverStationErrors.reportWarning(
          "LimelightSim - " + name + ": could not parse the " + source + ": " + ex.getMessage(),
          false);
      return null;
    }
  }

  private Pose3d currentCameraPose() {
    double[] published = table.getEntry("camerapose_robotspace_set").getDoubleArray(new double[0]);
    boolean allZero = true;
    for (double v : published) {
      allZero &= v == 0;
    }
    if (published.length >= 6 && !allZero) {
      return new Pose3d(
          new Translation3d(published[0], published[1], published[2]),
          new Rotation3d(
              Math.toRadians(published[3]),
              Math.toRadians(published[4]),
              Math.toRadians(published[5])));
    }
    if (cameraPoseRobotSpace != null) {
      return cameraPoseRobotSpace;
    }
    if (!warnedNoCameraPose) {
      warnedNoCameraPose = true;
      DriverStationErrors.reportWarning(
          "LimelightSim - "
              + name
              + ": no camera pose. Pass one to the Limelight constructor or call setCameraPose. "
              + "Using the robot center.",
          false);
    }
    return new Pose3d();
  }

  private SimPipeline currentPipeline() {
    boolean enabled = table.getEntry("codepipeline_enable_set").getInteger(0) != 0;
    if (enabled) {
      String override = table.getEntry("codepipeline_set").getString("");
      if (override.isEmpty()) {
        overrideActive = false;
        overrideState = "noString";
      } else {
        if (!override.equals(lastOverrideRaw)) {
          lastOverrideRaw = override;
          cachedOverridePipeline = SimPipeline.tryParse(override);
          overrideParseError = cachedOverridePipeline == null;
        }
        if (overrideParseError) {
          overrideActive = false;
          overrideState = "parseError";
        } else {
          overrideActive = true;
          overrideState = "active";
          return cachedOverridePipeline;
        }
      }
    } else {
      overrideActive = false;
      overrideState = "off";
    }
    int index = (int) Math.max(0, Math.min(9, table.getEntry("pipeline").getDouble(0)));
    return pipelines.getOrDefault(index, SimPipeline.defaultAprilTag());
  }

  private double[] publishedRobotOrientation() {
    boolean ignoreShared = table.getEntry("robot_orientation_ignoreshared_set").getInteger(0) != 0;
    double[] own = table.getEntry("robot_orientation_set").getDoubleArray(new double[0]);
    if (ignoreShared) {
      return own;
    }
    double[] shared = sharedTable.getEntry("robot_orientation_set").getDoubleArray(new double[0]);
    return shared.length > 0 ? shared : own;
  }

  // ---- the device model -----------------------------------------------------------------------

  /** Everything the sim decided about one frame. */
  private static final class Frame {
    Pose3d robotPoseBlue;
    Pose3d cameraPoseRobot;
    int pipelineIndex;
    String pipelineType;
    boolean sendCorners;

    /** Crosshair A and B in normalized image coordinates: ax, ay, bx, by. */
    double[] crosshairs = new double[4];

    double captureLatencyMs;
    double targetingLatencyMs;
    boolean priorityMissing;
    final List<Observation> observations = new ArrayList<>();
    Pose3d mt1PoseBlue;
    Pose3d mt2PoseBlue;
    double[] mt1StdDevs = new double[6];
    double[] mt2StdDevs = new double[6];
    double avgDistance;
    double avgArea;
    double span;

    int[] visibleIds() {
      int[] ids = new int[observations.size()];
      for (int i = 0; i < ids.length; i++) {
        ids[i] = observations.get(i).tag.id();
      }
      return ids;
    }
  }

  /** One visible tag. */
  static final class Observation {
    SimFieldMap.Tag tag;
    Pose3d tagCamera;
    Pose3d tagRobot;
    Pose3d robotFieldMt1;
    Pose3d robotFieldMt2;
    double[][] corners;
    double tx;
    double ty;
    double txnc;
    double tync;
    double area;
    double distance;
    double ambiguity;

    /** Mean side length of the projected tag in pixels. */
    double sizePixels;

    /** Point of interest in the tag frame: forward, left, up. Zero when none applies. */
    Translation3d poiTag = new Translation3d();

    /** Distance from the camera to the point of interest. This is what tdist reports. */
    double poiDistance;

    /** True when this tag's own pose resolved to the mirrored solution this frame. */
    boolean flipped;

    /** The tag pose the camera would report: truth plus noise, or the mirrored solution. */
    Pose3d tagCameraEstimate;

    Pose3d cameraTagEstimate;
    Pose3d tagRobotEstimate;
    Pose3d robotTagEstimate;
  }

  private void observe(Frame frame, SimPipeline pipeline) {
    Pose3d robotCenter = blueToCenter(frame.robotPoseBlue);
    Pose3d cameraCenter =
        robotCenter.transformBy(
            new Transform3d(
                frame.cameraPoseRobot.getTranslation(), frame.cameraPoseRobot.getRotation()));
    final Transform3d robotToCamera =
        new Transform3d(
            frame.cameraPoseRobot.getTranslation(), frame.cameraPoseRobot.getRotation());
    double[] idFilterOverride =
        table.getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]);
    double[] poiOverride = table.getEntry("fiducial_offset_set").getDoubleArray(new double[0]);
    double[][] cropQuad = cropQuad(pipeline);

    for (SimFieldMap.Tag tag : fieldMap.tags) {
      boolean allowed =
          idFilterOverride.length > 0
              ? allowedByOverride(idFilterOverride, tag.id())
              : pipeline.allowsId(tag.id());
      if (!allowed) {
        continue;
      }
      Pose3d tagCamera = tag.poseFieldCenter().relativeTo(cameraCenter);
      double distance = tagCamera.getTranslation().getNorm();
      if (tagCamera.getX() <= 0.05 || distance > maxRangeMeters) {
        continue;
      }
      // View angle: between the tag normal (+x in tag space) and the line from the tag to the
      // camera.
      Translation3d normal =
          new Translation3d(1, 0, 0).rotateBy(tag.poseFieldCenter().getRotation());
      Translation3d toCamera =
          cameraCenter.getTranslation().minus(tag.poseFieldCenter().getTranslation());
      double cosine =
          (normal.getX() * toCamera.getX()
                  + normal.getY() * toCamera.getY()
                  + normal.getZ() * toCamera.getZ())
              / toCamera.getNorm();
      double viewAngle = Math.toDegrees(Math.acos(Math.max(-1, Math.min(1, cosine))));
      if (cosine <= 0 || viewAngle > maxViewAngleDegrees) {
        continue;
      }
      double half = tag.sizeMeters() > 0 ? tag.sizeMeters() / 2 : TAG_HALF_SIZE_FALLBACK;
      Translation3d[] worldCorners = SimFieldGeometry.tagCorners(tag, half);
      if (blockedByStructures(cameraCenter, worldCorners)) {
        continue;
      }
      double[][] corners = new double[4][];
      boolean visible = true;
      for (int i = 0; i < 4 && visible; i++) {
        Pose3d cornerField = new Pose3d(worldCorners[i], new Rotation3d());
        double[] pixel = cameraModel.project(cornerField.relativeTo(cameraCenter).getTranslation());
        // An empty pixel means the corner is behind the image plane. The whole tag must sit inside
        // the image and inside the crop region, which may be a keystoned quad.
        visible =
            pixel.length == 2
                && cameraModel.inside(pixel, -1, 1, -1, 1)
                && insideQuad(pixel, cropQuad);
        corners[i] = pixel;
      }
      if (!visible) {
        continue;
      }
      Observation o = new Observation();
      o.tag = tag;
      o.tagCamera = tagCamera;
      o.tagRobot = tag.poseFieldCenter().relativeTo(robotCenter);
      o.corners = corners;
      o.distance = distance;
      // tx, ty, and tdist point at the point of interest, which is the tag center unless a
      // pipeline, robot code, or the map moved it.
      o.poiTag = pointOfInterest(pipeline, tag, poiOverride);
      Translation3d poiCamera =
          tagCamera.getTranslation().plus(o.poiTag.rotateBy(tagCamera.getRotation()));
      o.poiDistance = poiCamera.getNorm();
      // Angles are truth plus a little noise. The target center is well known in the image. tx
      // and ty are measured from the crosshair. txnc and tync are measured from the optical center.
      o.txnc = cameraModel.txDegrees(poiCamera) + gaussian(ANGLE_NOISE_PER_PIXEL * pixelNoiseSigma);
      o.tync = cameraModel.tyDegrees(poiCamera) + gaussian(ANGLE_NOISE_PER_PIXEL * pixelNoiseSigma);
      o.area = cameraModel.areaPercent(corners);
      double[] crossDegrees = crosshairOffsetDegrees(pipeline, o.area / 100.0);
      o.tx = o.txnc - crossDegrees[0];
      o.ty = o.tync - crossDegrees[1];
      o.sizePixels = meanSidePixels(corners);
      frame.observations.add(o);
    }
    if (frame.observations.isEmpty()) {
      return;
    }
    sortTargets(frame, pipeline.sortMode);
    estimatePoses(frame, robotCenter, robotToCamera);
  }

  /**
   * Orders the targets the way the camera does. The first one provides tx, ty, and tdist. The
   * pipeline's sort mode decides the order, and a priority ID from robot code moves that tag to the
   * front (or clears the primary target when that tag is not in view).
   */
  private void sortTargets(Frame frame, int sortMode) {
    List<Observation> targets = frame.observations;
    Comparator<Observation> order =
        switch (sortMode) {
          case 1 -> Comparator.comparingDouble((Observation o) -> o.area);
          case 2 -> Comparator.comparingDouble((Observation o) -> -o.ty);
          case 3 -> Comparator.comparingDouble((Observation o) -> o.ty);
          case 4 -> Comparator.comparingDouble((Observation o) -> -o.tx);
          case 5 -> Comparator.comparingDouble((Observation o) -> o.tx);
          case 6 -> Comparator.comparingDouble((Observation o) -> Math.hypot(o.tx, o.ty));
          default -> Comparator.comparingDouble((Observation o) -> -o.area);
        };
    targets.sort(order);
    int priorityId = (int) table.getEntry("priorityid").getDouble(-1);
    if (priorityId >= 0) {
      boolean found = false;
      for (int i = 0; i < targets.size(); i++) {
        if (targets.get(i).tag.id() == priorityId) {
          Observation priority = targets.remove(i);
          targets.add(0, priority);
          found = true;
          break;
        }
      }
      frame.priorityMissing = !found;
    }
  }

  /**
   * The crop region as a quad in full-resolution pixels, the way the camera builds it. The
   * rectangle comes from the pipeline, or from the robot's {@code crop} override when that is not
   * all zeros. Each pair is sorted and clamped to -1 to 1. Keystone then shrinks one edge: the
   * pipeline's values first, else the robot's {@code keystone_set}.
   */
  private double[][] cropQuad(SimPipeline pipeline) {
    double xMin = clampUnit(Math.min(pipeline.cropXMin, pipeline.cropXMax));
    double xMax = clampUnit(Math.max(pipeline.cropXMin, pipeline.cropXMax));
    double yMin = clampUnit(Math.min(pipeline.cropYMin, pipeline.cropYMax));
    double yMax = clampUnit(Math.max(pipeline.cropYMin, pipeline.cropYMax));
    double[] crop = table.getEntry("crop").getDoubleArray(new double[0]);
    if (crop.length >= 4 && !isZero(crop)) {
      xMin = clampUnit(Math.min(crop[0], crop[1]));
      xMax = clampUnit(Math.max(crop[0], crop[1]));
      yMin = clampUnit(Math.min(crop[2], crop[3]));
      yMax = clampUnit(Math.max(crop[2], crop[3]));
    }
    double perspectiveH = pipeline.perspectiveH;
    double perspectiveV = pipeline.perspectiveV;
    if (perspectiveH == 0 && perspectiveV == 0) {
      double[] keystone = table.getEntry("keystone_set").getDoubleArray(new double[0]);
      if (keystone.length == 2 && !isZero(keystone)) {
        perspectiveH = keystone[0];
        perspectiveV = keystone[1];
      }
    }
    perspectiveH = Math.max(-0.95, Math.min(0.95, perspectiveH));
    perspectiveV = Math.max(-0.95, Math.min(0.95, perspectiveV));

    // Normalized (-1 to 1, y up) to pixels (origin top-left). y flips.
    double left = (xMin + 1) / 2 * cameraModel.width;
    double right = (xMax + 1) / 2 * cameraModel.width;
    double top = (1 - (yMax + 1) / 2) * cameraModel.height;
    double bottom = (1 - (yMin + 1) / 2) * cameraModel.height;
    double w = right - left;
    double h = bottom - top;
    double[][] quad = {{left, top}, {right, top}, {right, bottom}, {left, bottom}};
    if (perspectiveH > 0.001) {
      quad[1][1] += perspectiveH * h * 0.5;
      quad[2][1] -= perspectiveH * h * 0.5;
    } else if (perspectiveH < -0.001) {
      quad[0][1] += -perspectiveH * h * 0.5;
      quad[3][1] -= -perspectiveH * h * 0.5;
    }
    if (perspectiveV > 0.001) {
      quad[3][0] += perspectiveV * w * 0.5;
      quad[2][0] -= perspectiveV * w * 0.5;
    } else if (perspectiveV < -0.001) {
      quad[0][0] += -perspectiveV * w * 0.5;
      quad[1][0] -= -perspectiveV * w * 0.5;
    }
    return quad;
  }

  private static double clampUnit(double value) {
    return Math.max(-1, Math.min(1, value));
  }

  /** True when the point is inside the convex quad given in clockwise image order. */
  private static boolean insideQuad(double[] p, double[][] quad) {
    for (int i = 0; i < 4; i++) {
      double[] a = quad[i];
      double[] b = quad[(i + 1) % 4];
      double cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
      if (cross < 0) {
        return false;
      }
    }
    return true;
  }

  /**
   * The angle offset of the crosshair from the image center, in degrees, for a target of the given
   * normalized area. A crosshair at zero gives zero, so tx equals txnc until a pipeline moves it.
   * The crosshair position goes through the preset's calibration like a target does.
   */
  private double[] crosshairOffsetDegrees(SimPipeline pipeline, double normalizedArea) {
    double[] cross = pipeline.crosshair(normalizedArea);
    if (cross[0] == 0 && cross[1] == 0) {
      return new double[2];
    }
    double[] crossPixel = cameraModel.normalizedToPixel(cross[0], cross[1]);
    double[] centerPixel = cameraModel.normalizedToPixel(0, 0);
    double[] atCross = cameraModel.pixelToDegrees(crossPixel[0], crossPixel[1]);
    double[] atCenter = cameraModel.pixelToDegrees(centerPixel[0], centerPixel[1]);
    return new double[] {atCross[0] - atCenter[0], atCross[1] - atCenter[1]};
  }

  /**
   * True when a field structure sits between the camera and any corner of the tag. A blocked tag is
   * not detected.
   */
  private boolean blockedByStructures(Pose3d cameraCenter, Translation3d[] worldCorners) {
    if (fieldMap.geometry.meshes.isEmpty()) {
      return false;
    }
    for (Translation3d corner : worldCorners) {
      if (fieldMap.geometry.blocks(cameraCenter.getTranslation(), corner)) {
        return true;
      }
    }
    return false;
  }

  /**
   * The point of interest for one tag, in the tag frame. The camera checks three sources in order
   * and takes the first that is not zero: the pipeline, the robot code override, and the map entry
   * for the tag when the pipeline enables map points.
   */
  private static Translation3d pointOfInterest(
      SimPipeline pipeline, SimFieldMap.Tag tag, double[] override) {
    if (!isZero(pipeline.poi)) {
      return new Translation3d(pipeline.poi[0], pipeline.poi[1], pipeline.poi[2]);
    }
    if (override.length == 3 && !isZero(override)) {
      return new Translation3d(override[0], override[1], override[2]);
    }
    if (pipeline.useMapPoi && tag.poi().length == 3) {
      return new Translation3d(tag.poi()[0], tag.poi()[1], tag.poi()[2]);
    }
    return new Translation3d();
  }

  private static boolean isZero(double[] values) {
    for (double v : values) {
      if (v != 0) {
        return false;
      }
    }
    return true;
  }

  private void estimatePoses(Frame frame, Pose3d robotCenter, Transform3d robotToCamera) {
    int count = frame.observations.size();
    double sumDistance = 0;
    double sumArea = 0;
    for (Observation o : frame.observations) {
      sumDistance += o.distance;
      sumArea += o.area;
    }
    frame.avgDistance = sumDistance / count;
    frame.avgArea = sumArea / count;
    frame.span = 0;
    for (Observation a : frame.observations) {
      for (Observation b : frame.observations) {
        frame.span =
            Math.max(
                frame.span,
                a.tag
                    .poseFieldCenter()
                    .getTranslation()
                    .getDistance(b.tag.poseFieldCenter().getTranslation()));
      }
    }
    // Per-tag error from pixel noise through the camera geometry. One pixel of corner error is an
    // angle of (pixels / focal length). At the tag distance that angle is a lateral offset. Range
    // and heading errors depend on the tag's size in pixels. A smaller tag constrains them less.
    // Several tags average the error down by the square root of the count, the same way the
    // camera reports its own standard deviations.
    double focal = cameraModel.focalLengthPixels();
    double sumXy = 0;
    double sumYaw = 0;
    for (Observation o : frame.observations) {
      double angular = pixelNoiseSigma / focal;
      double lateral = o.distance * angular;
      double range = RANGE_GAIN * o.distance * pixelNoiseSigma / Math.max(1.0, o.sizePixels);
      double yaw = 2.0 * pixelNoiseSigma / Math.max(1.0, o.sizePixels);
      sumXy += Math.hypot(lateral, range) / Math.sqrt(2);
      sumYaw += yaw;
      o.ambiguity = ambiguityOf(o);
      // Each tag has its own single-tag solution. An ambiguous one sometimes comes out mirrored.
      // That solution is what the per-tag poses show.
      o.flipped = flipState(o);
      Pose3d base = o.flipped ? mirroredTagCamera(o) : o.tagCamera;
      // Roll is fixed by the corner positions in the image, so it is the best known angle. The
      // two lean angles depend on foreshortening and are noisier.
      double roll = pixelNoiseSigma / Math.max(1.0, o.sizePixels);
      o.tagCameraEstimate =
          new Pose3d(
              base.getTranslation()
                  .plus(new Translation3d(gaussian(range), gaussian(lateral), gaussian(lateral))),
              base.getRotation()
                  .rotateBy(new Rotation3d(gaussian(roll), gaussian(yaw), gaussian(yaw))));
      o.cameraTagEstimate = new Pose3d().relativeTo(o.tagCameraEstimate);
      o.tagRobotEstimate =
          new Pose3d(robotToCamera.getTranslation(), robotToCamera.getRotation())
              .transformBy(
                  new Transform3d(
                      o.tagCameraEstimate.getTranslation(), o.tagCameraEstimate.getRotation()));
      o.robotTagEstimate = new Pose3d().relativeTo(o.tagRobotEstimate);
      // t6r_fs is each tag's own solution: the tag's map pose seen through that tag's estimate.
      o.robotFieldMt1 =
          o.tag
              .poseFieldCenter()
              .transformBy(
                  new Transform3d(
                          o.tagRobotEstimate.getTranslation(), o.tagRobotEstimate.getRotation())
                      .inverse());
    }
    double rootCount = Math.sqrt(count);
    double mt1Xy = sumXy / count / rootCount;
    double mt1Yaw = Math.toDegrees(sumYaw / count / rootCount);
    double mt2Xy = mt1Xy * MT2_NOISE_FACTOR;
    frame.mt1StdDevs = new double[] {mt1Xy, mt1Xy, mt1Xy / 2, mt1Yaw / 2, mt1Yaw / 2, mt1Yaw};
    frame.mt2StdDevs = new double[] {mt2Xy, mt2Xy, mt2Xy / 2, 0.1, 0.1, 0.1};

    // With one tag, MT1 is that tag's own estimate (including flip and noise). Several tags
    // resolve the ambiguity, so MT1 averages around truth.
    Pose3d mt1Center =
        count == 1 ? frame.observations.get(0).robotFieldMt1 : noisy(robotCenter, mt1Xy, mt1Yaw);
    // MegaTag2 trusts the orientation robot code published. Each tag is placed where the camera
    // saw it in robot space, and that vector is turned into the field by the published rotation.
    // With the true orientation the robot lands on truth. With a wrong yaw the estimate swings
    // around the tags by the yaw error, farther for farther tags. The position is the mean over
    // the tags, plus noise.
    double[] orient = publishedRobotOrientation();
    double publishedYaw = orient.length > 0 ? orient[0] : 0.0;
    double publishedPitch = orient.length > 2 ? orient[2] : 0.0;
    double publishedRoll = orient.length > 4 ? orient[4] : 0.0;
    Rotation3d publishedRotation =
        new Rotation3d(
            Math.toRadians(publishedRoll),
            Math.toRadians(publishedPitch),
            Math.toRadians(publishedYaw));
    Translation3d mt2Sum = new Translation3d();
    for (Observation o : frame.observations) {
      Translation3d tagFromRobot = o.tagRobot.getTranslation().rotateBy(publishedRotation);
      Translation3d tagRobotPos = o.tag.poseFieldCenter().getTranslation().minus(tagFromRobot);
      o.robotFieldMt2 =
          new Pose3d(
              new Translation3d(
                  tagRobotPos.getX(), tagRobotPos.getY(), robotCenter.getTranslation().getZ()),
              publishedRotation);
      mt2Sum = mt2Sum.plus(tagRobotPos);
    }
    Translation3d mt2Position =
        new Translation3d(
            mt2Sum.getX() / count, mt2Sum.getY() / count, robotCenter.getTranslation().getZ());
    Pose3d mt2Center =
        new Pose3d(
            noisy(new Pose3d(mt2Position, publishedRotation), mt2Xy, 0).getTranslation(),
            publishedRotation);
    frame.mt1PoseBlue = centerToBlue(mt1Center);
    frame.mt2PoseBlue = centerToBlue(mt2Center);
  }

  /**
   * Whether this tag's solution is flipped this frame. The decision is drawn from the flip
   * probability and then held for a random number of frames.
   */
  private boolean flipState(Observation o) {
    long[] state = flipStates.get(o.tag.id());
    if (state == null || frameIndex >= state[1]) {
      boolean flipped = random.nextDouble() < flipProbability(o.ambiguity);
      long hold =
          FLIP_HOLD_MIN_FRAMES + random.nextInt(FLIP_HOLD_MAX_FRAMES - FLIP_HOLD_MIN_FRAMES + 1);
      state = new long[] {flipped ? 1 : 0, frameIndex + hold};
      flipStates.put(o.tag.id(), state);
    }
    return state[0] == 1;
  }

  /**
   * Pose ambiguity of one tag, 0 to 1. A square tag has two possible poses. They differ by how much
   * the far edge of the tag looks shorter than the near edge. The sim measures that directly from
   * the projected corners: the left edge against the right edge for a tilt about the vertical axis,
   * and the top edge against the bottom edge for a tilt about the horizontal axis. When the pixel
   * noise is about as large as those differences, the tag is ambiguous. A small tag seen head-on is
   * the worst case. A large tag seen at an angle is not ambiguous.
   */
  private double ambiguityOf(Observation o) {
    if (pixelNoiseSigma <= 0) {
      return 0;
    }
    double cue = edgeAsymmetryPixels(o.corners);
    return Math.min(1.0, AMBIGUITY_GAIN * pixelNoiseSigma / Math.max(cue, 1e-6));
  }

  /** Difference in length between opposite edges of the projected tag, in pixels. */
  private static double edgeAsymmetryPixels(double[][] c) {
    double top = Math.hypot(c[3][0] - c[2][0], c[3][1] - c[2][1]);
    double bottom = Math.hypot(c[0][0] - c[1][0], c[0][1] - c[1][1]);
    double left = Math.hypot(c[0][0] - c[3][0], c[0][1] - c[3][1]);
    double right = Math.hypot(c[1][0] - c[2][0], c[1][1] - c[2][1]);
    return Math.abs(top - bottom) + Math.abs(left - right);
  }

  /** Probability that a single ambiguous tag resolves to the mirrored pose. */
  private static double flipProbability(double ambiguity) {
    if (ambiguity <= FLIP_THRESHOLD) {
      return 0;
    }
    return 0.5 * (ambiguity - FLIP_THRESHOLD) / (1.0 - FLIP_THRESHOLD);
  }

  private static double meanSidePixels(double[][] corners) {
    double sum = 0;
    for (int i = 0; i < corners.length; i++) {
      double[] a = corners[i];
      double[] b = corners[(i + 1) % corners.length];
      sum += Math.hypot(a[0] - b[0], a[1] - b[1]);
    }
    return sum / corners.length;
  }

  private Pose3d noisy(Pose3d pose, double xySigma, double yawSigmaDegrees) {
    return new Pose3d(
        pose.getTranslation()
            .plus(new Translation3d(gaussian(xySigma), gaussian(xySigma), gaussian(xySigma / 2))),
        pose.getRotation()
            .rotateBy(new Rotation3d(0, 0, Math.toRadians(gaussian(yawSigmaDegrees)))));
  }

  /**
   * The other solution of an ambiguous tag. Both solutions put the tag center on the same line of
   * sight and keep the tag's up direction. They differ in the lean of the tag away from head-on:
   * one leans one way, the other leans the other way. So the mirrored pose keeps the translation,
   * builds a head-on reference that faces the camera with the tag's own up, and reverses the lean
   * relative to that reference.
   */
  static Pose3d mirroredTagCamera(Observation o) {
    Translation3d t = o.tagCamera.getTranslation();
    Translation3d x = t.times(-1.0 / t.getNorm());
    Translation3d up = new Translation3d(0, 0, 1).rotateBy(o.tagCamera.getRotation());
    double along = up.getX() * x.getX() + up.getY() * x.getY() + up.getZ() * x.getZ();
    Translation3d z = up.minus(x.times(along));
    if (z.getNorm() < 1e-6) {
      z = new Translation3d(0, 0, 1).minus(x.times(x.getZ()));
    }
    z = z.times(1.0 / z.getNorm());
    Translation3d y =
        new Translation3d(
            z.getY() * x.getZ() - z.getZ() * x.getY(),
            z.getZ() * x.getX() - z.getX() * x.getZ(),
            z.getX() * x.getY() - z.getY() * x.getX());
    Matrix<N3, N3> frame = new Matrix<>(N3.instance, N3.instance);
    frame.set(0, 0, x.getX());
    frame.set(1, 0, x.getY());
    frame.set(2, 0, x.getZ());
    frame.set(0, 1, y.getX());
    frame.set(1, 1, y.getY());
    frame.set(2, 1, y.getZ());
    frame.set(0, 2, z.getX());
    frame.set(1, 2, z.getY());
    frame.set(2, 2, z.getZ());
    Rotation3d headOn = new Rotation3d(frame);
    Rotation3d lean = inverse(headOn).rotateBy(o.tagCamera.getRotation());
    return new Pose3d(t, headOn.rotateBy(inverse(lean)));
  }

  private static Rotation3d inverse(Rotation3d rotation) {
    return new Rotation3d(rotation.getQuaternion().inverse());
  }

  private Pose3d blueToCenter(Pose3d blue) {
    if (fieldMap == null) {
      return blue;
    }
    return new Pose3d(
        blue.getTranslation()
            .minus(
                new Translation3d(
                    fieldMap.fieldLengthMeters / 2, fieldMap.fieldWidthMeters / 2, 0)),
        blue.getRotation());
  }

  private Pose3d centerToBlue(Pose3d center) {
    if (fieldMap == null) {
      return center;
    }
    return new Pose3d(
        center
            .getTranslation()
            .plus(
                new Translation3d(
                    fieldMap.fieldLengthMeters / 2, fieldMap.fieldWidthMeters / 2, 0)),
        center.getRotation());
  }

  private Pose3d blueToRed(Pose3d blue) {
    if (fieldMap == null) {
      return blue;
    }
    return new Pose3d(
        new Translation3d(
            fieldMap.fieldLengthMeters - blue.getX(),
            fieldMap.fieldWidthMeters - blue.getY(),
            blue.getZ()),
        blue.getRotation().rotateBy(new Rotation3d(0, 0, Math.PI)));
  }

  private static boolean allowedByOverride(double[] filter, int id) {
    if (filter.length == 0) {
      return true;
    }
    for (double v : filter) {
      if ((int) v == id) {
        return true;
      }
    }
    return false;
  }

  private double uniform(double min, double max) {
    return min + random.nextDouble() * (max - min);
  }

  private double gaussian(double sigma) {
    return sigma <= 0 ? 0 : random.nextGaussian() * sigma;
  }

  // ---- envelope -----------------------------------------------------------------------------

  private byte[] encode(Frame frame, double nowSeconds) {
    boolean valid = !frame.observations.isEmpty();
    Observation primary = primaryTarget(frame);
    MsgPackWriter w = new MsgPackWriter();
    // Keep in step with the number of top-level entries written below.
    w.mapHeader(39);
    w.entry("v", valid);
    w.entry("ts", nowSeconds * 1000.0);
    w.entry("ts_us", (long) (nowSeconds * 1e6));
    w.entry("ts_sys", System.currentTimeMillis() * 1000L);
    w.entry("fidx", frameIndex);
    w.entry("tl", frame.targetingLatencyMs);
    w.entry("cl", frame.captureLatencyMs);
    w.entry("pID", (long) frame.pipelineIndex);
    w.entry("pTYPE", frame.pipelineType);
    w.entry("stdev_mt1", valid ? frame.mt1StdDevs : new double[6]);
    w.entry("stdev_mt2", valid ? frame.mt2StdDevs : new double[6]);
    Pose3d centerMt1 = valid ? blueToCenter(frame.mt1PoseBlue) : null;
    Pose3d centerMt2 = valid ? blueToCenter(frame.mt2PoseBlue) : null;
    w.entry("botpose", poseArray(centerMt1));
    w.entry("botpose_wpiblue", poseArray(valid ? frame.mt1PoseBlue : null));
    w.entry("botpose_wpired", poseArray(valid ? blueToRed(frame.mt1PoseBlue) : null));
    w.entry("botpose_orb", poseArray(centerMt2));
    w.entry("botpose_orb_wpiblue", poseArray(valid ? frame.mt2PoseBlue : null));
    w.entry("botpose_orb_wpired", poseArray(valid ? blueToRed(frame.mt2PoseBlue) : null));
    w.entry("botpose_tagcount", (long) frame.observations.size());
    w.entry("botpose_span", frame.span);
    w.entry("botpose_avgdist", frame.avgDistance);
    w.entry("botpose_avgarea", frame.avgArea);
    w.entry("t6c_rs", poseArray(frame.cameraPoseRobot));
    w.entry("tx", primary == null ? 0.0 : primary.tx);
    w.entry("ty", primary == null ? 0.0 : primary.ty);
    w.entry("txnc", primary == null ? 0.0 : primary.txnc);
    w.entry("tync", primary == null ? 0.0 : primary.tync);
    w.entry("ta", primary == null ? 0.0 : primary.area);
    w.entry("tdist", primary == null ? 0.0 : primary.poiDistance);
    w.string("Fiducial");
    w.arrayHeader(frame.observations.size());
    for (Observation o : frame.observations) {
      w.mapHeader(16);
      w.entry("fID", (long) o.tag.id());
      w.entry("fam", o.tag.family());
      w.entry("fielded", true);
      w.entry("ambig", o.ambiguity);
      w.entry("tx", o.tx);
      w.entry("ty", o.ty);
      w.entry("tx_nocross", o.txnc);
      w.entry("ty_nocross", o.tync);
      w.entry("ta", o.area);
      // Corners ride along only when the pipeline asks for them, like the camera.
      w.string("pts");
      if (frame.sendCorners) {
        w.arrayHeader(4);
        for (double[] corner : o.corners) {
          w.doubles(corner);
        }
      } else {
        w.arrayHeader(0);
      }
      w.entry("t6c_ts", poseArray(o.cameraTagEstimate));
      w.entry("t6t_cs", poseArray(o.tagCameraEstimate));
      w.entry("t6t_rs", poseArray(o.tagRobotEstimate));
      w.entry("t6r_ts", poseArray(o.robotTagEstimate));
      w.entry("t6r_fs", poseArray(o.robotFieldMt1));
      w.entry("t6r_fs_orb", poseArray(o.robotFieldMt2));
    }
    w.string("imu");
    writeImu(w, frame);
    w.string("hw");
    w.mapHeader(7);
    w.entry("temp", 45.0);
    w.entry("cpu", 30.0);
    w.entry("ram", 40.0);
    w.entry("fps", frameRate);
    w.entry("dfree", 1000L);
    w.entry("dtot", 4000L);
    w.entry("cid", "sim");
    w.string("intrinsics");
    w.mapHeader(7);
    w.entry("customcal", false);
    w.entry("hfov", cameraModel.hfovDegrees());
    w.entry("vfov", cameraModel.vfovDegrees());
    w.entry("resw", (double) hardware.getWidthPixels());
    w.entry("resh", (double) hardware.getHeightPixels());
    w.entry("cameramatrix", hardware.getCameraMatrix());
    w.entry("distcoeffs", hardware.getDistortion());
    w.entry("hwtype", (long) hardware.getHardwareType());
    w.entry("codepipeline", overrideActive ? 1L : 0L);
    w.entry("codepipelinestate", overrideState);
    w.entry("codemap", sharedMapActive ? 1L : 0L);
    w.entry("codemapstate", sharedMapState);
    w.entry("ntconnected", true);
    w.entry("ignorent", false);
    return w.toByteArray();
  }

  private void writeImu(MsgPackWriter w, Frame frame) {
    double yaw = hardware.hasImu() ? frame.robotPoseBlue.getRotation().getZ() : 0.0;
    double half = yaw / 2;
    w.mapHeader(3);
    w.entry("quat", new double[] {Math.cos(half), 0, 0, Math.sin(half)});
    w.entry("yaw_offset", 0.0);
    double yawDegrees = Math.toDegrees(yaw);
    w.entry("data", new double[] {yawDegrees, 0, 0, yawDegrees, 0, 0, 0, 0, 0, 9.81});
  }

  /** The first target after sorting, or null when a priority ID was requested and is absent. */
  private static Observation primaryTarget(Frame frame) {
    return (frame.observations.isEmpty() || frame.priorityMissing)
        ? null
        : frame.observations.get(0);
  }

  private static double[] poseArray(Pose3d pose) {
    if (pose == null) {
      return new double[6];
    }
    return new double[] {
      pose.getX(),
      pose.getY(),
      pose.getZ(),
      Math.toDegrees(pose.getRotation().getX()),
      Math.toDegrees(pose.getRotation().getY()),
      Math.toDegrees(pose.getRotation().getZ())
    };
  }

  // ---- visualization ------------------------------------------------------------------------

  private void publishVisualization(Frame frame) {
    if (cameraPosePublisher == null) {
      NetworkTable viz =
          NetworkTableInstance.getDefault().getTable(VISUALIZATION_TABLE + "/" + name);
      cameraPosePublisher = viz.getStructTopic("cameraPose_fieldspace", Pose3d.struct).publish();
      visibleTagsPublisher = viz.getStructArrayTopic("visibleTags", Pose3d.struct).publish();
      visibleTagIdsPublisher = viz.getIntegerArrayTopic("visibleTagIds").publish();
      robotPosePublisher = viz.getStructTopic("robotPose", Pose2d.struct).publish();
      robotPose3dPublisher = viz.getStructTopic("robotPose3d", Pose3d.struct).publish();
      mapTagsPublisher = viz.getStructArrayTopic("mapTags", Pose3d.struct).publish();
      mapTagIdsPublisher = viz.getIntegerArrayTopic("mapTagIds").publish();
    }
    publishMapTags();
    Pose3d cameraBlue =
        frame.robotPoseBlue.transformBy(
            new Transform3d(
                frame.cameraPoseRobot.getTranslation(), frame.cameraPoseRobot.getRotation()));
    cameraPosePublisher.set(cameraBlue);
    Pose3d[] tags = new Pose3d[frame.observations.size()];
    for (int i = 0; i < tags.length; i++) {
      tags[i] = centerToBlue(frame.observations.get(i).tag.poseFieldCenter());
    }
    visibleTagsPublisher.set(tags);
    long[] ids = new long[frame.observations.size()];
    for (int i = 0; i < ids.length; i++) {
      ids[i] = frame.observations.get(i).tag.id();
    }
    visibleTagIdsPublisher.set(ids);
    robotPosePublisher.set(frame.robotPoseBlue.toPose2d());
    robotPose3dPublisher.set(frame.robotPoseBlue);
  }

  /** Publishes the whole map once per map: tag poses in the blue-origin frame and their IDs. */
  @SuppressWarnings(
      "PMD.CompareObjectsWithEquals") // identity is the point: a new parse is a new map
  private void publishMapTags() {
    if (fieldMap == publishedMap) {
      return;
    }
    publishedMap = fieldMap;
    if (fieldMap == null) {
      mapTagsPublisher.set(new Pose3d[0]);
      mapTagIdsPublisher.set(new long[0]);
      return;
    }
    Pose3d[] poses = new Pose3d[fieldMap.tags.size()];
    long[] ids = new long[poses.length];
    for (int i = 0; i < poses.length; i++) {
      poses[i] = centerToBlue(fieldMap.tags.get(i).poseFieldCenter());
      ids[i] = fieldMap.tags.get(i).id();
    }
    mapTagsPublisher.set(poses);
    mapTagIdsPublisher.set(ids);
  }
}
