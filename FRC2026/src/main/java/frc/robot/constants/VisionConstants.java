package frc.robot.constants;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.lib.gtsam.GtsamInterface;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.Vision.VisionConsumer;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import java.util.Set;
import java.util.function.Supplier;
import org.photonvision.simulation.SimCameraProperties;

public class VisionConstants {
  // AprilTag layout
  public static AprilTagFieldLayout aprilTagLayout =
      FieldConstants.AprilTagLayoutType.OFFICIAL.getLayout();

  // Camera names, must match names configured on coprocessor
  public static String camera0Name = "Front Left";
  public static String camera1Name = "Front Right";
  public static String camera2Name = "Back Right";
  public static String camera3Name = "Back Left";

  public static Supplier<SimCameraProperties> cameraSimProperties =
      () -> {
        var cameraProps = new SimCameraProperties();

        // A 1280 x 800 camera with a 92 degree diagonal FOV.
        cameraProps.setCalibration(1280, 800, Rotation2d.fromDegrees(92));
        // Approximate detection noise with average and standard deviation error in pixels.
        cameraProps.setCalibError(0.25, 0.08);
        // Set the camera image capture framerate (Note: this is limited by robot loop rate).
        cameraProps.setFPS(100);
        // The average and standard deviation in milliseconds of image data latency.
        cameraProps.setAvgLatencyMs(35);
        cameraProps.setExposureTimeMs(16);
        cameraProps.setLatencyStdDevMs(5);

        return cameraProps;
      };

  public static final Distance CAMERA_Z_OFFSET = Inches.of(28.97);
  public static final Angle CAMERA_PITCH_OFFSET = Degrees.of(-10);
  public static final Angle CAMERA_YAW_OFFSET = Degrees.of(6.795);

  public static String[] cameraNames = {
    "Front Left", "Front Right", "Back Right", "Back Left",
  };

  public static Transform3d[] cameraTransforms = { // this is NOW accurate
    // Front Left
    new Transform3d(
        new Translation3d(Inches.of(11.25), Inches.of(8.05), CAMERA_Z_OFFSET),
        new Rotation3d(Degrees.zero(), CAMERA_PITCH_OFFSET, Degrees.of(-90 + 5.0))),
    // Front Right
    new Transform3d(
        new Translation3d(Inches.of(8.55), Inches.of(-12), CAMERA_Z_OFFSET),
        new Rotation3d(Degrees.zero(), CAMERA_PITCH_OFFSET, Degrees.of(180 + 5.0))),
    // Back Right - moved in 1/4in to clear the climbers
    new Transform3d(
        new Translation3d(Inches.of(-11.25), Inches.of(-8.05 + 0.25), CAMERA_Z_OFFSET),
        new Rotation3d(Degrees.zero(), CAMERA_PITCH_OFFSET, Degrees.of(90 + 3.0))),
    // Back Left
    new Transform3d(
        new Translation3d(Inches.of(-8.55), Inches.of(12), CAMERA_Z_OFFSET),
        new Rotation3d(Degrees.zero(), CAMERA_PITCH_OFFSET, Degrees.of(0 + 4.0))),
  };

  // Basic filtering thresholds
  public static double maxAmbiguity = 0.3;
  public static double maxZError = 0.75;

  // Standard deviation baselines, for 1 meter distance and 1 tag
  // (Adjusted automatically based on distance and # of tags)
  public static double linearStdDevBaseline = 0.02; // Meters
  public static double angularStdDevBaseline = 0.06; // Radians

  // Standard deviation multipliers for each camera
  // (Adjust to trust some cameras more than others)
  public static double[] cameraStdDevFactors =
      new double[] {
        1.0, // Camera 0
        1.0, // Camera 1
        1.0, // Camera 2
        1.0 // Camera 3
      };

  // Multipliers to apply for MegaTag 2 observations
  public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
  public static double angularStdDevMegatag2Factor =
      Double.POSITIVE_INFINITY; // No rotation data available

  // trench tags, I suspect they are causing problems
  public static Set<Integer> disabledGTSAMTags = Set.of();

  public static Set<Short> trenchTags =
      Set.of(
          (short) 1,
          (short) 6,
          (short) 7,
          (short) 12,
          (short) 17,
          (short) 22,
          (short) 23,
          (short) 28);

  public static Set<Short> redHubTags =
      Set.of(
          (short) 2, (short) 3, (short) 4, (short) 5, (short) 8, (short) 9, (short) 10, (short) 11);

  public static Set<Short> blueHubTags =
      Set.of(
          (short) 18,
          (short) 19,
          (short) 20,
          (short) 21,
          (short) 24,
          (short) 25,
          (short) 26,
          (short) 27);

  public static Vision getVisionSystem(
      GtsamInterface gtsam, Supplier<Pose2d> poseSupplier, VisionConsumer visionEstimateConsumer) {
    if (RobotBase.isReal()) {
      return new Vision(
          gtsam,
          visionEstimateConsumer,
          new VisionIOPhotonVision(
              VisionConstants.cameraNames[0], VisionConstants.cameraTransforms[0]),
          new VisionIOPhotonVision(
              VisionConstants.cameraNames[1], VisionConstants.cameraTransforms[1]),
          new VisionIOPhotonVision(
              VisionConstants.cameraNames[2], VisionConstants.cameraTransforms[2]),
          new VisionIOPhotonVision(
              VisionConstants.cameraNames[3], VisionConstants.cameraTransforms[3]));
    }

    return new Vision(
        gtsam,
        visionEstimateConsumer,
        new VisionIOPhotonVisionSim(
            VisionConstants.cameraNames[0],
            VisionConstants.cameraTransforms[0],
            poseSupplier,
            VisionConstants.cameraSimProperties.get()),
        new VisionIOPhotonVisionSim(
            VisionConstants.cameraNames[1],
            VisionConstants.cameraTransforms[1],
            poseSupplier,
            VisionConstants.cameraSimProperties.get()),
        new VisionIOPhotonVisionSim(
            VisionConstants.cameraNames[2],
            VisionConstants.cameraTransforms[2],
            poseSupplier,
            VisionConstants.cameraSimProperties.get()),
        new VisionIOPhotonVisionSim(
            VisionConstants.cameraNames[3],
            VisionConstants.cameraTransforms[3],
            poseSupplier,
            VisionConstants.cameraSimProperties.get()));
  }
}
