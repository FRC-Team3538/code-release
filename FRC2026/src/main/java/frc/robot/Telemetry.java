package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import dev.doglog.DogLog;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.constants.VisionConstants;
import frc.robot.sim.FourBarLinkage;

public class Telemetry {
  private final double MaxSpeed;

  /**
   * Construct a telemetry object, with the specified max speed of the robot
   *
   * @param maxSpeed Maximum speed in meters per second
   */
  public Telemetry(double maxSpeed) {
    MaxSpeed = maxSpeed;
    SignalLogger.start();

    /* Set up the module state Mechanism2d telemetry */
    for (int i = 0; i < 4; ++i) {
      // SmartDashboard.putData("Module " + i, m_moduleMechanisms[i]);
    }
    SmartDashboard.putData("Pose", field);
  }

  /* What to publish over networktables for telemetry */
  private final NetworkTableInstance inst = NetworkTableInstance.getDefault();

  /* Robot swerve drive state */
  private final NetworkTable driveStateTable = inst.getTable("DriveState");
  private final StructPublisher<Pose2d> drivePose =
      driveStateTable.getStructTopic("Pose", Pose2d.struct).publish();
  private final StructArrayPublisher<Pose3d> componentPoses =
      driveStateTable.getStructArrayTopic("ComponentPoses", Pose3d.struct).publish();
  private final StructPublisher<Pose3d> gtsamPose =
      driveStateTable.getStructTopic("GtSAMPose", Pose3d.struct).publish();
  private final StructPublisher<Pose2d> gtsamFloorPose =
      driveStateTable.getStructTopic("GtSAMFloorPose", Pose2d.struct).publish();
  private final StructPublisher<ChassisSpeeds> driveSpeeds =
      driveStateTable.getStructTopic("Speeds", ChassisSpeeds.struct).publish();
  private final StructPublisher<ChassisSpeeds> driveFieldSpeeds =
      driveStateTable.getStructTopic("FieldRelativeSpeeds", ChassisSpeeds.struct).publish();
  private final StructArrayPublisher<SwerveModuleState> driveModuleStates =
      driveStateTable.getStructArrayTopic("ModuleStates", SwerveModuleState.struct).publish();
  private final StructArrayPublisher<SwerveModuleState> driveModuleTargets =
      driveStateTable.getStructArrayTopic("ModuleTargets", SwerveModuleState.struct).publish();
  private final StructArrayPublisher<SwerveModulePosition> driveModulePositions =
      driveStateTable.getStructArrayTopic("ModulePositions", SwerveModulePosition.struct).publish();
  private final DoublePublisher driveTimestamp =
      driveStateTable.getDoubleTopic("Timestamp").publish();
  private final DoublePublisher driveOdometryFrequency =
      driveStateTable.getDoubleTopic("OdometryFrequency").publish();

  private final StructArrayPublisher<Pose3d> cameraPosePub =
      driveStateTable.getStructArrayTopic("CameraPoses", Pose3d.struct).publish();

  private final Field2d field = new Field2d();

  /* Robot pose for field positioning */
  // private final NetworkTable table = inst.getTable("Pose");
  // private final DoubleArrayPublisher fieldPub = table.getDoubleArrayTopic("robotPose").publish();
  // private final StringPublisher fieldTypePub = table.getStringTopic(".type").publish();

  /* Mechanisms to represent the swerve module states */
  private final Mechanism2d[] m_moduleMechanisms =
      new Mechanism2d[] {
        new Mechanism2d(1, 1), new Mechanism2d(1, 1), new Mechanism2d(1, 1), new Mechanism2d(1, 1),
      };
  /* A direction and length changing ligament for speed representation */
  private final MechanismLigament2d[] m_moduleSpeeds =
      new MechanismLigament2d[] {
        m_moduleMechanisms[0]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new MechanismLigament2d("Speed", 0.5, 0)),
        m_moduleMechanisms[1]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new MechanismLigament2d("Speed", 0.5, 0)),
        m_moduleMechanisms[2]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new MechanismLigament2d("Speed", 0.5, 0)),
        m_moduleMechanisms[3]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new MechanismLigament2d("Speed", 0.5, 0)),
      };
  /* A direction changing and length constant ligament for module direction */
  private final MechanismLigament2d[] m_moduleDirections =
      new MechanismLigament2d[] {
        m_moduleMechanisms[0]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(new MechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.kWhite))),
        m_moduleMechanisms[1]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(new MechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.kWhite))),
        m_moduleMechanisms[2]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(new MechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.kWhite))),
        m_moduleMechanisms[3]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(new MechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.kWhite))),
      };

  private final double[] m_poseArray = new double[3];
  private final double[] m_moduleStatesArray = new double[8];
  private final double[] m_moduleTargetsArray = new double[8];

  /** Accept the swerve drive state and telemeterize it to SmartDashboard and SignalLogger. */
  public void telemeterize(SwerveDriveState state, Pose3d visionPose) {
    /* Telemeterize the swerve drive state */
    drivePose.set(state.Pose);
    gtsamPose.set(visionPose);
    gtsamFloorPose.set(visionPose.toPose2d());
    driveSpeeds.set(state.Speeds);
    driveFieldSpeeds.set(
        ChassisSpeeds.fromRobotRelativeSpeeds(state.Speeds, state.Pose.getRotation()));
    driveModuleStates.set(state.ModuleStates);
    driveModuleTargets.set(state.ModuleTargets);
    driveModulePositions.set(state.ModulePositions);
    driveTimestamp.set(state.Timestamp);
    driveOdometryFrequency.set(1.0 / state.OdometryPeriod);

    DogLog.log("Drive/pose", state.Pose);
    DogLog.log("Drive/pose_gtsam", visionPose);

    var cameraTransforms = VisionConstants.cameraTransforms;

    Pose3d[] cameraPoses = new Pose3d[cameraTransforms.length];
    for (int i = 0; i < cameraTransforms.length; i++) {
      cameraPoses[i] = new Pose3d(state.Pose).plus(cameraTransforms[i]);
    }
    cameraPosePub.set(cameraPoses);

    /* Also write to log file */
    m_poseArray[0] = state.Pose.getX();
    m_poseArray[1] = state.Pose.getY();
    m_poseArray[2] = state.Pose.getRotation().getRadians();
    for (int i = 0; i < 4; ++i) {
      m_moduleStatesArray[i * 2 + 0] = state.ModuleStates[i].angle.getRadians();
      m_moduleStatesArray[i * 2 + 1] = state.ModuleStates[i].speedMetersPerSecond;
      m_moduleTargetsArray[i * 2 + 0] = state.ModuleTargets[i].angle.getRadians();
      m_moduleTargetsArray[i * 2 + 1] = state.ModuleTargets[i].speedMetersPerSecond;
    }

    SignalLogger.writeDoubleArray("DriveState/Pose", m_poseArray);
    SignalLogger.writeDoubleArray("DriveState/ModuleStates", m_moduleStatesArray);
    SignalLogger.writeDoubleArray("DriveState/ModuleTargets", m_moduleTargetsArray);
    SignalLogger.writeDouble("DriveState/OdometryPeriod", state.OdometryPeriod, "seconds");

    /* Telemeterize the pose to a Field2d */
    // fieldTypePub.set("Field2d");
    // fieldPub.set(m_poseArray);
    field.getRobotObject().setPose(state.Pose);
    field.getObject("GTSAM").setPose(visionPose.toPose2d());

    /* Telemeterize each module state to a Mechanism2d */
    for (int i = 0; i < 4; ++i) {
      m_moduleSpeeds[i].setAngle(state.ModuleStates[i].angle);
      m_moduleDirections[i].setAngle(state.ModuleStates[i].angle);
      m_moduleSpeeds[i].setLength(state.ModuleStates[i].speedMetersPerSecond / (2 * MaxSpeed));
    }
  }

  public void telemeterizeMechanisms(
      Angle turretRotationAngle,
      Angle hoodAngle,
      Distance climberDistance,
      Angle rotorRotationAngle,
      Angle intakeMainAngle) {

    Rotation3d turretRotation = new Rotation3d(new Rotation2d(turretRotationAngle));
    Rotation3d rotorRotation = new Rotation3d(new Rotation2d(rotorRotationAngle));

    Pair<Double, Double> fourBarAngles =
        FourBarLinkage.solveLinkage(
            6.36, 8.36, 3.875, 10.91, -90 + (-90 + intakeMainAngle.in(Units.Degrees)), true);

    var armPose =
        new Pose3d(
            0.158,
            0,
            0.325,
            new Rotation3d(Units.Degrees.of(0), intakeMainAngle.unaryMinus(), Units.Degrees.of(0)));
    var outputArmPose =
        new Pose3d(
            0.21,
            0,
            0.17,
            new Rotation3d(
                Units.Degrees.of(0),
                Units.Degrees.of(-fourBarAngles.getSecond() - 23),
                Units.Degrees.of(0)));

    var drivenIntakePose =
        armPose.plus(
            new Transform3d(Units.Inches.of(8.32).in(Units.Meters), 0, 0, new Rotation3d()));
    var outputIntakePose =
        outputArmPose.plus(
            new Transform3d(Units.Inches.of(10.91).in(Units.Meters), 0, 0, new Rotation3d()));

    var yDistCouplerLink =
        Units.Inches.of(3.875 / 2.0).in(Units.Meters)
            * Math.sin(Units.Degrees.of(-fourBarAngles.getSecond() - 23).in(Units.Radians));
    var xDistCouplerLink =
        Units.Inches.of(3.875 / 2.0).in(Units.Meters)
            * Math.cos(Units.Degrees.of(-fourBarAngles.getSecond() - 23).in(Units.Radians));

    var couplerLinkTransform =
        new Transform2d(-xDistCouplerLink, -yDistCouplerLink, new Rotation2d());

    componentPoses.set(
        new Pose3d[] {
          new Pose3d(0, 0, 0, new Rotation3d()).rotateBy(turretRotation),
          new Pose3d(
                  0.09,
                  0,
                  0.542,
                  new Rotation3d(Units.Degrees.of(0), hoodAngle, Units.Degrees.of(0)))
              .rotateBy(turretRotation),
          new Pose3d(
              Units.Inches.zero(),
              Units.Inches.zero(),
              climberDistance.unaryMinus(),
              Rotation3d.kZero),
          new Pose3d(0, 0, 0, rotorRotation),
          armPose,
          outputArmPose,
          new Pose3d(
              drivenIntakePose.getX() - couplerLinkTransform.getX(),
              0,
              drivenIntakePose.getZ() - couplerLinkTransform.getY(),
              new Rotation3d(
                  Units.Degrees.of(0),
                  Units.Degrees.of(90)
                      .plus(
                          Units.Radians.of(
                              Math.atan2(
                                  drivenIntakePose.getX() - outputIntakePose.getX(),
                                  drivenIntakePose.getZ() - outputIntakePose.getZ()))),
                  Units.Degrees.of(0)))
        });
  }
}
