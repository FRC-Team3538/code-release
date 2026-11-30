package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.wpilibj2.command.Commands.none;
import static edu.wpi.first.wpilibj2.command.Commands.sequence;
import static java.lang.Math.abs;

import choreo.trajectory.SwerveSample;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ApplyFieldSpeeds;
import com.ctre.phoenix6.swerve.SwerveRequest.ApplyRobotSpeeds;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentric;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentricFacingAngle;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.ctre.phoenix6.swerve.SwerveRequest.Idle;
import com.ctre.phoenix6.swerve.SwerveRequest.RobotCentric;
import com.ctre.phoenix6.swerve.SwerveRequest.RobotCentricFacingAngle;
import com.ctre.phoenix6.swerve.SwerveRequest.SwerveDriveBrake;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathfindThenFollowPath;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import dev.doglog.DogLog;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.StickyOptional;
import frc.robot.ZoneDetector;
import frc.robot.ctre.RJSwerveRequest.RJFieldCentricFacingPoint;
import frc.robot.ctre.RJSwerveRequest.RJFollowTrajectory;
import frc.robot.ctre.RJSwerveRequest.RJHoldState;
import frc.robot.ctre.RJSwerveRequest.RJRobotCentricFacingPoint;
import frc.robot.generated.BetaTunerConstants.TunerSwerveDrivetrain;
import frc.robot.generated.CompTunerConstants;
import frc.robot.lib.AllianceFlipUtil;
import frc.robot.lib.PowerConsumptionTracker;
import frc.robot.lib.RJLog;
import frc.robot.lib.TriggerSelector;
import frc.robot.lib.gtsam.GtsamInterface;
import frc.robot.lib.pathplanner.PPHolonomicDriveController;
import frc.robot.lib.pathplanning.RepulsorFieldPlanner;
import frc.robot.oi.DriverControls;
import frc.robot.oi.HeadingTarget;
import java.util.function.BooleanSupplier;
import java.util.function.Function;
import java.util.function.Supplier;

public class Drive extends TunerSwerveDrivetrain implements Subsystem {
  private static final double kSimLoopPeriod = 0.005; // 5 ms
  private Notifier m_simNotifier = null;
  private double m_lastSimTime;

  private SwerveRequest m_requestToApply;

  /* Blue alliance sees forward as 0 degrees (toward red alliance wall) */
  private static final Rotation2d kBlueAlliancePerspectiveRotation = Rotation2d.fromDegrees(0);
  /* Red alliance sees forward as 180 degrees (toward blue alliance wall) */
  private static final Rotation2d kRedAlliancePerspectiveRotation = Rotation2d.fromDegrees(180);

  private StickyOptional<Alliance> alliance =
      new StickyOptional<>(DriverStation::getAlliance, Alliance.Blue);

  /* Swerve requests to apply during SysId characterization */
  private final SwerveRequest.SysIdSwerveTranslation m_translationCharacterization =
      new SwerveRequest.SysIdSwerveTranslation();
  private final SwerveRequest.SysIdSwerveSteerGains m_steerCharacterization =
      new SwerveRequest.SysIdSwerveSteerGains();
  private final SwerveRequest.SysIdSwerveRotation m_rotationCharacterization =
      new SwerveRequest.SysIdSwerveRotation();

  private final SwerveDriveBrake brake = new SwerveDriveBrake();
  private final Idle idle = new Idle();

  private final FieldCentric fieldCentric = new FieldCentric();
  private final RobotCentric robotCentric = new RobotCentric();

  private final FieldCentricFacingAngle fieldCentricFacingAngle = new FieldCentricFacingAngle();
  private final RobotCentricFacingAngle robotCentricFacingAngle = new RobotCentricFacingAngle();

  private final RJFieldCentricFacingPoint fieldCentricFacingPoint =
      new RJFieldCentricFacingPoint().withForwardPerspective(ForwardPerspectiveValue.BlueAlliance);
  private final RJRobotCentricFacingPoint robotCentricFacingPoint = new RJRobotCentricFacingPoint();

  private final RJFollowTrajectory followTrajectory =
      new RJFollowTrajectory().withDriveRequestType(DriveRequestType.Velocity);

  private final RobotConfig ppRobotConfig = loadRobotConfig();
  private final PathConstraints ppConstraints =
      new PathConstraints(
          MetersPerSecond.of(4),
          MetersPerSecondPerSecond.of(5),
          RotationsPerSecond.of(1),
          RotationsPerSecondPerSecond.of(2));

  /*
   * Swerve request to apply during path following:
   * Pathplanner uses robot-centric speeds,
   * Choreo uses field-centric speeds
   */
  private final ApplyRobotSpeeds applyRobotSpeeds =
      new ApplyRobotSpeeds().withDriveRequestType(DriveRequestType.Velocity);

  private final ApplyFieldSpeeds applyFieldSpeeds =
      new ApplyFieldSpeeds().withDriveRequestType(DriveRequestType.Velocity);

  private final PIDController pathXController = new PIDController(0, 0, 0);
  private final PIDController pathYController = new PIDController(0, 0, 0);
  private final PIDController pathThetaController = new PIDController(0, 0, 0);

  private final PIDConstants translationConstants = new PIDConstants(3);
  private final PIDConstants rotationConstants = new PIDConstants(10);

  private final RJHoldState holdState =
      new RJHoldState().withDriveRequestType(DriveRequestType.Velocity);

  /* SysId routine for characterizing translation. This is used to find PID gains for the drive motors. */
  private final SysIdRoutine m_sysIdRoutineTranslation =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              null, // Use default ramp rate (1 V/s)
              Volts.of(7), // Reduce dynamic step voltage to 4 V to prevent brownout
              null, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("SysIdTranslation_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> setControl(m_translationCharacterization.withVolts(output)), null, this));

  /* SysId routine for characterizing steer. This is used to find PID gains for the steer motors. */
  private final SysIdRoutine m_sysIdRoutineSteer =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              null, // Use default ramp rate (1 V/s)
              Volts.of(7), // Use dynamic voltage of 7 V
              null, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("SysIdSteer_State", state.toString())),
          new SysIdRoutine.Mechanism(
              volts -> setControl(m_steerCharacterization.withVolts(volts)), null, this));

  /*
   * SysId routine for characterizing rotation.
   * This is used to find PID gains for the FieldCentricFacingAngle HeadingController.
   * See the documentation of SwerveRequest.SysIdSwerveRotation for info on importing the log to SysId.
   */
  private final SysIdRoutine m_sysIdRoutineRotation =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              /* This is in radians per second², but SysId only supports "volts per second" */
              Volts.of(Math.PI / 6).per(Second),
              /* This is in radians per second, but SysId only supports "volts" */
              Volts.of(Math.PI),
              null, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("SysIdRotation_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> {
                /* output is actually radians per second, but SysId only supports "volts" */
                setControl(m_rotationCharacterization.withRotationalRate(output.in(Volts)));
                /* also log the requested output for SysId */
                SignalLogger.writeDouble("Rotational_Rate", output.in(Volts));
              },
              null,
              this));

  /* The SysId routine to test */
  private SysIdRoutine m_sysIdRoutineToApply = m_sysIdRoutineTranslation;

  private HeadingTarget headingTarget = HeadingTarget.NONE;

  private final Alert pigeonAlert = new Alert("Pigeon is Degraded", AlertType.kError);

  private final Alert[] moduleAlerts =
      new Alert[] {
        new Alert("Front Left Module is Degraded", AlertType.kError),
        new Alert("Front Right Module is Degraded", AlertType.kError),
        new Alert("Back Left Module is Degraded", AlertType.kError),
        new Alert("Back Right Module is Degraded", AlertType.kError),
      };

  private final GtsamInterface gtsam;

  public Drive(
      GtsamInterface gtsam,
      SwerveDrivetrainConstants drivetrainConstants,
      SwerveModuleConstants<?, ?, ?>... modules) {
    super(
        drivetrainConstants,
        125,
        VecBuilder.fill(0.1, 0.1, 0.1),
        VecBuilder.fill(0.01, 0.01, 0.01),
        modules);

    if (Utils.isSimulation()) {
      startSimThread();
    }

    this.gtsam = gtsam;

    configureRotationPID(robotCentricFacingAngle.HeadingController);
    configureRotationPID(fieldCentricFacingAngle.HeadingController);
    configureRotationPID(fieldCentricFacingPoint.HeadingController);

    configureTranslationPID(followTrajectory.XController);
    configureTranslationPID(followTrajectory.YController);
    configureRotationPID(followTrajectory.HeadingController);

    configureTranslationPID(holdState.XController);
    configureTranslationPID(holdState.YController);
    configureRotationPID(holdState.HeadingController);

    pathThetaController.enableContinuousInput(-Math.PI, Math.PI);

    configureTranslationPID(pathXController);
    configureTranslationPID(pathYController);
    configureRotationPID(pathThetaController);

    configureAutoBuilder();

    pathThetaController.enableContinuousInput(-Math.PI, Math.PI);
  }

  private SwerveDriveOdometry odo =
      new SwerveDriveOdometry(
          getKinematics(),
          new Rotation2d(),
          new SwerveModulePosition[] {
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition(),
          },
          new Pose2d());
  private double lastTimestamp = 0.0;
  private Pose2d lastPose = new Pose2d();

  public void publishToGtsam(SwerveDriveState state) {
    var pose = odo.update(state.RawHeading, state.ModulePositions);

    if (state.Timestamp - lastTimestamp >= 0.02) {
      gtsam.republish();
      var twist = lastPose.log(pose);

      var twist3d = new Twist3d(twist.dx, twist.dy, 0, 0, 0, twist.dtheta);
      gtsam.sendOdomUpdate(Math.round(state.Timestamp * 1e6), twist3d);

      lastTimestamp = state.Timestamp;
      lastPose = pose;
    }
  }

  private final BooleanSubscriber gtsamEnabledSub = RJLog.tunable("Gtsam/Enabled", false);

  private String gtsamPoseReasonableFault =
      "Gtsam Pose is unreasonable, falling back to Pose Estimator";

  public void updateLocalization() {
    var state = getState();
    RJLog.log("gtsamEnabled", gtsamEnabledSub.get());
    RJLog.log("gtsamIsConnected", gtsam.isConnected());
    RJLog.log("gtsamIsReadyToOptimize", gtsam.isReadyToOptimize());
    RJLog.log("gtsamHadIssue", gtsam.hadIssue());
    RJLog.log("gtsamPose", gtsam.getRawPoseEstimate().toPose2d());
    RJLog.log("gtsamCompensatedPose", gtsam.getLatencyCompensatedPoseEstimate().toPose2d());

    // SmartDashboard.putBoolean("gtsamEnabled", gtsamEnabledSub.get());
    // SmartDashboard.putBoolean("gtsamIsConnected", gtsam.isConnected());
    // SmartDashboard.putBoolean("gtsamIsReadyToOptimize", gtsam.isReadyToOptimize());
    // SmartDashboard.putBoolean("gtsamHadIssue", gtsam.hadIssue());
    if (!gtsamEnabledSub.get()
        || !gtsam.isConnected()
        || !gtsam.isReadyToOptimize()
        || gtsam.hadIssue()) {
      RJLog.logFault(gtsamPoseReasonableFault);

      return;
    }
    RJLog.clearFault(gtsamPoseReasonableFault);

    var visionTimestamp = gtsam.getRawPoseTimestamp();

    if (visionTimestamp != lastVisionTimestamp) {
      // super.resetPose(gtsam.getLatencyCompensatedPoseEstimate().toPose2d());
      // if (gtsam.getRawPoseEstimate().getTranslation().getNorm() < 0.1) {
      //   return;
      // }
      super.addVisionMeasurement(
          gtsam.getRawPoseEstimate().toPose2d(), visionTimestamp, gtsam.getRawPoseStdDevs());

      lastVisionTimestamp = visionTimestamp;
    }
  }

  double lastVisionTimestamp = 0.0;

  private RobotConfig loadRobotConfig() {
    try {
      return RobotConfig.fromGUISettings();
    } catch (Exception ex) {
      DriverStation.reportError("Failed to load PathPlanner config", ex.getStackTrace());
    }

    return new RobotConfig(
        Kilograms.of(65.7),
        KilogramSquareMeters.of(6),
        new ModuleConfig(
            Inches.of(1.75),
            MetersPerSecond.of(4.5),
            1.5,
            DCMotor.getKrakenX60(1).withReduction(5.625),
            Amps.of(80),
            1),
        new Translation2d(Inches.of(11), Inches.of(11)),
        new Translation2d(Inches.of(11), Inches.of(-11)),
        new Translation2d(Inches.of(-11), Inches.of(11)),
        new Translation2d(Inches.of(-11), Inches.of(-11)));
  }

  private void configureAutoBuilder() {
    try {
      AutoBuilder.configure(
          () -> getState().Pose, // Supplier of current robot pose
          this::resetPose, // Consumer for seeding pose against auto
          () -> getState().Speeds, // Supplier of current robot speeds
          // Consumer of ChassisSpeeds and feedforwards to drive the robot
          (speeds, feedforwards) ->
              setControl(
                  applyRobotSpeeds
                      .withSpeeds(speeds)
                      .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                      .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())),
          new PPHolonomicDriveController(
              // PID constants for translation
              translationConstants,
              // PID constants for rotation
              rotationConstants),
          ppRobotConfig,
          // Assume the path needs to be flipped for Red vs Blue, this is normally the case
          () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
          this // Subsystem for requirements
          );
    } catch (Exception ex) {
      DriverStation.reportError(
          "Failed to load PathPlanner config and configure AutoBuilder", ex.getStackTrace());
    }
  }

  public boolean inAllianceZone() {
    var zone = ZoneDetector.of(getState().Pose);
    return zone == ZoneDetector.Zone.ALLIANCE || zone == ZoneDetector.Zone.ALLIANCE_TOWER;
  }

  public boolean inOpponentZone() {
    var zone = ZoneDetector.of(getState().Pose);
    return zone == ZoneDetector.Zone.OPPONENT || zone == ZoneDetector.Zone.OPPONENT_TOWER;
  }

  public boolean underTower() {
    var zone = ZoneDetector.of(getState().Pose);
    return zone == ZoneDetector.Zone.ALLIANCE_TOWER || zone == ZoneDetector.Zone.OPPONENT_TOWER;
  }

  public boolean inNeutralZone() {
    return ZoneDetector.of(getState().Pose) == ZoneDetector.Zone.NEUTRAL;
  }

  private void configureTranslationPID(PhoenixPIDController controller) {
    controller.setP(translationConstants.kP);
    controller.setI(translationConstants.kI);
    controller.setD(translationConstants.kD);
    controller.setIZone(translationConstants.iZone);

    controller.setTolerance(0.0);
  }

  private void configureTranslationPID(ProfiledPIDController controller) {
    controller.setP(translationConstants.kP);
    controller.setI(translationConstants.kI);
    controller.setD(translationConstants.kD);
    controller.setIZone(translationConstants.iZone);

    controller.setTolerance(0.0);
  }

  private void configureTranslationPID(PIDController controller) {
    controller.setP(translationConstants.kP);
    controller.setI(translationConstants.kI);
    controller.setD(translationConstants.kD);
    controller.setIZone(translationConstants.iZone);

    controller.setTolerance(0.0);
  }

  private void configureRotationPID(PhoenixPIDController controller) {
    controller.setP(rotationConstants.kP);
    controller.setI(rotationConstants.kI);
    controller.setD(rotationConstants.kD);
    controller.setIZone(rotationConstants.iZone);

    controller.setTolerance(Units.degreesToRadians(15));
  }

  private void configureRotationPID(ProfiledPIDController controller) {
    controller.setP(rotationConstants.kP);
    controller.setI(rotationConstants.kI);
    controller.setD(rotationConstants.kD);
    controller.setIZone(rotationConstants.iZone);

    controller.setTolerance(Units.degreesToRadians(15));
  }

  private void configureRotationPID(PIDController controller) {
    controller.setP(rotationConstants.kP);
    controller.setI(rotationConstants.kI);
    controller.setD(rotationConstants.kD);
    controller.setIZone(rotationConstants.iZone);

    controller.setTolerance(Units.degreesToRadians(15));
  }

  public void setHeadingTarget(HeadingTarget target) {
    this.headingTarget = target;
  }

  public Command setHeadingTargetCommand(HeadingTarget target) {
    return Commands.runOnce(() -> setHeadingTarget(target))
        .withName(String.format("Drive::setHeadingTarget(%s)", target));
  }

  public void engageBrakes() {
    configNeutralMode(NeutralModeValue.Brake);
  }

  public void disengageBrakes() {
    configNeutralMode(NeutralModeValue.Coast);
  }

  @Override
  public void setControl(SwerveRequest request) {
    m_requestToApply = request;

    super.setControl(m_requestToApply);
  }

  /**
   * Returns a command that applies the specified control request to this swerve drivetrain.
   *
   * @param request Function returning the request to apply
   * @return Command to run
   */
  public Command applyRequest(Supplier<SwerveRequest> requestSupplier) {
    return run(() -> setControl(requestSupplier.get())).withName("Drive::applyRequest");
  }

  public Command stopCommand() {
    return applyRequest(() -> brake).ignoringDisable(true).withName("Drivetrain::Stop");
  }

  public Command fieldCentricCommand(Supplier<ChassisSpeeds> fieldCentricInput) {
    return applyRequest(
            () -> {
              var input = fieldCentricInput.get();

              return fieldCentric
                  .withVelocityX(input.vxMetersPerSecond)
                  .withVelocityY(input.vyMetersPerSecond)
                  .withRotationalRate(input.omegaRadiansPerSecond);
            })
        .withName("Drive::FieldCentric");
  }

  public Command robotCentricCommand(Supplier<ChassisSpeeds> robotCentricInput) {
    return applyRequest(
            () -> {
              var input = robotCentricInput.get();

              return robotCentric
                  .withVelocityX(input.vxMetersPerSecond)
                  .withVelocityY(input.vyMetersPerSecond)
                  .withRotationalRate(input.omegaRadiansPerSecond);
            })
        .withName("Drive::RobotCentric");
  }

  public Command fieldCentricFacingAngleCommand(
      Supplier<ChassisSpeeds> fieldCentricInput, Supplier<Rotation2d> heading) {
    return applyRequest(
            () -> {
              var input = fieldCentricInput.get();

              return fieldCentricFacingAngle
                  .withVelocityX(input.vxMetersPerSecond)
                  .withVelocityY(input.vyMetersPerSecond)
                  .withTargetDirection(heading.get());
            })
        .withName("Drive::FieldCentricFacingAngle");
  }

  public Command robotCentricFacingAngleCommand(
      Supplier<ChassisSpeeds> robotCentricInput, Supplier<Rotation2d> heading) {
    return applyRequest(
            () -> {
              var input = robotCentricInput.get();

              return robotCentricFacingAngle
                  .withVelocityX(input.vxMetersPerSecond)
                  .withVelocityY(input.vyMetersPerSecond)
                  .withTargetDirection(heading.get());
            })
        .withName("Drive::RobotCentricFacingAngle");
  }

  public Command fieldCentricFacingTargetCommand(
      Supplier<ChassisSpeeds> fieldCentricInput, Supplier<Translation2d> target) {
    return applyRequest(
            () -> {
              var input = fieldCentricInput.get();

              return fieldCentricFacingPoint
                  .withVelocityX(input.vxMetersPerSecond)
                  .withVelocityY(input.vyMetersPerSecond)
                  .withTargetPoint(target.get());
            })
        .withName("Drive::FieldCentricFacingTarget");
  }

  public Command robotCentricFacingTargetCommand(
      Supplier<ChassisSpeeds> robotCentricInput, Supplier<Translation2d> target) {
    return applyRequest(
            () -> {
              var input = robotCentricInput.get();

              return robotCentricFacingPoint
                  .withVelocityX(input.vxMetersPerSecond)
                  .withVelocityY(input.vyMetersPerSecond)
                  .withTargetPoint(target.get());
            })
        .withName("Drive::RobotCentricFacingTarget");
  }

  public void followPath(SwerveSample sample) {
    var pose = getState().Pose;
    var targetSpeeds = sample.getChassisSpeeds();
    targetSpeeds.vxMetersPerSecond += pathXController.calculate(pose.getX(), sample.x);
    targetSpeeds.vyMetersPerSecond += pathYController.calculate(pose.getY(), sample.y);
    targetSpeeds.omegaRadiansPerSecond +=
        pathThetaController.calculate(pose.getRotation().getRadians(), sample.heading);

    RJLog.log(
        "Drive/Path/Error", sample.getPose().getTranslation().getDistance(pose.getTranslation()));
    RJLog.log("Drive/Path/Target", sample.getPose());
    RJLog.log("Drive/Path/Speeds", sample.getChassisSpeeds());
    RJLog.log(
        "Drive/Path/MeasuredSpeeds",
        ChassisSpeeds.fromRobotRelativeSpeeds(getState().Speeds, pose.getRotation()));
    RJLog.log("Drive/Path/SpeedsWithPID", targetSpeeds);

    setControl(
        applyFieldSpeeds
            .withSpeeds(targetSpeeds)
            .withWheelForceFeedforwardsX(sample.moduleForcesX())
            .withWheelForceFeedforwardsY(sample.moduleForcesY()));
  }

  public Command HoldState(Pose2d pose, ChassisSpeeds speeds) {
    return applyRequest(() -> holdState.withTargetPose(pose).withSpeeds(speeds))
        .withName("Drive::HoldState");
  }

  public Command LockWheels() {
    return applyRequest(() -> brake).withName("Drive::LockWheels");
  }

  public Command teleopCommand(
      DriverControls driver,
      TriggerSelector<Rotation2d> headingSnapSelector,
      BooleanSupplier visionEnabled,
      BooleanSupplier sprint,
      TriggerSelector<Translation2d> centerOfRotationSelector) {
    return applyRequest(
            () ->
                teleop(
                    driver,
                    headingSnapSelector.get(),
                    visionEnabled.getAsBoolean(),
                    sprint.getAsBoolean(),
                    centerOfRotationSelector.get()))
        .withName("Drive::Teleop");
  }

  public SwerveRequest teleop(
      DriverControls driver,
      Rotation2d headingSnap,
      boolean visionEnabled,
      boolean sprint,
      Translation2d centerOfRotation) {

    var fullSpeed = !visionEnabled || sprint;

    // Heading snaps
    if (headingSnap != null) {
      headingSnap = AllianceFlipUtil.rotate(headingSnap);

      return headingSnap(driver, headingSnap, fullSpeed, centerOfRotation);
    }

    return manualRotation(driver, fullSpeed, centerOfRotation);
  }

  public SwerveRequest manualRotation(
      DriverControls driver, boolean fullSpeed, Translation2d centerOfRotation) {
    var input = driver.fieldCentric(fullSpeed, !inAllianceZone());
    if (driver.shouldUseDPad()) {
      input = driver.dpadControls(fullSpeed);
    }

    RJLog.log("Drive/Input", input);

    return fieldCentric
        .withVelocityX(input.vxMetersPerSecond)
        .withVelocityY(input.vyMetersPerSecond)
        .withRotationalRate(input.omegaRadiansPerSecond)
        .withCenterOfRotation(centerOfRotation);
  }

  public SwerveRequest headingSnap(
      DriverControls driver, Rotation2d target, boolean fullSpeed, Translation2d centerOfRotation) {
    target = AllianceFlipUtil.rotate(target);
    var input = driver.fieldCentric(fullSpeed, !inAllianceZone());
    if (driver.shouldUseDPad()) {
      input = driver.dpadControls(fullSpeed);
    }

    if (inAllianceZone()) {
      fieldCentricFacingAngle.withMaxAbsRotationalRate(
          RotationsPerSecond.of(MaxAZRotationalRate.get()));
    } else {
      fieldCentricFacingAngle.withMaxAbsRotationalRate(RotationsPerSecond.of(1.0));
    }

    return fieldCentricFacingAngle
        .withVelocityX(input.vxMetersPerSecond)
        .withVelocityY(input.vyMetersPerSecond)
        .withTargetDirection(target)
        .withCenterOfRotation(centerOfRotation);
  }

  private DoubleSubscriber MaxAZRotationalRate = DogLog.tunable("Drive/MaxAZHeadingLockRate", 0.6);

  /**
   * Runs the SysId Quasistatic test in the given direction for the routine specified by {@link
   * #m_sysIdRoutineToApply}.
   *
   * @param direction Direction of the SysId Quasistatic test
   * @return Command to run
   */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return m_sysIdRoutineToApply.quasistatic(direction).withName("Drive::sysidQuasistatic");
  }

  /**
   * Runs the SysId Dynamic test in the given direction for the routine specified by {@link
   * #m_sysIdRoutineToApply}.
   *
   * @param direction Direction of the SysId Dynamic test
   * @return Command to run
   */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return m_sysIdRoutineToApply.dynamic(direction).withName("Drive::sysidDynamic");
  }

  public Distance distanceTo(Translation2d point) {
    return Meters.of(getState().Pose.getTranslation().getDistance(point));
  }

  public Command resetYawCommand() {
    return Commands.runOnce(this::resetYaw).withName("Drive::ResetYaw");
  }

  public void resetYaw() {
    setOperatorPerspectiveForward(getState().Pose.getRotation());
  }

  public boolean isReady(Angle angularTolerance) {
    return isReady(Meters.of(Double.MAX_VALUE), angularTolerance);
  }

  public boolean isReady(Distance linearTolerance, Angle angularTolerance) {
    if (m_requestToApply == fieldCentric) {
      return true;
    } else if (m_requestToApply == robotCentric) {
      return true;
    } else if (m_requestToApply == brake) {
      return true;
    } else if (m_requestToApply == fieldCentricFacingAngle) {
      return fieldCentricFacingAngle.HeadingController.getPositionError()
          < angularTolerance.in(Radians);
    } else if (m_requestToApply == robotCentricFacingAngle) {
      return robotCentricFacingAngle.HeadingController.getPositionError()
          < angularTolerance.in(Radians);
    } else if (m_requestToApply == holdState) {
      holdState.Controller.setTolerance(
          new Pose2d(linearTolerance, linearTolerance, new Rotation2d(angularTolerance)));
      return holdState.Controller.atReference();
    } else if (m_requestToApply == followTrajectory) {
      followTrajectory.Controller.setTolerance(
          new Pose2d(linearTolerance, linearTolerance, new Rotation2d(angularTolerance)));
      return followTrajectory.Controller.atReference();
    } else if (m_requestToApply == fieldCentricFacingPoint) {
      return fieldCentricFacingPoint.HeadingController.getPositionError()
          < angularTolerance.in(Radians);
    } else if (m_requestToApply == robotCentricFacingPoint) {
      return robotCentricFacingPoint.HeadingController.getPositionError()
          < angularTolerance.in(Radians);
    }

    return false;
  }

  @Override
  public void periodic() {
    DogLog.time("Timing/periodic_Drive");

    setOperatorPerspectiveForward(
        alliance.get() == Alliance.Red
            ? kRedAlliancePerspectiveRotation
            : kBlueAlliancePerspectiveRotation);

    if (DriverStation.isDisabled()) {
      resetYaw();
    }

    // updateLocalization();

    DogLog.timeEnd("Timing/periodic_Drive");
  }

  /**
   * Registers drive and steer motors with the power consumption tracker, grouped by responsibility
   * (all drive motors together, all steer motors together).
   */
  public void registerPowerConsumption(PowerConsumptionTracker tracker) {
    var modules = getModules();
    var driveMotors = new TalonFX[modules.length];
    var steerMotors = new TalonFX[modules.length];
    for (int i = 0; i < modules.length; i++) {
      var module = getModule(i);
      driveMotors[i] = (TalonFX) module.getDriveMotor();
      steerMotors[i] = (TalonFX) module.getSteerMotor();
    }
    tracker.registerGroup("Drive/DriveMotors", CompTunerConstants.kCANBus, driveMotors);
    tracker.registerGroup("Drive/SteerMotors", CompTunerConstants.kCANBus, steerMotors);
  }

  public void refreshAlert() {
    for (int i = 0; i < getModules().length; i++) {
      var module = getModule(i);
      var driveMotor = module.getDriveMotor();
      var driveHealthy = driveMotor.isConnected(); // && driveMotor.getFaultField().getValue() == 0;

      var steerMotor = module.getSteerMotor();
      var steerHealthy = steerMotor.isConnected(); // && steerMotor.getFaultField().getValue() == 0;

      moduleAlerts[i].set(!(driveHealthy && steerHealthy));
    }

    var pigeon = getPigeon2();
    var pigeonHealthy = pigeon.isConnected() && pigeon.getFaultField().getValue() == 0;

    pigeonAlert.set(!pigeonHealthy);
  }

  @Override
  public void addVisionMeasurement(
      Pose2d estimate, double time, Matrix<N3, N1> visionMeasurementStdDevs) {
    super.addVisionMeasurement(estimate, Utils.fpgaToCurrentTime(time), visionMeasurementStdDevs);
  }

  private void startSimThread() {
    m_lastSimTime = Utils.getCurrentTimeSeconds();

    /* Run simulation at a faster rate so PID gains behave more reasonably */
    m_simNotifier =
        new Notifier(
            () -> {
              final double currentTime = Utils.getCurrentTimeSeconds();
              double deltaTime = currentTime - m_lastSimTime;
              m_lastSimTime = currentTime;

              /* use the measured time delta, get battery voltage from WPILib */
              updateSimState(deltaTime, RobotController.getBatteryVoltage());
            });
    m_simNotifier.startPeriodic(kSimLoopPeriod);
  }

  public Command pathToPosePathfindCommand(Pose2d pose, Distance backoff) {
    var backoffTransform =
        new Transform2d(new Translation2d(backoff.unaryMinus(), Inches.zero()), Rotation2d.kZero);
    var pathfindTarget = pose.plus(backoffTransform);

    var waypoints = PathPlannerPath.waypointsFromPoses(pathfindTarget, pose);
    var path =
        new PathPlannerPath(
            waypoints,
            ppConstraints,
            new IdealStartingState(1, pathfindTarget.getRotation()),
            new GoalEndState(0, pose.getRotation()));

    return new PathfindThenFollowPath(
            path,
            ppConstraints,
            () -> getState().Pose,
            () -> getState().Speeds,
            (speeds, feedforwards) ->
                setControl(
                    applyRobotSpeeds
                        .withSpeeds(speeds)
                        .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                        .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())),
            new PPHolonomicDriveController(translationConstants, rotationConstants),
            ppRobotConfig,
            () -> false,
            this)
        .andThen(HoldState(pose, new ChassisSpeeds()))
        .withName(String.format("Drive::PathToPose"));
  }

  public Command pathToPoseCommand(Pose2d target) {
    return AutoBuilder.pathfindToPose(target, ppConstraints)
        .withName(String.format("Drive::PathToPose(%s)", target));
  }

  private Transform2d poseTolerance =
      new Transform2d(Inches.of(1), Inches.of(1), new Rotation2d(Degrees.of(5)));

  private Transform2d BargePoseTolerance =
      new Transform2d(Inches.of(6), Inches.of(95), new Rotation2d(Degrees.of(45)));

  public boolean IsAtPose(Pose2d target) {
    return IsAtPose(target, poseTolerance);
  }

  public boolean IsAtPoseBarge(Pose2d target) {
    return IsAtPose(target, BargePoseTolerance);
  }

  public boolean IsAtPose(Pose2d target, Transform2d tolerance) {

    var currentPose = getState().Pose;
    var error = target.minus(currentPose);

    RJLog.log("Drive/IsAtPose/X", error.getMeasureX().abs(Inches));
    RJLog.log("Drive/IsAtPose/Y", error.getMeasureY().abs(Inches));
    RJLog.log("Drive/IsAtPose/Theta", error.getRotation().getMeasure().abs(Degrees));

    var isAtPose =
        error.getTranslation().getNorm() < tolerance.getTranslation().getNorm()
            && abs(error.getRotation().getDegrees()) < tolerance.getRotation().getDegrees();

    RJLog.log("Drive/IsAtPose/Result", isAtPose);
    // SmartDashboard.putBoolean("Drive/IsAtPose/Result", isAtPose);

    return isAtPose;
  }

  /**
   * Returns true when the drivetrain's current pose is classified as the BUMP zone. This
   * centralizes the bump detection logic so callers don't need to call ZoneDetector.of(...)
   */
  public boolean onBump() {
    return ZoneDetector.of(getState().Pose) == ZoneDetector.Zone.BUMP;
  }

  public RepulsorFieldPlanner repulsor = new RepulsorFieldPlanner();

  public Command pathToPoseRepulsorCommand(
      Pose2d target, Function<SwerveDriveState, Rotation2d> headingOverride) {

    var approachTolerance =
        new Transform2d(Meters.of(1.5), Meters.zero(), new Rotation2d(Degrees.of(180)));
    var convergeTolerance =
        new Transform2d(Inches.of(12), Inches.zero(), new Rotation2d(Degrees.of(180)));

    return sequence(
            run(() -> {
                  var state = getState();
                  var orientation = headingOverride.apply(state);

                  var input =
                      repulsor.sampleField(
                          state.Pose.getTranslation(),
                          target.getTranslation(),
                          orientation,
                          // TODO this needs to respect SOTM limits
                          CompTunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
                          2.5);

                  followPath(input);
                })
                .until(() -> IsAtPose(target, approachTolerance)),
            defer(
                    () -> {
                      if (IsAtPose(target, convergeTolerance)) {
                        return none();
                      }

                      var state = getState();
                      var fieldRelativeSpeeds =
                          ChassisSpeeds.fromRobotRelativeSpeeds(
                              state.Speeds, state.Pose.getRotation());

                      var linearSpeeds =
                          new Translation2d(
                              fieldRelativeSpeeds.vxMetersPerSecond,
                              fieldRelativeSpeeds.vyMetersPerSecond);

                      var waypoints =
                          PathPlannerPath.waypointsFromPoses(
                              new Pose2d(state.Pose.getTranslation(), linearSpeeds.getAngle()),
                              target);
                      var path =
                          new PathPlannerPath(
                              waypoints,
                              ppConstraints,
                              new IdealStartingState(
                                  linearSpeeds.getNorm(), getState().Pose.getRotation()),
                              new GoalEndState(0, target.getRotation()));
                      return new FollowPathCommand(
                              path,
                              () -> getState().Pose,
                              () -> getState().Speeds,
                              (speeds, feedforwards) ->
                                  setControl(
                                      applyRobotSpeeds
                                          .withSpeeds(speeds)
                                          .withWheelForceFeedforwardsX(
                                              feedforwards.robotRelativeForcesXNewtons())
                                          .withWheelForceFeedforwardsY(
                                              feedforwards.robotRelativeForcesYNewtons())),
                              new PPHolonomicDriveController(
                                  translationConstants, rotationConstants),
                              ppRobotConfig,
                              () -> false,
                              this)
                          .withName("AutoAlignFinalApproachInner");
                    })
                .unless(() -> IsAtPose(target, convergeTolerance))
                .withName("AutoAlignFinalApproach"),
            HoldState(target, new ChassisSpeeds()))
        .withName("Drive::PathToPoseRepulsor");
  }
}
