// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.wpilibj2.command.Commands.*;

import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.commands.DriveCommands;
import frc.robot.constants.Constants;
import frc.robot.constants.Constants.AimConfig;
import frc.robot.constants.Constants.ControlsConfig;
import frc.robot.constants.Constants.DyeRotorConfig;
import frc.robot.constants.Constants.HoodConfig;
import frc.robot.constants.Constants.IntakeConfig;
import frc.robot.constants.Constants.IntakeDeployConfig;
import frc.robot.constants.Constants.ShooterConfig;
import frc.robot.constants.Constants.TurretConfig;
import frc.robot.constants.FieldConstants;
import frc.robot.constants.VisionConstants;
import frc.robot.generated.CompTunerConstants;
import frc.robot.generated.ShooterInterpolator;
import frc.robot.generated.ShooterInterpolator.ShotConfiguration;
import frc.robot.lib.AllianceFlipUtil;
import frc.robot.lib.PowerConsumptionTracker;
import frc.robot.lib.RJLog;
import frc.robot.lib.TriggerSelector;
import frc.robot.lib.TriggerSelector.Entry;
import frc.robot.lib.gtsam.GtsamInterface;
import frc.robot.model.AimSystem;
import frc.robot.model.AimSystem.AimResult;
import frc.robot.oi.CommandGuliKitController;
import frc.robot.oi.ControlMode;
import frc.robot.oi.ControlModeManager;
import frc.robot.oi.DriverControls;
import frc.robot.oi.OperatorControls;
import frc.robot.sim.FuelTrajectories;
import frc.robot.subsystems.Drive;
import frc.robot.subsystems.DyeRotor;
import frc.robot.subsystems.DyeRotorRollers;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.IntakeDeploy;
import frc.robot.subsystems.LEDs;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Turret;
import frc.robot.subsystems.vision.Vision;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public class RobotContainer {
  // Constants
  private static final double MAX_ANGULAR_RATE_ROTATIONS_PER_SECOND = 0.75;
  private static final double PROJECTILE_HEIGHT_INCHES = 30.0;

  // Configuration
  private final ControlsConfig controlsConfig = ControlsConfig.DEFAULT;

  // Drive configuration
  private final double maxSpeed = CompTunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  private final double maxAngularRate =
      RotationsPerSecond.of(MAX_ANGULAR_RATE_ROTATIONS_PER_SECOND).in(RadiansPerSecond);

  // Controllers
  public final CommandGuliKitController driver = new CommandGuliKitController(0);
  public final CommandGuliKitController operator = new CommandGuliKitController(1);

  // Control systems
  private final DriverControls driverControls = new DriverControls(driver.getHID(), controlsConfig);
  private final OperatorControls operatorControls =
      new OperatorControls(operator.getHID(), controlsConfig);
  public final ControlModeManager controlModeManager = new ControlModeManager(controlsConfig);

  // Hardware managers
  public final CanBusManager canBusManager = new CanBusManager();
  public final TargetStorage targetStorage = new TargetStorage();
  public final PowerConsumptionTracker powerTracker = new PowerConsumptionTracker(canBusManager);

  public final GtsamInterface gtsam =
      new GtsamInterface("opi_gtsam_localizer", List.of(VisionConstants.cameraNames));
  // Selects a heading lock based on driver paddles
  public final TriggerSelector<Rotation2d> headingSnapSelector;
  // Selects a feed target based on operator bumpers
  public final TriggerSelector<Supplier<Translation3d>> feedTargetSelector;
  public final TriggerSelector<Supplier<Translation3d>> deepFeedTargetSelector;
  // Selects a feed preset based on operator buttons
  public final TriggerSelector<Translation2d> feedPresetSelector;
  // Selects a score preset based on operator buttons
  public final TriggerSelector<Translation2d> scorePresetSelector;

  public final TriggerSelector<Translation2d> centerOfRotationSelector;

  // Subsystems
  public final Drive drivetrain = Constants.createDrivetrain(gtsam);
  public final Vision vision =
      VisionConstants.getVisionSystem(
          gtsam, () -> drivetrain.getState().Pose, drivetrain::addVisionMeasurement);
  public final Turret turret = new Turret(TurretConfig.getConfig(), canBusManager);
  public final Hood hood = new Hood(HoodConfig.getConfig(), canBusManager);
  public final Shooter shooter = new Shooter(ShooterConfig.getConfig(), canBusManager);
  public final Intake intake = new Intake(IntakeConfig.getConfig(), canBusManager);
  public final IntakeDeploy intakeDeploy =
      new IntakeDeploy(IntakeDeployConfig.getConfig(), canBusManager);
  public final DyeRotor dyerotor = new DyeRotor(DyeRotorConfig.getConfig(), canBusManager);
  public final DyeRotorRollers rotorRollers =
      new DyeRotorRollers(DyeRotorConfig.getConfig(), canBusManager);
  public final LEDs leds = new LEDs(Constants.LEDConfig.COMP);

  public final Autos autos =
      new Autos(
          drivetrain,
          intake,
          controlModeManager,
          this::autonFeedUntilJam,
          this::enabled,
          this.shouldFire(),
          targetStorage,
          intakeDeploy,
          dyerotor);

  public final HubTrigger hubTrigger = new HubTrigger();

  // Aim system
  public final ShooterInterpolator hubParameters = ShooterInterpolator.HubConfig();
  public final ShooterInterpolator feedParameters = ShooterInterpolator.FeedConfig();
  public final AimSystem aimSystem = new AimSystem(drivetrain, shooter, hood, turret);
  public final FuelTrajectories fuelTrajectories = new FuelTrajectories();

  // Telemetry
  private final Telemetry logger = new Telemetry(maxSpeed);

  // Aim system telemetry (NT struct types for compound values)
  // private final NetworkTableInstance nt = NetworkTableInstance.getDefault();
  // private final NetworkTable aimNt =
  //     nt.getTable("SmartDashboard").getSubTable("AimSystem").getSubTable("SOTM");
  // private final DoublePublisher aimDistancePub =
  //     nt.getTable("SmartDashboard").getSubTable("AIM").getDoubleTopic("Distance").publish();
  // private final StringPublisher aimTargetNamePub = aimNt.getStringTopic("TargetName").publish();
  // private final StringPublisher aimStatePub = aimNt.getStringTopic("State").publish();
  // private final IntegerPublisher aimIterationsPub =
  // aimNt.getIntegerTopic("Iterations").publish();
  // private final DoublePublisher aimHoodAnglePub = aimNt.getDoubleTopic("hood_angle").publish();
  // private final DoublePublisher aimTurretAnglePub =
  // aimNt.getDoubleTopic("turret_angle").publish();
  // private final DoublePublisher aimLaunchSpeedPub =
  // aimNt.getDoubleTopic("launch_speed").publish();
  // private final DoublePublisher aimTimeToGoalPub =
  // aimNt.getDoubleTopic("time_to_goal").publish();
  // private final DoublePublisher aimDistanceSotmPub = aimNt.getDoubleTopic("Distance").publish();
  // private final StructPublisher<Pose2d> aimOriginPub =
  //     aimNt.getStructTopic("Origin", Pose2d.struct).publish();
  // private final StructPublisher<ChassisSpeeds> aimSpeedsPub =
  //     aimNt.getStructTopic("Speeds", ChassisSpeeds.struct).publish();
  // private final StructPublisher<Pose3d> aimTargetPub =
  //     aimNt.getStructTopic("Target", Pose3d.struct).publish();
  // private final StructPublisher<Pose3d> aimRealTargetPub =
  //     aimNt.getStructTopic("Real_Target", Pose3d.struct).publish();
  // private final StructPublisher<Pose3d> aimTurretAndHoodPub =
  //     aimNt.getStructTopic("TurretAndHood", Pose3d.struct).publish();
  // private final BooleanPublisher aimValidPub = aimNt.getBooleanTopic("Valid").publish();
  // private final DoublePublisher aimFuelPerSecondPub =
  //     aimNt.getDoubleTopic("fuelPerSecond").publish();

  // Tunable parameters
  private final DoubleSubscriber launchVelocity =
      DogLog.tunable("Shooter/LaunchVelocityFeetPerSecond", 0.0);
  private final DoubleSubscriber hoodAngle = DogLog.tunable("Hood/TargetAngleDegrees", 0.0);

  /**
   * Deep feed selection in <b>blue alliance field coordinates</b> ({@code Y}, meters): above {@link
   * #deepTargetHysteresisUpperY} selects the <b>higher-{@code Y}</b> corner; below {@link
   * #deepTargetHysteresisLowerY} selects the <b>lower-{@code Y}</b> corner. Between the two, the
   * last choice is held.
   *
   * <p>Corner naming vs driver station: the lower-{@code Y} corner is <b>driver left on blue</b>;
   * the higher-{@code Y} corner is <b>driver right on blue</b>. On <b>red</b>, driver left
   * corresponds to the higher-{@code Y} blue-frame corner and driver right to the lower-{@code Y}
   * corner (same physical corners, mirrored perspective).
   */
  private final DoubleSubscriber deepFeedTargetHysteresisWidth =
      DogLog.tunable("Aim/DeepFeedTargetHysteresisWidth", FieldConstants.Hub.width, Meters);

  /**
   * Latched corner: {@code true} = higher {@code Y} in blue frame ({@link
   * TargetStorage#getDeepLeftFeedTarget}) — blue driver right / red driver left. {@code false} =
   * lower {@code Y} ({@link TargetStorage#getDeepRightFeedTarget}) — blue driver left / red driver
   * right.
   */
  private boolean deepFeedUseUpperYCorner = true;

  private boolean deepFeedHysteresisInitialized = false;

  // Aim system parameters
  private final Translation3d hubGoal = new Translation3d(4.632, 4.02336, Units.inchesToMeters(72));
  private final Translation3d feedGoal = new Translation3d(3.5, 2.0, Units.inchesToMeters(0));

  // Projectile tracking
  private double lastFireTime = 0.0;

  public RobotContainer() {
    headingSnapSelector =
        new TriggerSelector<Rotation2d>(
            List.of(
                new Entry<Rotation2d>(
                    driver.x(), Rotation2d.fromDegrees(45.0 + 45.0)), // Forward Right
                new Entry<Rotation2d>(
                    driver.a(), Rotation2d.fromDegrees(135.0 + 45.0)), // Rear Right
                new Entry<Rotation2d>(
                    driver.y(), Rotation2d.fromDegrees(-45.0 + 45.0)), // Forward Left
                new Entry<Rotation2d>(
                    driver.b(), Rotation2d.fromDegrees(-135.0 + 45.0)), // Rear Left
                new Entry<Rotation2d>(driver.leftStick(), Rotation2d.fromDegrees(90.0)), // West
                new Entry<Rotation2d>(driver.rightStick(), Rotation2d.fromDegrees(-90.0)))); // East
    feedTargetSelector =
        new TriggerSelector<Supplier<Translation3d>>(
            List.of(
                new Entry<Supplier<Translation3d>>(
                    operator.leftBumper(),
                    () -> targetStorage.getLeftFeedTarget(drivetrain.getState().Pose)), // Left Feed
                new Entry<Supplier<Translation3d>>(
                    operator.rightBumper(),
                    () ->
                        targetStorage.getRightFeedTarget(drivetrain.getState().Pose)) // Right Feed
                ));
    deepFeedTargetSelector =
        new TriggerSelector<Supplier<Translation3d>>(
            List.of(
                new Entry<Supplier<Translation3d>>(
                    operator.leftBumper(),
                    () ->
                        targetStorage.getDeepLeftFeedTarget(
                            drivetrain.getState().Pose)), // Left Feed
                new Entry<Supplier<Translation3d>>(
                    operator.rightBumper(),
                    () ->
                        targetStorage.getDeepRightFeedTarget(
                            drivetrain.getState().Pose)) // Right Feed
                ));
    feedPresetSelector =
        new TriggerSelector<Translation2d>(
            List.of(
                new Entry<Translation2d>(
                    operator.x(),
                    new Translation2d(8.5, FieldConstants.fieldWidth / 2)), // Midfield Feed Preset
                new Entry<Translation2d>(
                    operator.a(),
                    new Translation2d(13.2, FieldConstants.fieldWidth / 2)) // Far Feed Preset
                ));
    scorePresetSelector =
        new TriggerSelector<Translation2d>(
            List.of(
                new Entry<Translation2d>(
                    operator.povUp(), new Translation2d(3.5, 4.0)), // Hub Preset
                new Entry<Translation2d>(
                    operator.povLeft(), new Translation2d(3.6, 6.6)), // Midrange Preset
                new Entry<Translation2d>(
                    operator.povRight(), new Translation2d(1.1, 4.6)), // Tower Preset
                new Entry<Translation2d>(
                    operator.povDown(), new Translation2d(0.6, 0.7)) // Corner Preset
                ));
    centerOfRotationSelector =
        new TriggerSelector<Translation2d>(
            List.of(
                new Entry<Translation2d>(
                    // Hold left -> Front Left Bumper Corner
                    driver.leftBumper(),
                    new Translation2d(
                        Units.inchesToMeters(32.5 / 2.0), Units.inchesToMeters(34.5 / 2.0))),
                // Hold right -> Front Right Bumper Corner
                new Entry<Translation2d>(
                    driver.rightBumper(),
                    new Translation2d(
                        Units.inchesToMeters(32.5 / 2.0), Units.inchesToMeters(-34.5 / 2.0))),
                // Double tap & hold left -> Rear Left Bumper Corner
                new Entry<Translation2d>(
                    driver.leftBumper().multiPress(2, 0.3),
                    new Translation2d(
                        Units.inchesToMeters(-32.5 / 2.0), Units.inchesToMeters(34.5 / 2.0))),
                // Double tap & hold right -> Rear right Bumper Corner
                new Entry<Translation2d>(
                    driver.rightBumper().multiPress(2, 0.3),
                    new Translation2d(
                        Units.inchesToMeters(-32.5 / 2.0), Units.inchesToMeters(-34.5 / 2.0))),
                // Default CoR is Geometric Center
                new Entry<Translation2d>(new Trigger(() -> true), new Translation2d(0, 0))));
    configureBindings();

    // Register all subsystem motors with power consumption tracker
    drivetrain.registerPowerConsumption(powerTracker);
    turret.registerPowerConsumption(powerTracker);
    hood.registerPowerConsumption(powerTracker);
    shooter.registerPowerConsumption(powerTracker);
    intake.registerPowerConsumption(powerTracker);
    intakeDeploy.registerPowerConsumption(powerTracker);
    dyerotor.registerPowerConsumption(powerTracker);
    rotorRollers.registerPowerConsumption(powerTracker);

    // configureExtraAutos();
    SmartDashboard.putData("Auton", autos.autoChooser);
  }

  private void configureExtraAutos() {
    autos.autoChooser.addCmd(
        "[Drive] Wheel Radius Characterization",
        () -> DriveCommands.wheelRadiusCharacterization(drivetrain));

    autos.autoChooser.addCmd(
        "[Drive] translation sysID1", () -> drivetrain.sysIdQuasistatic(Direction.kForward));
    autos.autoChooser.addCmd(
        "[Drive] translation sysID2", () -> drivetrain.sysIdQuasistatic(Direction.kReverse));
    autos.autoChooser.addCmd(
        "[Drive] translation sysID3", () -> drivetrain.sysIdDynamic(Direction.kForward));
    autos.autoChooser.addCmd(
        "[Drive] translation sysID4", () -> drivetrain.sysIdDynamic(Direction.kReverse));

    autos.addDriveRoutines();
  }

  private boolean blind = false;
  private boolean enabled = false;

  public void enable() {
    enabled = true;
  }

  public void disable() {
    enabled = false;
  }

  public boolean enabled() {
    return enabled;
  }

  BooleanSubscriber enableOverride =
      DogLog.tunable("Controls/Enabled", false, val -> this.enabled = val);
  BooleanSubscriber sprintOverride = DogLog.tunable("Controls/Sprint", false);
  DoubleSubscriber timeInHub = DogLog.tunable("HubTrigger/TimeInHub", 1.0);

  BooleanSubscriber devMode = DogLog.tunable("Controls/DevMode", false);

  public Trigger xor(BooleanSupplier A, BooleanSupplier B) {
    return new Trigger(() -> A.getAsBoolean() ^ B.getAsBoolean());
  }

  public void updateLEDs() {
    var defaultMode = controlModeManager.getCurrentMode().equals(ControlMode.DEFAULT_MODE);

    var shooterAtSpeed = shooter.canFire();
    var turretOK =
        turret.turretReady(
            targetStorage.getHubConfig().real_target().toTranslation2d(),
            targetStorage.getHubConfig().target().toTranslation2d(),
            drivetrain.getState().Speeds,
            drivetrain.getState().Pose.getRotation(),
            Degrees.zero(),
            AimConfig.DEFAULT.LagConstant().get(),
            drivetrain.inAllianceZone());

    var rotorJammed = dyerotor.rotorStalled();

    var rollerJammed = rotorRollers.rollersStalled();

    var firing = shouldFire().getAsBoolean();

    var intakeJammed = intake.intakeJammed();

    leds.updateCANdle(
        intakeJammed, defaultMode, turretOK, shooterAtSpeed, rotorJammed, rollerJammed, firing);
  }

  public Trigger shouldFire() {

    var turretOkTrigger =
        new Trigger(
            () ->
                turret.turretReady(
                    targetStorage.getHubConfig().real_target().toTranslation2d(),
                    targetStorage.getHubConfig().target().toTranslation2d(),
                    drivetrain.getState().Speeds,
                    drivetrain.getState().Pose.getRotation(),
                    Degrees.zero(),
                    AimConfig.DEFAULT.LagConstant().get(),
                    drivetrain.inAllianceZone()));

    var turretOverrideTrigger =
        turretOkTrigger
            .negate()
            .and(() -> !turret.isInMotionMagic())
            .debounce(0.5)
            .and(RobotModeTriggers.autonomous());

    return new Trigger(
        () -> {
          DogLog.time("Timing/shouldFire");
          var lagConstant = AimConfig.DEFAULT.LagConstant().get();
          var shotConfig = targetStorage.getHubConfig();
          var timeOfFlight = shotConfig.shot_config().time_of_flight().in(Seconds);
          var turretOK = turretOkTrigger.getAsBoolean();

          RJLog.log(
              "isHubActive", hubTrigger.isHubActive(lagConstant, timeOfFlight, timeInHub.get()));
          RJLog.log("shouldFire/validConfig", shotConfig.valid());
          RJLog.log("shouldFire/turretOK", turretOK);
          // SmartDashboard.putBoolean("shouldFire/validConfig", shotConfig.valid());
          // SmartDashboard.putBoolean("shouldFire/turretOK", turretOK);
          DogLog.time("Timing/shouldFire");

          RJLog.log("shouldFire/turretOverrideTrigger", turretOverrideTrigger.getAsBoolean());

          var flywheelOK = shooter.canFire();
          RJLog.log("Shooter/canFire", flywheelOK);

          return shotConfig.valid()
              && (turretOK || turretOverrideTrigger.getAsBoolean())
              && !drivetrain.underTower()
              && !drivetrain.onBump()
              && (flywheelOK || !drivetrain.inAllianceZone());
          // && hubTrigger.isHubActive(lagConstant, timeOfFlight, timeInHub.get());
        });
  }

  private void configureBindings() {
    RobotModeTriggers.autonomous()
        .whileTrue(
            DogLog.time(
                "Timing/Auton_SelectedCommand_240",
                autos.getAutonomousCommand().withName("Auton::SelectedCommand")));

    // RobotModeTriggers.autonomous().whileTrue(shooter.sysidShooter());
    /* --------------- Mode Triggers --------------- */
    // Robot Enable
    RobotModeTriggers.autonomous().onTrue(DogLog.time("Timing/Enable_245", runOnce(this::enable)));

    RobotModeTriggers.teleop()
        .and(operator.b())
        .onTrue(DogLog.time("Timing/Enable_249", runOnce(this::enable)));
    RobotModeTriggers.teleop()
        .and(DriverStation::isFMSAttached)
        .onTrue(DogLog.time("Timing/Enable_252", runOnce(this::enable)));

    RobotModeTriggers.disabled()
        .onTrue(DogLog.time("Timing/Disable_255", runOnce(this::disable).ignoringDisable(true)));

    // Toggle Vision
    // operator.back().onTrue(DogLog.time("Timing/ToggleBlind_258", runOnce(() -> blind = !blind)));

    // Mode Bindings
    var sprintButton = driver.rightTrigger();
    var pauseButton = xor(operator.rightTrigger(), devMode);
    var turboButton = operator.leftTrigger();

    var teleopTrigger = RobotModeTriggers.teleop();
    var enabledTrigger = new Trigger(() -> enabled);
    var blindTrigger = new Trigger(() -> blind);

    var sprintTrigger = blindTrigger.negate().and(sprintButton.or(sprintOverride));
    var pauseTrigger = blindTrigger.negate().and(sprintButton.negate()).and(pauseButton);
    var defaultTrigger = blindTrigger.negate().and(sprintButton.negate()).and(pauseButton.negate());

    teleopTrigger
        .and(enabledTrigger)
        .and(blindTrigger)
        .whileTrue(
            DogLog.time(
                "Timing/goToMode_BLIND_276", controlModeManager.goToMode(ControlMode.BLIND_MODE)));
    teleopTrigger
        .and(enabledTrigger)
        .and(sprintTrigger)
        .whileTrue(
            DogLog.time(
                "Timing/goToMode_SPRINT_282",
                controlModeManager.goToMode(ControlMode.SPRINT_MODE)));
    teleopTrigger
        .and(enabledTrigger)
        .and(pauseTrigger)
        .whileTrue(
            DogLog.time(
                "Timing/goToMode_PAUSE_287", controlModeManager.goToMode(ControlMode.PAUSE_MODE)));
    teleopTrigger
        .and(enabledTrigger)
        .and(defaultTrigger)
        .whileTrue(
            DogLog.time(
                "Timing/goToMode_DEFAULT_293",
                controlModeManager.goToMode(ControlMode.DEFAULT_MODE)));

    var blindMode = controlModeManager.isMode(ControlMode.BLIND_MODE).and(enabledTrigger);
    var sprintMode = controlModeManager.isMode(ControlMode.SPRINT_MODE).and(enabledTrigger);
    var pauseMode = controlModeManager.isMode(ControlMode.PAUSE_MODE).and(enabledTrigger);
    var defaultMode = controlModeManager.isMode(ControlMode.DEFAULT_MODE).and(enabledTrigger);

    enabledTrigger.whileTrue(
        DogLog.time("Timing/Controls_Enabled_301", run(() -> {}).withName("Controls::Enabled")));

    // Driver - Drive Controls
    drivetrain.setDefaultCommand(
        DogLog.time(
            "Timing/teleopCommand_307",
            drivetrain.teleopCommand(
                driverControls,
                headingSnapSelector,
                vision::enabled,
                sprintMode,
                centerOfRotationSelector)));
    drivetrain.registerTelemetry(
        state -> {
          logger.telemeterize(state, gtsam.getLatencyCompensatedPoseEstimate());
          drivetrain.publishToGtsam(state);
        });

    // Driver - Reset Forward
    // operator
    //     .start()
    //     .onTrue(
    //         DogLog.time(
    //             "Timing/seedFieldCentric_331",
    //             drivetrain.runOnce(() -> drivetrain.seedFieldCentric())));
    // Driver - Disable cameras
    // operator.back().toggleOnTrue(DogLog.time("Timing/vision_disable_334",
    // vision.disableCommand()));

    /* --------------- Disabled Mode --------------- */
    intake.setDefaultCommand(
        DogLog.time("Timing/intake_idle_336", intake.idle().ignoringDisable(true)));
    intakeDeploy.setDefaultCommand(
        DogLog.time("Timing/intakeDeploy_idle_338", intakeDeploy.idle().ignoringDisable(true)));
    dyerotor.setDefaultCommand(
        DogLog.time("Timing/dyerotor_idle_340", dyerotor.idle().ignoringDisable(true)));
    rotorRollers.setDefaultCommand(
        DogLog.time("Timing/rotorRollers_idle_342", rotorRollers.idle().ignoringDisable(true)));
    if (Constants.is_beta()) {
      turret.setDefaultCommand(DogLog.time("Timing/turret_idle_343", turret.brake()));
      hood.setDefaultCommand(
          DogLog.time("Timing/hood_idle_344", hood.brake().ignoringDisable(true)));

    } else {
      turret.setDefaultCommand(DogLog.time("Timing/turret_idle_343", turret.idle()));
      hood.setDefaultCommand(
          DogLog.time("Timing/hood_idle_344", hood.idle().ignoringDisable(true)));
    }
    shooter.setDefaultCommand(
        DogLog.time("Timing/shooter_idle_346", shooter.idle().ignoringDisable(true)));

    if (!Constants.is_beta()) {
      enabledTrigger
          .and(operator.leftStick())
          .onTrue(DogLog.time("Timing/hood_zero_302", hood.zero()))
          .onTrue(DogLog.time("Timing/turret_zero_373", turret.sync()));

      new Trigger(turret::isZeroed).onFalse(DogLog.time("Timing/turret_zero_375", turret.sync()));

      /* --------------- General Behaviors --------------- */
      // Idle while the robot is disabled. This ensures the configured
      // neutral mode is applied to the drive motors while disabled.
      RobotModeTriggers.disabled()
          .whileTrue(
              DogLog.time(
                  "Timing/stopCommand_323", drivetrain.stopCommand().ignoringDisable(true)));
      RobotModeTriggers.disabled()
          .whileTrue(DogLog.time("Timing/turret_brake_324", turret.brake()));
      RobotModeTriggers.disabled()
          .negate()
          .and(() -> !hood.isZeroed())
          .onTrue(DogLog.time("Timing/hood_zero_325", hood.zero()));
      RobotModeTriggers.disabled()
          .negate()
          .and(() -> !turret.isZeroed())
          .onTrue(DogLog.time("Timing/turret_zero_326", turret.sync()));

      /* --------------- Default Mode --------------- */

      defaultMode
          .and(driver.leftTrigger())
          .and(operator.back().negate())
          .whileTrue(DogLog.time("Timing/intake_poop_398", intake.poop()));
      defaultMode
          /* .and(() -> intakeDeploy.intakeReady()) */
          .and(RobotModeTriggers.teleop())
          .and(driver.leftTrigger().negate())
          .and(operator.back().negate())
          .whileTrue(DogLog.time("Timing/intake_351", intakeHandleJam()));
      defaultMode
          // .and(RobotModeTriggers.teleop())
          .and(operator.leftBumper().negate())
          .whileTrue(
              DogLog.time("Timing/intakeDeploy_goToIntake_353", intakeDeploy.goToIntakePosition()));

      defaultMode
          .and(operator.leftBumper())
          .whileTrue(
              DogLog.time(
                  "Timing/intakeDeploy_goToIntake_400",
                  intakeDeploy
                      .jostle()
                      .withTimeout(0.5)
                      .andThen(intakeDeploy.goToIntakePosition())));

      defaultMode
          .and(turret::isZeroed)
          .whileTrue(
              DogLog.time(
                  "Timing/turret_autoAim_361",
                  turret.autoAim(
                      drivetrain::getState, targetStorage, operatorControls::turretOffset)));

      defaultMode
          .and(hood::isZeroed)
          .whileTrue(DogLog.time("Timing/hood_autoAim_365", hood.autoAim(targetStorage)));

      defaultMode.whileTrue(
          DogLog.time("Timing/shooter_autoAim_368", shooter.autoAim(targetStorage, () -> true)));

      // defaultMode
      //     .and(shouldFire().negate())
      //     .whileTrue(DogLog.time("Timing/mixUntilJam_384", mixUntilJam()));

      var operatorForce = operator.rightBumper();

      defaultMode
          .and(shouldFire().or(operatorForce))
          .and(turboButton.negate())
          .and(RobotModeTriggers.teleop())
          .whileTrue(DogLog.time("Timing/feedUntilJam_389", feedUntilJam()));
      defaultMode
          .and(shouldFire().or(operatorForce))
          .and(turboButton)
          .and(RobotModeTriggers.teleop())
          .whileTrue(
              DogLog.time(
                  "Timing/turboFeedUntilJam_393",
                  turboFeedUntilJam().withTimeout(1.0).andThen(feedUntilJam())));

      pauseMode
          .and(driver.leftTrigger())
          .and(operator.back().negate())
          .whileTrue(DogLog.time("Timing/intake_398", intake.poop()));

      /* --------------- Paused Mode --------------- */

      pauseMode
          /* .and(() -> intakeDeploy.intakeReady()) */
          .and(RobotModeTriggers.teleop())
          .and(driver.leftTrigger().negate())
          .and(operator.back().negate())
          .whileTrue(DogLog.time("Timing/intake_398", intakeHandleJam()));
      pauseMode
          // .and(RobotModeTriggers.teleop())
          .whileTrue(
          DogLog.time("Timing/intakeDeploy_goToIntake_400", intakeDeploy.goToIntakePosition()));
      pauseMode
          /* .and(() -> intakeDeploy.intakeReady()) */
          .whileTrue(DogLog.time("Timing/mixUntilJam_403", mixUntilJam()));
      pauseMode
          .and(turret::isZeroed)
          .and(RobotModeTriggers.teleop())
          .whileTrue(
              DogLog.time(
                  "Timing/turret_autoAim_409",
                  turret.autoAim(
                      drivetrain::getState, targetStorage, operatorControls::turretOffset)));
      pauseMode
          .and(hood::isZeroed)
          .whileTrue(DogLog.time("Timing/hood_autoAim_412", hood.autoAim(targetStorage)));
      pauseMode
          .and(turret::isZeroed)
          .whileTrue(
              DogLog.time(
                  "Timing/shooter_autoAim_414", shooter.autoAim(targetStorage, () -> false)));

      /* --------------- Sprint Mode --------------- */
      sprintMode
          .and(driver.leftTrigger())
          .and(operator.back().negate())
          .whileTrue(DogLog.time("Timing/intake_398", intake.poop()));
      sprintMode
          .and(RobotModeTriggers.teleop())
          .and(driver.leftTrigger().negate())
          .and(operator.back().negate())
          .whileTrue(DogLog.time("Timing/intake_idle_419", intakeHandleJam()));
      sprintMode.whileTrue(
          DogLog.time("Timing/intakeDeploy_goToStow_420", intakeDeploy.goToIntakePosition()));
      sprintMode.whileTrue(DogLog.time("Timing/mixUntilJam_421", mixUntilJam()));
      sprintMode
          .and(turret::isZeroed)
          .whileTrue(
              DogLog.time(
                  "Timing/turret_autoAim_425",
                  turret.autoAim(
                      drivetrain::getState, targetStorage, operatorControls::turretOffset)));

      sprintMode
          .and(hood::isZeroed)
          .whileTrue(DogLog.time("Timing/hood_autoAim_428", hood.autoAim(targetStorage)));
      sprintMode.whileTrue(DogLog.time("Timing/shooter_idle_429", shooter.idle()));

      /* --------------- Blind Mode --------------- */
      blindMode
          /* .and(() -> intakeDeploy.intakeReady()) */
          .and(RobotModeTriggers.teleop())
          .and(operator.back().negate())
          .whileTrue(DogLog.time("Timing/intake_untilJam_434", intakeHandleJam()));
      blindMode.whileTrue(
          DogLog.time("Timing/intakeDeploy_goToIntake_436", intakeDeploy.goToIntakePosition()));
      blindMode
          /* .and(() -> intakeDeploy.intakeReady()) */
          .and(driver.leftTrigger().negate())
          .whileTrue(DogLog.time("Timing/mixUntilJam_440", mixUntilJam()));
      blindMode.whileTrue(DogLog.time("Timing/rotorRollers_mix_441", rotorRollers.mix()));
      blindMode
          .and(driver.leftTrigger())
          .whileTrue(DogLog.time("Timing/feedUntilJam_442", feedUntilJam()));
      blindMode
          .and(turret::isZeroed)
          .whileTrue(
              DogLog.time("Timing/turret_aimAt_444", turret.aimAt(operatorControls::turretOffset)));
      blindMode
          .and(hood::isZeroed)
          .whileTrue(DogLog.time("Timing/hood_autoAim_445", hood.autoAim(targetStorage)));
      blindMode
          .and(driver.rightTrigger().negate())
          .whileTrue(DogLog.time("Timing/shooter_idle_447", shooter.idle()));
      blindMode
          .and(driver.rightTrigger())
          .whileTrue(
              DogLog.time(
                  "Timing/shooter_autoAim_450", shooter.autoAim(targetStorage, () -> true)));
    }
  }

  public Command mix() {
    return dyerotor.mix().alongWith(rotorRollers.mix()).withName("Rotor_mix");
  }

  public Command mixUntilJam() {
    return waitSeconds(0.1)
        .andThen(waitUntil(dyerotor.mixJamDetected()))
        .deadlineFor(mix())
        .withName("Rotor_mixUntilJam");
  }

  public Command feed() {
    return dyerotor.feed().alongWith(rotorRollers.feed()).withName("Rotor_feed");
  }

  public Command feedUntilJam() {
    return feed(); // .until(dyerotor.feedJamDetected()).andThen(mix().withTimeout(1.0)).repeatedly();
  }

  public Command turboFeed() {
    return dyerotor.turbo().alongWith(rotorRollers.feed()).withName("Rotor_turboFeed");
  }

  public Command turboFeedUntilJam() {
    return turboFeed();
    // .until(dyerotor.feedJamDetected())
    // .andThen(mix().withTimeout(1.0))
    // .repeatedly();
  }

  public Command autonFeed(Supplier<AngularVelocity> feedPower) {
    return dyerotor
        .runRotorVelocity(feedPower)
        .alongWith(rotorRollers.feed())
        .withName("Rotor_autonFeed");
  }

  public Command autonFeedUntilJam(Supplier<AngularVelocity> feedPower) {
    return autonFeed(feedPower);
  }

  public Command intakeHandleJam() {
    return intake
        .intake()
        .until(intake.jamDetected())
        // .andThen(intake.poop().withTimeout(0.3))
        .repeatedly();
  }

  double lastLoopTime = 0.0;

  private void fireProjectile(
      AimResult shot, Pose2d drivePose, ChassisSpeeds driveSpeed, boolean scores) {

    var projectileHeight = Inches.of(PROJECTILE_HEIGHT_INCHES);
    var projectilePose =
        new Translation3d(
            drivePose.getTranslation().getMeasureX(),
            drivePose.getTranslation().getMeasureY(),
            projectileHeight);
    var projectileXyAngle = shot.turret_angle();
    var projectileSpeedXy =
        shot.shot_config().launch_velocity().in(MetersPerSecond)
            * Math.cos(shot.shot_config().pitch().in(Radians));
    var projectileLaunchSpeed = shot.shot_config().launch_velocity().in(MetersPerSecond);
    var projectileSpeedZ =
        Math.sqrt(
            projectileLaunchSpeed * projectileLaunchSpeed - projectileSpeedXy * projectileSpeedXy);
    var projectileSpeedX = projectileSpeedXy * projectileXyAngle.getCos();
    var projectileSpeedY = projectileSpeedXy * projectileXyAngle.getSin();
    var projectileSpeed =
        new Translation3d(
            projectileSpeedX + driveSpeed.vxMetersPerSecond,
            projectileSpeedY + driveSpeed.vyMetersPerSecond,
            projectileSpeedZ);

    fuelTrajectories.launch(
        projectilePose,
        projectileSpeed,
        shooter.getSpinForLaunchVelocity(shot.shot_config().launch_velocity()));
  }

  public void physics() {
    var now = Timer.getFPGATimestamp();
    fuelTrajectories.update(Seconds.of(now - lastLoopTime));
    lastLoopTime = now;
    RJLog.log("AimSystem/Fuel/trajectory", fuelTrajectories.getPositions());

    // Create an array of Pose3d out of the fuel positions and log them
    var positions = fuelTrajectories.getPositions();
    var pose3ds = new Pose3d[positions.length];
    for (int i = 0; i < positions.length; i++) {
      pose3ds[i] = new Pose3d(positions[i], new Rotation3d());
    }
    RJLog.log("AimSystem/Fuel/poses", pose3ds);
  }

  private boolean fire(
      double timeSinceShot, AimResult aimConfig, ChassisSpeeds robotSpeeds, Pose2d drivePose) {
    var feedRate = aimConfig.feed_rate(robotSpeeds).in(Hertz);
    if (timeSinceShot * feedRate > 1) {
      fireProjectile(aimConfig, drivePose, robotSpeeds, true);
      return true;
    }
    return false;
  }

  private final ChassisSpeeds stopped = new ChassisSpeeds();

  public void aimAtHub() {
    DogLog.time("Timing/AimAtHub");

    var driveState = drivetrain.getState();
    var robotPosition = new Translation3d(driveState.Pose.getTranslation());
    var robotVelocity =
        ChassisSpeeds.fromRobotRelativeSpeeds(driveState.Speeds, driveState.Pose.getRotation());

    var aimParameters = AimConfig.DEFAULT.toAimParameters();
    var target = targetStorage.getHubTarget();

    var firingState =
        aimSystem.aimAt(
            hubParameters,
            target,
            robotPosition,
            robotVelocity,
            aimParameters,
            doNotCompensate.getAsBoolean());
    targetStorage.setHubParameters(firingState);

    logAimSystemTelemetry(firingState, driveState.Pose, robotVelocity, "Hub");

    DogLog.timeEnd("Timing/AimAtHub");
  }

  public void aimAtDefaultFeed() {
    DogLog.time("Timing/AimAtDefaultFeed");

    var driveState = drivetrain.getState();
    var robotPosition = new Translation3d(driveState.Pose.getTranslation());
    var robotVelocity =
        ChassisSpeeds.fromRobotRelativeSpeeds(driveState.Speeds, driveState.Pose.getRotation());

    var aimParameters = AimConfig.DEFAULT.toAimParameters();
    var target = targetStorage.getFeedTarget(driveState.Pose);

    var firingState =
        aimSystem.aimAt(
            feedParameters,
            target,
            robotPosition,
            robotVelocity,
            aimParameters,
            doNotCompensate.getAsBoolean());
    targetStorage.setHubParameters(firingState);

    logAimSystemTelemetry(firingState, driveState.Pose, robotVelocity, "Default Feed");

    DogLog.timeEnd("Timing/AimAtDefaultFeed");
  }

  public void aimAtLeftFeed() {
    DogLog.time("Timing/AimAtLeftFeed");

    var driveState = drivetrain.getState();
    var robotPosition = new Translation3d(driveState.Pose.getTranslation());
    var robotVelocity =
        ChassisSpeeds.fromRobotRelativeSpeeds(driveState.Speeds, driveState.Pose.getRotation());

    var aimParameters = AimConfig.DEFAULT.toAimParameters();
    var target = targetStorage.getLeftFeedTarget(driveState.Pose);

    var firingState =
        aimSystem.aimAt(
            feedParameters,
            target,
            robotPosition,
            robotVelocity,
            aimParameters,
            doNotCompensate.getAsBoolean());
    targetStorage.setHubParameters(firingState);

    logAimSystemTelemetry(firingState, driveState.Pose, robotVelocity, "Left Feed");

    DogLog.timeEnd("Timing/AimAtLeftFeed");
  }

  public void aimAtRightFeed() {
    DogLog.time("Timing/AimAtRightFeed");

    var driveState = drivetrain.getState();
    var robotPosition = new Translation3d(driveState.Pose.getTranslation());
    var robotVelocity =
        ChassisSpeeds.fromRobotRelativeSpeeds(driveState.Speeds, driveState.Pose.getRotation());

    var aimParameters = AimConfig.DEFAULT.toAimParameters();
    var target = targetStorage.getRightFeedTarget(driveState.Pose);

    var firingState =
        aimSystem.aimAt(
            feedParameters,
            target,
            robotPosition,
            robotVelocity,
            aimParameters,
            doNotCompensate.getAsBoolean());
    targetStorage.setHubParameters(firingState);

    logAimSystemTelemetry(firingState, driveState.Pose, robotVelocity, "Right Feed");

    DogLog.timeEnd("Timing/AimAtRightFeed");
  }

  public void aimAtFeedTarget() {
    DogLog.time("Timing/AimAtFeedTarget");

    var driveState = drivetrain.getState();
    var robotPosition = new Translation3d(driveState.Pose.getTranslation());
    var robotVelocity =
        ChassisSpeeds.fromRobotRelativeSpeeds(driveState.Speeds, driveState.Pose.getRotation());

    var aimParameters = AimConfig.DEFAULT.toAimParameters();
    var target = targetStorage.getFeedTarget(driveState.Pose);

    if (DriverStation.isAutonomous()) {
      switch (targetStorage.getAutonFeedTarget()) {
        case LEFT:
          target = targetStorage.getLeftFeedTarget(driveState.Pose);
          break;
        case RIGHT:
          target = targetStorage.getRightFeedTarget(driveState.Pose);
          break;
        case DEFAULT:
        default:
          target = targetStorage.getFeedTarget(driveState.Pose);
          break;
      }
    } else {
      if (feedTargetSelector.get() != null) {
        target = feedTargetSelector.get().get();
      }
    }

    var firingState =
        aimSystem.aimAt(
            feedParameters,
            target,
            robotPosition,
            robotVelocity,
            aimParameters,
            doNotCompensate.getAsBoolean());
    targetStorage.setHubParameters(firingState);

    logAimSystemTelemetry(firingState, driveState.Pose, robotVelocity, "Feed Target");

    DogLog.timeEnd("Timing/AimAtFeedTarget");
  }

  public void aimAtDeepFeedTarget() {
    DogLog.time("Timing/AimAtDeepFeedTarget");

    var driveState = drivetrain.getState();
    var robotPosition = new Translation3d(driveState.Pose.getTranslation());
    var robotVelocity =
        ChassisSpeeds.fromRobotRelativeSpeeds(driveState.Speeds, driveState.Pose.getRotation());

    var aimParameters = AimConfig.DEFAULT.toAimParameters();

    Translation3d target;

    var bluePose = AllianceFlipUtil.rotate(robotPosition);
    var blueY = bluePose.getY();
    var lowerY = (FieldConstants.fieldWidth - deepFeedTargetHysteresisWidth.get()) / 2.0;
    var upperY = (FieldConstants.fieldWidth + deepFeedTargetHysteresisWidth.get()) / 2.0;

    if (!deepFeedHysteresisInitialized) {
      deepFeedUseUpperYCorner = blueY >= FieldConstants.fieldWidth / 2.0;
      deepFeedHysteresisInitialized = true;
    }
    if (blueY >= upperY) {
      deepFeedUseUpperYCorner = true;
    } else if (blueY <= lowerY) {
      deepFeedUseUpperYCorner = false;
    }

    target =
        deepFeedUseUpperYCorner
            ? targetStorage.getDeepLeftFeedTarget(driveState.Pose)
            : targetStorage.getDeepRightFeedTarget(driveState.Pose);

    // if (deepFeedTargetSelector.get() != null) {
    //   target = deepFeedTargetSelector.get().get();
    // }

    var firingState =
        aimSystem.aimAt(
            feedParameters,
            target,
            robotPosition,
            robotVelocity,
            aimParameters,
            doNotCompensate.getAsBoolean());

    var blocked = false;

    if (bluePose.getX() > FieldConstants.LinesVertical.oppHubCenter) {
      blocked =
          targetStorage.doesEitherHubObscureShot(
              robotPosition.toTranslation2d(), target.toTranslation2d());
    } else {
      blocked =
          targetStorage.doesAllianceHubObscureShot(
              robotPosition.toTranslation2d(), target.toTranslation2d());
    }

    RJLog.log("AimSystem/SOTM/original_valid", firingState.valid());
    RJLog.log("AimSystem/SOTM/blocked", blocked);

    if (blocked) {
      firingState =
          new AimResult(
              firingState.target(),
              firingState.real_target(),
              firingState.shot_config(),
              firingState.turret_angle(),
              firingState.iterations(),
              false,
              firingState.interpolator());
    }

    targetStorage.setHubParameters(firingState);

    logAimSystemTelemetry(firingState, driveState.Pose, robotVelocity, "Deep Feed Target");

    DogLog.timeEnd("Timing/AimAtDeepFeedTarget");
  }

  public void aimAtScorePreset() {
    DogLog.time("Timing/AimAtScorePreset");
    var aimParameters = AimConfig.DEFAULT.toAimParameters();
    var origin = new Translation2d();
    var velocity = new ChassisSpeeds();

    var target = targetStorage.getHubTarget();
    var firingState =
        new AimResult(
            target,
            target,
            new ShotConfiguration(MetersPerSecond.zero(), Degrees.zero(), Seconds.zero()),
            Rotation2d.kZero,
            0,
            false,
            hubParameters);

    var blueOrigin = scorePresetSelector.get();
    if (blueOrigin != null) {
      origin = AllianceFlipUtil.rotate(blueOrigin);

      firingState =
          aimSystem.aimAt(
              hubParameters,
              target,
              new Translation3d(origin),
              velocity,
              aimParameters,
              doNotCompensate.getAsBoolean());
    }

    targetStorage.setHubParameters(firingState);
    logAimSystemTelemetry(
        firingState, new Pose2d(origin, Rotation2d.kZero), velocity, "Score Preset");
    DogLog.timeEnd("Timing/AimAtScorePreset");
  }

  public void aimAtFeedPreset() {
    DogLog.time("Timing/AimAtFeedPreset");
    var aimParameters = AimConfig.DEFAULT.toAimParameters();
    var origin = new Translation2d();
    var velocity = new ChassisSpeeds();

    var target = targetStorage.getFeedTarget(new Pose2d(origin, Rotation2d.kZero));
    var firingState =
        new AimResult(
            target,
            target,
            new ShotConfiguration(MetersPerSecond.zero(), Degrees.zero(), Seconds.zero()),
            Rotation2d.kZero,
            0,
            false,
            hubParameters);

    var blueOrigin = feedPresetSelector.get();
    if (blueOrigin != null) {
      origin = AllianceFlipUtil.rotate(blueOrigin);
      target = targetStorage.getFeedTarget(new Pose2d(origin, Rotation2d.kZero));

      firingState =
          aimSystem.aimAt(
              hubParameters,
              target,
              new Translation3d(origin),
              velocity,
              aimParameters,
              doNotCompensate.getAsBoolean());
    }

    targetStorage.setHubParameters(firingState);
    logAimSystemTelemetry(
        firingState, new Pose2d(origin, Rotation2d.kZero), velocity, "Feed Preset");
    DogLog.timeEnd("Timing/AimAtFeedPreset");
  }

  private final IntegerSubscriber debugTarget = DogLog.tunable("Debug/Target", -1);

  public void aimAtDebugTarget() {
    DogLog.time("Timing/AimAtDebugTarget");

    if (debugTarget.get() == 0) {
      aimAtHub();
    } else if (debugTarget.get() == 1) {
      aimAtDefaultFeed();
    } else if (debugTarget.get() == 2) {
      aimAtLeftFeed();
    } else if (debugTarget.get() == 3) {
      aimAtRightFeed();
    } else if (debugTarget.get() == 4) {
      aimAtScorePreset();
    } else if (debugTarget.get() == 5) {
      aimAtFeedPreset();
    } else if (debugTarget.get() == 6) {
      aimAtDeepFeedTarget();
    } else {
      aimAtSpecificTarget();
    }

    DogLog.timeEnd("Timing/AimAtDebugTarget");
  }

  public void aimAtSpecificTarget() {
    DogLog.time("Timing/AimAtSpecificTarget");
    RJLog.log("Aim/SOTM/Zone", ZoneDetector.of(drivetrain.getState().Pose));
    // SmartDashboard.putString(
    //     "Aim/SOTM/Zone", ZoneDetector.of(drivetrain.getState().Pose).toString());
    if (blind) {
      if (feedPresetSelector.get() != null) {
        aimAtFeedPreset();
      } else {
        aimAtScorePreset();
      }
    } else {
      if (drivetrain.inAllianceZone() || drivetrain.onBump()) {
        deepFeedHysteresisInitialized = false;
        aimAtHub();
      } else {
        if (targetStorage.useDeepTargets()) {
          aimAtDeepFeedTarget();
        } else {
          aimAtFeedTarget();
        }
      }
    }

    DogLog.timeEnd("Timing/AimAtSpecificTarget");
  }

  private final Trigger doNotCompensate = operator.a();

  public void aimAtTargets() {
    DogLog.time("Timing/PrecalculateAutoAim");
    var driveState = drivetrain.getState();
    var robotPosition = new Translation3d(driveState.Pose.getTranslation());
    var robotVelocity =
        ChassisSpeeds.fromRobotRelativeSpeeds(driveState.Speeds, driveState.Pose.getRotation());
    var hub = targetStorage.getHubTarget();
    var leftFeed = targetStorage.getLeftFeedTarget(driveState.Pose);
    var rightFeed = targetStorage.getRightFeedTarget(driveState.Pose);

    var aimParameters = AimConfig.DEFAULT.toAimParameters();

    var hubFiringState =
        aimSystem.aimAt(
            hubParameters,
            hub,
            robotPosition,
            robotVelocity,
            aimParameters,
            doNotCompensate.getAsBoolean());
    var leftFeedFiringState =
        aimSystem.aimAt(
            feedParameters,
            leftFeed,
            robotPosition,
            robotVelocity,
            aimParameters,
            doNotCompensate.getAsBoolean());
    var rightFeedFiringState =
        aimSystem.aimAt(
            feedParameters,
            rightFeed,
            robotPosition,
            robotVelocity,
            aimParameters,
            doNotCompensate.getAsBoolean());

    targetStorage.setHubParameters(hubFiringState);
    targetStorage.setLeftFeedParameters(leftFeedFiringState);
    targetStorage.setRightFeedParameters(rightFeedFiringState);

    logAimSystemTelemetry(hubFiringState, driveState.Pose, robotVelocity, "Target(s)");
    DogLog.timeEnd("Timing/PrecalculateAutoAim");
  }

  private void autoAim(AimResult aimConfig) {
    DogLog.time("Timing/AutoAim");
    var driveState = drivetrain.getState();
    var driveSpeed =
        ChassisSpeeds.fromRobotRelativeSpeeds(driveState.Speeds, driveState.Pose.getRotation());

    if (RobotBase.isSimulation()
        && aimConfig.valid()
        && fire(Timer.getFPGATimestamp() - lastFireTime, aimConfig, driveSpeed, driveState.Pose)) {
      lastFireTime = Timer.getFPGATimestamp();
    }
    var offset = operatorControls.turretOffset();

    turret.aimFirstOrderFieldCentric(
        aimConfig.target().toTranslation2d(), driveSpeed, driveState.Pose.getRotation(), offset);
    hood.aim(aimConfig.shot_config().pitch());
    shooter.prime(aimConfig.shot_config().launch_velocity(), false);
    DogLog.timeEnd("Timing/AutoAim");
  }

  public Command autoAimHub() {
    return Commands.run(() -> autoAim(targetStorage.getHubConfig()), turret, hood, shooter)
        .withName("RobotContainer::AutoAimHub");
  }

  public Command autoAimLeftFeed() {
    return Commands.run(() -> autoAim(targetStorage.getLeftFeedConfig()), turret, hood, shooter)
        .withName("RobotContainer::AutoAimLeftFeed");
  }

  public Command autoAimRightFeed() {
    return Commands.run(() -> autoAim(targetStorage.getRightFeedConfig()), turret, hood, shooter)
        .withName("RobotContainer::AutoAimRightFeed");
  }

  private void logAimSystemTelemetry(
      AimResult firingState, Pose2d pose, ChassisSpeeds driveSpeed, String description) {
    // System.err.println(description);
    RJLog.log("AimSystem/SOTM/TargetName", description);
    // aimTargetNamePub.set(description);
    // aimDistancePub.set(firingState.real_target().toTranslation2d().getNorm());
    RJLog.log("AimSystem/SOTM/State", firingState);
    // aimStatePub.set(firingState.toString());
    RJLog.log("AimSystem/SOTM/Iterations", firingState.iterations());
    // aimIterationsPub.set(firingState.iterations());
    RJLog.log("AimSystem/SOTM/hood_angle", firingState.shot_config().pitch().in(Degrees), Degrees);
    // aimHoodAnglePub.set(firingState.shot_config().pitch().in(Degrees));
    RJLog.log("AimSystem/SOTM/turret_angle", firingState.turret_angle().getDegrees(), Degrees);
    // aimTurretAnglePub.set(firingState.turret_angle().getDegrees());
    RJLog.log("AimSystem/SOTM/launch_speed", firingState.shot_config().launch_velocity());
    // aimLaunchSpeedPub.set(firingState.shot_config().launch_velocity().in(MetersPerSecond));
    RJLog.log("AimSystem/SOTM/time_to_goal", firingState.shot_config().time_of_flight());
    // aimTimeToGoalPub.set(firingState.shot_config().time_of_flight().in(Seconds));
    RJLog.log("AimSystem/SOTM/Distance", firingState.target().toTranslation2d().getNorm(), Meters);
    // aimDistanceSotmPub.set(firingState.target().toTranslation2d().getNorm());
    RJLog.log("AimSystem/SOTM/Origin", pose);
    // aimOriginPub.set(pose);
    RJLog.log("AimSystem/SOTM/Speeds", driveSpeed);
    // aimSpeedsPub.set(driveSpeed);
    //
    var targetPose =
        new Pose3d(
            new Translation3d(pose.getTranslation().getX(), pose.getTranslation().getY(), 0)
                .plus(firingState.target()),
            new Rotation3d(
                Degrees.zero(),
                firingState.shot_config().pitch(),
                firingState.turret_angle().getMeasure()));
    RJLog.log("AimSystem/SOTM/Target", targetPose);
    // aimTargetPub.set(targetPose);

    var realTargetPose =
        new Pose3d(
            new Translation3d(pose.getTranslation().getX(), pose.getTranslation().getY(), 0)
                .plus(firingState.real_target()),
            new Rotation3d(
                Degrees.zero(),
                firingState.shot_config().pitch(),
                firingState.turret_angle().getMeasure()));
    RJLog.log("AimSystem/SOTM/Real_Target", realTargetPose);
    // aimRealTargetPub.set(realTargetPose);
    //
    // var turretAndHoodPose =
    //     new Pose3d(
    //         new Translation3d(
    //             pose.getTranslation().getMeasureX(),
    //             pose.getTranslation().getMeasureY(),
    //             Inches.of(PROJECTILE_HEIGHT_INCHES)),
    //         new Rotation3d(
    //             Degrees.zero(),
    //             firingState.shot_config().pitch().unaryMinus(),
    //             firingState.turret_angle().getMeasure()));
    // RJLog.log("AimSystem/SOTM/TurretAndHood", turretAndHoodPose);
    // aimTurretAndHoodPub.set(turretAndHoodPose);
    //
    RJLog.log("AimSystem/SOTM/Valid", firingState.valid());
    // aimValidPub.set(firingState.valid());
    RJLog.log("AimSystem/SOTM/fuelPerSecond", firingState.feed_rate(driveSpeed).in(Hertz));
    // aimFuelPerSecondPub.set(firingState.feed_rate(driveSpeed).in(Hertz));
  }

  public void mechanismTelemetry() {
    // powerTracker.update();
    // powerTracker.log();
    //
    var target = targetStorage.getHubConfig();

    if (target != null) {
      //   turret.turretReady(
      //       target.real_target().toTranslation2d(),
      //       target.target().toTranslation2d(),
      //       drivetrain.getState().Speeds,
      //       drivetrain.getState().Pose.getRotation(),
      //       Degrees.zero(),
      //       AimConfig.DEFAULT.LagConstant().get(),
      //       drivetrain.inAllianceZone());
    }

    if (RobotBase.isSimulation()) {
      logger.telemeterizeMechanisms(
          turret.getEncoderPosition(),
          hood.getMotorPosition(),
          Inches.zero(),
          dyerotor.getPosition(),
          intakeDeploy.getMotorPosition());
    }
  }

  public Command warmUp() {
    return run(() -> {
          turret.autoAim(drivetrain::getState, targetStorage, operatorControls::turretOffset);
          shooter.autoAim(targetStorage, () -> false);

          var sample =
              drivetrain.repulsor.sampleField(
                  drivetrain.getState().Pose.getTranslation(),
                  FieldConstants.Hub.innerCenterPoint.toTranslation2d(),
                  new Rotation2d(),
                  maxSpeed,
                  2.5);
          drivetrain.followPath(sample);
        })
        .withTimeout(5)
        .andThen(
            turret
                .idle()
                .alongWith(shooter.idle())
                .alongWith(drivetrain.stopCommand())
                .withTimeout(1))
        .andThen(
            drivetrain
                .teleopCommand(
                    driverControls,
                    headingSnapSelector,
                    this::enabled,
                    () -> false,
                    centerOfRotationSelector)
                .withTimeout(1))
        .andThen(print("Warmup Complete"))
        .handleInterrupt(() -> System.out.println("Warmup Interrupted"))
        .ignoringDisable(true)
        .withName("RobotContainer::Warmup");
  }
}
