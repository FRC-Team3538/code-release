package frc.robot;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.wpilibj2.command.Commands.parallel;
import static edu.wpi.first.wpilibj2.command.Commands.runOnce;
import static edu.wpi.first.wpilibj2.command.Commands.sequence;
import static edu.wpi.first.wpilibj2.command.Commands.waitSeconds;
import static edu.wpi.first.wpilibj2.command.Commands.waitUntil;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.BooleanTopic;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.DoubleTopic;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StringTopic;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.constants.FieldConstants;
import frc.robot.generated.ChoreoTraj;
import frc.robot.lib.AllianceFlipUtil;
import frc.robot.lib.RJLog;
import frc.robot.oi.ControlMode;
import frc.robot.oi.ControlModeManager;
import frc.robot.subsystems.Drive;
import frc.robot.subsystems.DyeRotor;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.IntakeDeploy;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Function;
import java.util.function.Supplier;

public class Autos {

  private interface ConfigItem<T> {
    void sync();

    T get();
  }

  private class BooleanConfigItem implements ConfigItem<Boolean> {
    private final BooleanTopic configTopic;
    private final BooleanTopic liveTopic;
    private final Boolean defaultValue;

    private final BooleanSubscriber configSubscriber;
    private final BooleanPublisher livePublisher;

    BooleanConfigItem(
        NetworkTable configTable,
        NetworkTable liveTable,
        String configItemName,
        Boolean defaultValue) {
      this.configTopic = configTable.getBooleanTopic(configItemName);
      this.liveTopic = liveTable.getBooleanTopic(configItemName);
      this.defaultValue = defaultValue;
      this.configSubscriber = configTopic.subscribe(defaultValue);
      configTopic.publish();
      this.livePublisher = liveTopic.publish();
    }

    @Override
    public void sync() {
      livePublisher.set(configSubscriber.get());
    }

    @Override
    public Boolean get() {
      return configSubscriber.get();
    }
  }

  private class DoubleConfigItem implements ConfigItem<Double> {
    private final DoubleTopic configTopic;
    private final DoubleTopic liveTopic;
    private final Double defaultValue;

    private final DoubleSubscriber configSubscriber;
    private final DoublePublisher livePublisher;

    DoubleConfigItem(
        NetworkTable configTable,
        NetworkTable liveTable,
        String configItemName,
        Double defaultValue) {
      this.configTopic = configTable.getDoubleTopic(configItemName);
      this.liveTopic = liveTable.getDoubleTopic(configItemName);
      this.defaultValue = defaultValue;
      this.configSubscriber = configTopic.subscribe(defaultValue);
      configTopic.publish();
      this.livePublisher = liveTopic.publish();
    }

    @Override
    public void sync() {
      livePublisher.set(configSubscriber.get());
    }

    @Override
    public Double get() {
      return configSubscriber.get();
    }
  }

  private class PathConfigItem implements ConfigItem<ChoreoTraj> {
    private final StringTopic liveTopic;
    private final ChoreoTraj defaultValue;

    private final ChoreoTraj[] options;

    private final String configTopicName;
    // private final StringSubscriber configSubscriber;
    private final SendableChooser<ChoreoTraj> chooser;
    private final StringPublisher livePublisher;

    PathConfigItem(
        NetworkTable configTable,
        NetworkTable liveTable,
        String configItemName,
        ChoreoTraj defaultValue,
        ChoreoTraj[] options) {

      this.configTopicName =
          configTable.getStringTopic(configItemName).getName().replace("/SmartDashboard/", "");
      this.liveTopic = liveTable.getStringTopic(configItemName);
      this.defaultValue = defaultValue;
      // this.configSubscriber = configTopic.subscribe(defaultValue);
      this.livePublisher = liveTable.getStringTopic(configItemName).publish();
      this.options = options;

      this.chooser = new SendableChooser<ChoreoTraj>();
      for (var option : options) {
        this.chooser.addOption(option.name(), option);
      }
      this.chooser.setDefaultOption(defaultValue.name(), defaultValue);

      SmartDashboard.putData(configTopicName, chooser);
    }

    @Override
    public void sync() {
      livePublisher.set(chooser.getSelected().name());
    }

    @Override
    public ChoreoTraj get() {
      return chooser.getSelected();
    }
  }

  private class MultiPathConfigItem implements ConfigItem<ChoreoTraj[]> {
    private final StringTopic liveTopic;
    private final ChoreoTraj[] defaultValue;

    private final ChoreoTraj[][] options;

    private final String configTopicName;
    // private final StringSubscriber configSubscriber;
    private final SendableChooser<ChoreoTraj[]> chooser;
    private final StringPublisher livePublisher;

    MultiPathConfigItem(
        NetworkTable configTable,
        NetworkTable liveTable,
        String configItemName,
        ChoreoTraj[] defaultValue,
        ChoreoTraj[][] options) {

      this.configTopicName =
          configTable.getStringTopic(configItemName).getName().replace("/SmartDashboard/", "");
      this.liveTopic = liveTable.getStringTopic(configItemName);
      this.defaultValue = defaultValue;
      // this.configSubscriber = configTopic.subscribe(defaultValue);
      this.livePublisher = liveTable.getStringTopic(configItemName).publish();
      this.options = options;

      this.chooser = new SendableChooser<ChoreoTraj[]>();
      for (var option : options) {
        this.chooser.addOption(option[0].name(), option);
      }
      this.chooser.setDefaultOption(defaultValue[0].name(), defaultValue);

      SmartDashboard.putData(configTopicName, chooser);
    }

    @Override
    public void sync() {
      livePublisher.set(chooser.getSelected()[0].name());
    }

    @Override
    public ChoreoTraj[] get() {
      return chooser.getSelected();
    }
  }

  private final NetworkTable configTable =
      NetworkTableInstance.getDefault()
          .getTable("SmartDashboard")
          .getSubTable("AutonParameters")
          .getSubTable("Config");
  private final NetworkTable liveTable =
      NetworkTableInstance.getDefault()
          .getTable("SmartDashboard")
          .getSubTable("AutonParameters")
          .getSubTable("Live");

  public PathConfigItem getPathConfigItem(String configItemName, ChoreoTraj defaultValue) {
    return new PathConfigItem(
        configTable,
        liveTable,
        configItemName,
        defaultValue,
        ChoreoTraj.ALL_TRAJECTORIES.values().toArray(new ChoreoTraj[0]));
  }

  public MultiPathConfigItem getMultiPathConfigItem(
      String configItemName, ChoreoTraj[] defaultValue, ChoreoTraj[][] options) {
    return new MultiPathConfigItem(configTable, liveTable, configItemName, defaultValue, options);
  }

  public BooleanConfigItem getBooleanConfigItem(String configItemName, Boolean defaultValue) {
    return new BooleanConfigItem(configTable, liveTable, configItemName, defaultValue);
  }

  public DoubleConfigItem getDoubleConfigItem(String configItemName, Double defaultValue) {
    return new DoubleConfigItem(configTable, liveTable, configItemName, defaultValue);
  }

  private final PathConfigItem firstNZPathConfigItem =
      getPathConfigItem("NZ Path #1", ChoreoTraj.LBThroughNZ_half_zone);
  private final PathConfigItem secondNZPathConfigItem =
      getPathConfigItem("NZ Path #2", ChoreoTraj.LBThroughNZ_half_zone);

  private final MultiPathConfigItem startAgainstHubPathConfigItem =
      getMultiPathConfigItem(
          "Start Against Hub Path",
          new ChoreoTraj[] {ChoreoTraj.Middle_Shift$0, ChoreoTraj.Middle_Shift$1},
          new ChoreoTraj[][] {
            {ChoreoTraj.Middle_Shift$0, ChoreoTraj.Middle_Shift$1},
            {ChoreoTraj.Depot_Sweep_Pause$0, ChoreoTraj.Depot_Sweep_Pause$1}
          });

  private final BooleanConfigItem shootPreloadConfigItem =
      getBooleanConfigItem("Shoot Preload", false);
  private final BooleanConfigItem startAgainstHubConfigItem =
      getBooleanConfigItem("Start Against Hub", false);
  private final BooleanConfigItem interruptDepotConfigItem =
      getBooleanConfigItem("Interrupt Depot Path", false);
  private final BooleanConfigItem allowCrossIntoNZConfigItem =
      getBooleanConfigItem("Allow Cross Into NZ", false);
  private final DoubleConfigItem initialWaitTimeConfigItem =
      getDoubleConfigItem("Initial Wait Time", 0.0);
  private final DoubleConfigItem emptyHopperWaitTimeConfigItem =
      getDoubleConfigItem("Empty Hopper Wait Time", 0.0);

  private final BooleanPublisher PathsAreOkIndicator =
      liveTable.getBooleanTopic("Paths Are Ok Indicator").publish();

  private void indicatePathsAreOk(ChoreoTraj... paths) {
    boolean pathsAreOk = true;
    for (int i = 0; i < paths.length - 1; i++) {
      var error = paths[i + 1].initialPoseBlue().minus(paths[i].endPoseBlue());

      if (Math.abs(error.getRotation().getDegrees()) > 10
          || error.getTranslation().getNorm() > Units.inchesToMeters(5)) {
        System.out.println(
            "Transition %s into %s are not ok".formatted(paths[i].name(), paths[i + 1].name()));
        System.out.println(
            "End Pose of Path %s: %s".formatted(paths[i].name(), paths[i].endPoseBlue()));
        System.out.println(
            "Initial Pose of Path %s: %s"
                .formatted(paths[i + 1].name(), paths[i + 1].initialPoseBlue()));
        pathsAreOk = false;
      }
    }
    PathsAreOkIndicator.set(pathsAreOk);
  }

  public AutoRoutine DynamicDepotAuto(boolean mirrorY) {
    var routine = autoFactory.newRoutine("Auton/Dynamic Depot Auto");

    var nzPath = firstNZPathConfigItem.get();
    var depotPath = ChoreoTraj.Depot_Sweep;
    var crossBumpPath = getCrossBump(depotPath.endPoseBlue().getRotation());

    if (interruptDepotConfigItem.get()) {
      depotPath = ChoreoTraj.Depot_Sweep_Pause$0;
      crossBumpPath = ChoreoTraj.Depot_Sweep_Pause$1;
    }

    var startAgainstHubPath = startAgainstHubPathConfigItem.get();
    var startAgainstHubPathA = startAgainstHubPath[0];
    var startAgainstHubPathB = startAgainstHubPath[1];

    var startAgainstHubTrajA =
        withMirrorY(startAgainstHubPathA, routine, mirrorY, Optional.empty());
    var startAgainstHubTrajB =
        withMirrorY(startAgainstHubPathB, routine, mirrorY, Optional.empty());

    var startAgainstHubCmdA = startAgainstHubTrajA.cmd();
    var startAgainstHubCmdB = startAgainstHubTrajB.cmd();

    var pickupTraj = withMirrorY(nzPath, routine, mirrorY, Optional.empty());
    var depotTraj =
        withMirrorY(depotPath, routine, false, pickupTraj.getRawTrajectory().getFinalPose(false));
    var crossBumpTraj =
        withMirrorY(
            crossBumpPath, routine, false, depotTraj.getRawTrajectory().getFinalPose(false));

    var pickupCmd = pickupTraj.cmd();
    var depotCmd = depotTraj.cmd();
    var crossCmd = crossBumpTraj.cmd();

    // Intaking
    routine.active().and(enabled).whileTrue(intake.RunIntakePower(() -> autonIntakePower.get()));

    routine
        .active()
        .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
        .and(shouldFire)
        .whileTrue(
            autonFeed
                .apply(() -> RotationsPerSecond.of(autonRotorScorePower.get()))
                .withName("Auton_rotorspin"));

    // Start Auto in Default Mode -> Fire the preload
    routine
        .active()
        .onTrue(
            controlModeManager
                .goToMode(ControlMode.DEFAULT_MODE)
                .withTimeout(1.6)
                .andThen(controlModeManager.goToMode(ControlMode.PAUSE_MODE))
                .onlyIf(shootPreloadConfigItem::get));

    pickupTraj
        .active()
        .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
        .onTrue(waitUntil(shouldFire).andThen(rampDownScore()).withName("waitThenTurboFire"));

    // Wait for 1.5 seconds while firing preload, then go to pickup
    routine
        .active()
        .onTrue(
            DogLog.time(
                "Timing/NZPickupThenDepotSideswipe_pickup_124",
                sequence(
                        parallel(
                                waitSeconds(1.65).onlyIf(shootPreloadConfigItem::get),
                                startAgainstHubCmdA
                                    .andThen(drive.stopCommand().withTimeout(0.02))
                                    .onlyIf(startAgainstHubConfigItem::get),
                                waitSeconds(initialWaitTimeConfigItem.get()))
                            .andThen(startAgainstHubCmdB.onlyIf(startAgainstHubConfigItem::get)),
                        pickupCmd,
                        depotCmd,
                        drive.stopCommand())
                    .withTimeout(20 - crossBumpPath.totalTimeSecs())
                    .andThen(
                        sequence(
                            crossCmd.onlyIf(allowCrossIntoNZConfigItem::get), drive.stopCommand()))
                    .withName("Dynamic Depot Auto")));

    indicatePathsAreOk(firstNZPathConfigItem.get(), ChoreoTraj.Depot_Sweep);

    firstNZPathConfigItem.sync();
    secondNZPathConfigItem.sync();
    shootPreloadConfigItem.sync();
    initialWaitTimeConfigItem.sync();
    emptyHopperWaitTimeConfigItem.sync();
    startAgainstHubConfigItem.sync();
    interruptDepotConfigItem.sync();
    allowCrossIntoNZConfigItem.sync();

    return routine;
  }

  public AutoRoutine DynamicSingleNZPathAuto(boolean mirrorY) {
    var routine = autoFactory.newRoutine("Auton/Dynamic Single NZ Path Auto");

    var startAgainstHubPath = startAgainstHubPathConfigItem.get();
    var startAgainstHubPathA = startAgainstHubPath[0];
    var startAgainstHubPathB = startAgainstHubPath[1];

    var startAgainstHubTrajA =
        withMirrorY(startAgainstHubPathA, routine, mirrorY, Optional.empty());
    var startAgainstHubTrajB =
        withMirrorY(startAgainstHubPathB, routine, mirrorY, Optional.empty());

    var startAgainstHubCmdA = startAgainstHubTrajA.cmd();
    var startAgainstHubCmdB = startAgainstHubTrajB.cmd();

    var crossBump = getCrossBump(firstNZPathConfigItem.get().endPoseBlue().getRotation());

    var pickupTraj = withMirrorY(firstNZPathConfigItem.get(), routine, mirrorY, Optional.empty());
    var crossBumpTraj =
        withMirrorY(crossBump, routine, false, pickupTraj.getRawTrajectory().getFinalPose(false));

    var pickupCmd = pickupTraj.cmd();
    var crossCmd = crossBumpTraj.cmd();

    // Intaking
    routine.active().and(enabled).whileTrue(intake.RunIntakePower(() -> autonIntakePower.get()));

    routine
        .active()
        .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
        .and(shouldFire)
        .whileTrue(
            autonFeed
                .apply(() -> RotationsPerSecond.of(autonRotorScorePower.get()))
                .withName("Auton_rotorspin"));

    // Start Auto in Default Mode -> Fire the preload
    routine
        .active()
        .onTrue(
            controlModeManager
                .goToMode(ControlMode.DEFAULT_MODE)
                .withTimeout(1.6)
                .andThen(controlModeManager.goToMode(ControlMode.PAUSE_MODE))
                .onlyIf(shootPreloadConfigItem::get));

    pickupTraj
        .active()
        .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
        .onTrue(waitUntil(shouldFire).andThen(rampDownScore()).withName("waitThenTurboFire"));

    // Wait for 1.5 seconds while firing preload, then go to pickup
    routine
        .active()
        .onTrue(
            DogLog.time(
                "Timing/NZPickupThenDepotSideswipe_pickup_124",
                sequence(
                        parallel(
                                waitSeconds(1.65).onlyIf(shootPreloadConfigItem::get),
                                startAgainstHubCmdA
                                    .andThen(drive.stopCommand().withTimeout(0.02))
                                    .onlyIf(startAgainstHubConfigItem::get),
                                waitSeconds(initialWaitTimeConfigItem.get()))
                            .andThen(startAgainstHubCmdB.onlyIf(startAgainstHubConfigItem::get)),
                        pickupCmd,
                        drive.stopCommand())
                    .withTimeout(20 - crossBump.totalTimeSecs())
                    .andThen(
                        sequence(
                            crossCmd.onlyIf(allowCrossIntoNZConfigItem::get), drive.stopCommand()))
                    .withName("Dynamic Single NZ Path Auto")));

    indicatePathsAreOk(firstNZPathConfigItem.get());

    firstNZPathConfigItem.sync();
    secondNZPathConfigItem.sync();
    shootPreloadConfigItem.sync();
    initialWaitTimeConfigItem.sync();
    emptyHopperWaitTimeConfigItem.sync();
    startAgainstHubConfigItem.sync();
    interruptDepotConfigItem.sync();
    allowCrossIntoNZConfigItem.sync();

    return routine;
  }

  public AutoRoutine DynamicDoubleNZPathAuto(boolean mirrorY) {
    var routine = autoFactory.newRoutine("Auton/Dynamic Double NZ Path Auto");

    var startAgainstHubPath = startAgainstHubPathConfigItem.get();

    var startAgainstHubPathA = startAgainstHubPath[0];
    var startAgainstHubPathB = startAgainstHubPath[1];

    var startAgainstHubTrajA =
        withMirrorY(startAgainstHubPathA, routine, mirrorY, Optional.empty());

    var startAgainstHubTrajB =
        withMirrorY(startAgainstHubPathB, routine, mirrorY, Optional.empty());

    var startAgainstHubCmdA = startAgainstHubTrajA.cmd();
    var startAgainstHubCmdB = startAgainstHubTrajB.cmd();
    var crossBump = getCrossBump(secondNZPathConfigItem.get().endPoseBlue().getRotation());

    var pickupTraj = withMirrorY(firstNZPathConfigItem.get(), routine, mirrorY, Optional.empty());
    var pickupTraj2 =
        withMirrorY(
            secondNZPathConfigItem.get(),
            routine,
            false,
            pickupTraj.getRawTrajectory().getFinalPose(false));

    var crossBumpTraj =
        withMirrorY(crossBump, routine, false, pickupTraj2.getRawTrajectory().getFinalPose(false));

    var pickupCmd = pickupTraj.cmd();
    var pickupCmd2 = pickupTraj2.cmd();
    var crossCmd = crossBumpTraj.cmd();

    // Intaking
    routine
        .active()
        .and(enabled)
        .whileTrue(intake.RunIntakePower(() -> autonIntakePower.get()).withName("Auton_intake"));

    routine
        .active()
        .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
        .and(shouldFire)
        .whileTrue(
            autonFeed
                .apply(() -> RotationsPerSecond.of(autonRotorScorePower.get()))
                .withName("Auton_rotorspin"));

    // Start Auto in Default Mode -> Fire the preload
    routine
        .active()
        .onTrue(
            controlModeManager
                .goToMode(ControlMode.DEFAULT_MODE)
                .withTimeout(1.6)
                .andThen(controlModeManager.goToMode(ControlMode.PAUSE_MODE))
                .onlyIf(shootPreloadConfigItem::get));

    // Wait for 1.5 seconds while firing preload, then go to pickup
    routine
        .active()
        .onTrue(
            DogLog.time(
                "Timing/DynamicDoubleNZPathAuto_pickup_124",
                sequence(
                        parallel(
                                waitSeconds(1.65).onlyIf(shootPreloadConfigItem::get),
                                startAgainstHubCmdA
                                    .andThen(drive.stopCommand().withTimeout(0.02))
                                    .onlyIf(startAgainstHubConfigItem::get),
                                waitSeconds(initialWaitTimeConfigItem.get()))
                            .andThen(startAgainstHubCmdB.onlyIf(startAgainstHubConfigItem::get)),
                        pickupCmd,
                        drive.stopCommand().withTimeout(emptyHopperWaitTimeConfigItem.get()),
                        pickupCmd2,
                        drive.stopCommand())
                    .withTimeout(20 - crossBump.totalTimeSecs())
                    .andThen(
                        sequence(
                            crossCmd.onlyIf(allowCrossIntoNZConfigItem::get), drive.stopCommand()))
                    .withName("Dynamic Double NZ Path Auto")));

    indicatePathsAreOk(firstNZPathConfigItem.get(), secondNZPathConfigItem.get());

    firstNZPathConfigItem.sync();
    secondNZPathConfigItem.sync();
    shootPreloadConfigItem.sync();
    initialWaitTimeConfigItem.sync();
    emptyHopperWaitTimeConfigItem.sync();
    startAgainstHubConfigItem.sync();
    interruptDepotConfigItem.sync();
    allowCrossIntoNZConfigItem.sync();

    return routine;
  }

  private ChoreoTraj getCrossBump(Rotation2d initialHeading) {
    if (Math.abs(initialHeading.getDegrees()) < 90) {
      return ChoreoTraj.LB_Cross;
    } else {
      return ChoreoTraj.LB_Cross_2;
    }
  }

  private final AutoFactory autoFactory;

  private final Drive drive;
  private final Intake intake;
  private final ControlModeManager controlModeManager;
  private final BooleanSupplier enabled;
  private final TargetStorage targetStorage;
  private final Trigger shouldFire;
  private final IntakeDeploy intakeDeploy;
  private final DyeRotor rotor;

  private final Function<Supplier<AngularVelocity>, Command> autonFeed;

  public final AutoChooser autoChooser = new AutoChooser();

  private final DoubleSubscriber autonRotorFeedPower =
      DogLog.tunable("Rotor/Auton Rotor Feed RPS", 3.5);
  private final DoubleSubscriber autonRotorScorePower =
      DogLog.tunable("Rotor/Auton Rotor Score RPS", 1.0);
  private final DoubleSubscriber autonRotorTurboPower =
      DogLog.tunable("Rotor/Auton Rotor Turbo Feed RPS", 3.5);
  private final DoubleSubscriber autonRampDownPeriod =
      DogLog.tunable("Rotor/Auton Ramp Down Period", 3.0);

  private final DoubleSubscriber autonTurboSustainPeriod =
      DogLog.tunable("Rotor/Auton Turbo Sustain Period", 1.0);

  private final DoubleSubscriber autonIntakePower =
      DogLog.tunable("Intake/Auton Intake Power", 12.0);

  public Autos(
      Drive drive,
      Intake intake,
      ControlModeManager controlModeManager,
      Function<Supplier<AngularVelocity>, Command> autonFeed,
      BooleanSupplier enabled,
      Trigger shouldFire,
      TargetStorage targetStorage,
      IntakeDeploy intakeDeploy,
      DyeRotor rotor) {
    autoFactory =
        new AutoFactory(
            () -> drive.getState().Pose,
            drive::resetPose,
            drive::followPath,
            true,
            drive,
            (trajectory, starting) -> {
              RJLog.log("Choreo/Active Trajectory/Name", starting ? trajectory.name() : "");
              // if (DriverStation.getAlliance()
              //     .filter(alliance -> alliance == Alliance.Red)
              //     .isPresent()) {
              //   RJLog.log("Choreo/Active Trajectory", trajectory.flipped());
              // } else {
              //   RJLog.log("Choreo/Active Trajectory", trajectory);
              // }
              // RJLog.log(String.format("Choreo/Trajectory/%s", trajectory.name()), trajectory);
            });

    autoFactory.bind("Default", controlModeManager.goToMode(ControlMode.DEFAULT_MODE));
    autoFactory.bind("Pause", controlModeManager.goToMode(ControlMode.PAUSE_MODE));
    autoFactory.bind("IntakeIn", intakeDeploy.jostle());
    autoFactory.bind("IntakeOut", intakeDeploy.goToIntakePosition());

    this.drive = drive;
    this.controlModeManager = controlModeManager;
    this.autonFeed = autonFeed;
    this.intake = intake;
    this.enabled = enabled;
    this.shouldFire = shouldFire;
    this.targetStorage = targetStorage;
    this.intakeDeploy = intakeDeploy;
    this.rotor = rotor;

    configureAutoChooser(autoChooser);
  }

  /** Applies {@link AutoTrajectory#mirrorY()} when {@code mirrorY} is true (right-side path). */
  private static AutoTrajectory withMirrorY(
      ChoreoTraj traj, AutoRoutine routine, boolean mirrorY, Optional<Pose2d> priorEndPose) {
    AutoTrajectory autoTraj = traj.asAutoTraj(routine);

    if (mirrorY) {
      return autoTraj.mirrorY();
    }

    if (priorEndPose.isPresent()) {
      if (priorEndPose.get().getY() < FieldConstants.fieldWidth / 2) {
        return autoTraj.mirrorY();
      }
    }

    return autoTraj;
  }

  public Command rampDownScore() {
    var timer = new Timer();
    var unjamClock = new Timer();
    return autonFeed
        .apply(
            () -> {
              timer.start();

              var scalar =
                  (timer.get() - autonTurboSustainPeriod.get()) / autonRampDownPeriod.get();
              var interpolatedValue =
                  MathUtil.interpolate(
                      autonRotorTurboPower.get(), autonRotorScorePower.get(), scalar);

              return RotationsPerSecond.of(interpolatedValue);
            })
        .until(
            rotor
                .feedJamDetected()
                .and(
                    () -> {
                      unjamClock.start();
                      return unjamClock.get() > 0.5;
                    }))
        .andThen(
            rotor
                .mix()
                .alongWith(
                    runOnce(
                        () -> {
                          unjamClock.stop();
                          unjamClock.reset();
                        })))
        .withTimeout(0.5)
        .repeatedly()
        .finallyDo(
            () -> {
              timer.stop();
              timer.reset();
              unjamClock.stop();
              unjamClock.reset();
            })
        .withName("Auton_rampDownScore");
  }

  public Command getAutonomousCommand() {
    return autoChooser.selectedCommandScheduler();
  }

  public void configureAutoChooser(AutoChooser autoChooser) {
    /*
    autoChooser.addRoutine("[L] NZ Pickup Then Depot", () -> NZPickupThenDepot(false));
    autoChooser.addRoutine(
        "[L] NZ Double Pickup Short First Volley", () -> NZDoublePickupShorterFirstVolley(false));
    autoChooser.addRoutine(
        "[R] NZ Double Pickup Short First Volley", () -> NZDoublePickupShorterFirstVolley(true));
    autoChooser.addRoutine(
        "[L] NZ Double Pickup Long First Volley ", () -> NZDoublePickupLongerFirstVolley(false));
    autoChooser.addRoutine(
        "[R] NZ Double Pickup Long First Volley ", () -> NZDoublePickupLongerFirstVolley(true));
    autoChooser.addRoutine("[L] NZ Feed", () -> NZFeed(false));
    autoChooser.addRoutine("[R] NZ Feed", () -> NZFeed(true));
    autoChooser.addRoutine("[L] NZ Pickup Then NZ", () -> NZPickupThenNZ(false));
    autoChooser.addRoutine("[R] NZ Pickup Then NZ", () -> NZPickupThenNZ(true));
    autoChooser.addRoutine("[L] NZ Pickup Then NZ Shallow", () -> NZPickupThenNZShallow(false));
    autoChooser.addRoutine("[R] NZ Pickup Then NZ Shallow", () -> NZPickupThenNZShallow(true));
    autoChooser.addRoutine(
        "[L] NZ Pickup Then Depot Shallow", () -> NZPickupThenDepotShallowOld(false));
    autoChooser.addRoutine(
        "[L] NZ Pickup Then Depot Shallow Sideswipe",
        () -> NZPickupThenDepotShallowSideswipe(false));
    autoChooser.addRoutine(
        "[L] NZ Pickup Then Depot Sideswipe", () -> NZPickupThenDepotSideswipe(false));
    autoChooser.addRoutine(
        "[L] NZ Pickup Then Depot Sideswipe Partner Avoid",
        () -> NZPickupThenDepotSideswipeAvoidPartner(false));

    autoChooser.addRoutine("[L] Screw DTE", () -> NZPickupTrickyThenDepotShallowSideswipe(false));

    autoChooser.addRoutine("[L] NZ Double Dip", () -> NZDoubleDip(false));
    autoChooser.addRoutine("[R] NZ Double Dip", () -> NZDoubleDip(true));

    autoChooser.addRoutine("[L] NZ SingleDipThenDepot", () -> NZSingleDipAutoDepot(false));

    autoChooser.addRoutine("[L] NZ BubbleThenDepot", () -> NZBubblePickupThenDepotSidswipe(false));

    autoChooser.addRoutine("[L] NZ Double Sweep", () -> NZDoubleSweep(false));
    autoChooser.addRoutine("[R] NZ Double Sweep", () -> NZDoubleSweep(true));

    autoChooser.addRoutine("[L] CUBE RANCH", () -> CubeRanch(false));
    */

    autoChooser.addRoutine("[L] Dynamic Depot Auto", () -> DynamicDepotAuto(false));
    autoChooser.addRoutine("[L] Dynamic Single NZ Path Auto", () -> DynamicSingleNZPathAuto(false));
    autoChooser.addRoutine("[R] Dynamic Single NZ Path Auto", () -> DynamicSingleNZPathAuto(true));
    autoChooser.addRoutine("[L] Dynamic Double NZ Path Auto", () -> DynamicDoubleNZPathAuto(false));
    autoChooser.addRoutine("[R] Dynamic Double NZ Path Auto", () -> DynamicDoubleNZPathAuto(true));
  }

  public void addDriveRoutines() {
    for (var entry : ChoreoTraj.ALL_TRAJECTORIES.entrySet()) {
      autoChooser.addRoutine(
          "[L] [DRIVE] %s".formatted(entry.getKey()), () -> justDrive(entry.getValue(), false));
      autoChooser.addRoutine(
          "[R] [DRIVE] %s".formatted(entry.getKey()), () -> justDrive(entry.getValue(), true));
    }
  }

  public AutoRoutine justDrive(ChoreoTraj traj, boolean mirrorY) {
    var routine = autoFactory.newRoutine("Auton/%s".formatted(traj.name()));
    var trajName = traj.name();

    routine
        .active()
        .onTrue(
            DogLog.time(
                "Timing/justDrive_%s_goToMode_PAUSE".formatted(trajName),
                controlModeManager.goToMode(ControlMode.PAUSE_MODE)));

    RJLog.log("Auton/Starting Position", AllianceFlipUtil.rotate(traj.initialPoseBlue()));

    var driveTraj = withMirrorY(traj, routine, mirrorY, Optional.empty());

    routine
        .active()
        .and(enabled)
        .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
        .and(shouldFire)
        .whileTrue(rampDownScore());

    routine.active().and(enabled).whileTrue(intake.RunIntakePower(() -> autonIntakePower.get()));

    driveTraj
        .done()
        .onTrue(
            DogLog.time(
                "Timing/justDrive_%s_goToMode_DEFAULT".formatted(trajName),
                controlModeManager.goToMode(ControlMode.DEFAULT_MODE)));

    var cmd = driveTraj.cmd();

    routine.active().onTrue(DogLog.time("Timing/justDrive_%s_drive".formatted(trajName), cmd));

    return routine;
  }

  // public AutoRoutine NZPickupThenDepot(boolean mirrorY) {
  //   var routine = autoFactory.newRoutine("Auton/NZ Pickup Then Depot");

  //   var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_half_zone, routine, mirrorY);
  //   var depotTraj = withMirrorY(ChoreoTraj.LeftBumpThroughDepot, routine, mirrorY);
  //   var depotExitTraj = withMirrorY(ChoreoTraj.LeftBumpOutofDepot, routine, mirrorY);

  //   var pickupCmd = pickupTraj.cmd();
  //   var depotCmd = depotTraj.cmd();
  //   var depotExitCmd = depotExitTraj.cmd();
  //   // Firing at start

  //   routine
  //       .active()
  //       .onTrue(
  //           waitUntil(shouldFire)
  //               .andThen(autonFeed.apply(() ->
  // RotationsPerSecond.of(autonRotorScorePower.get()))));

  //   // Intaking
  //   routine.active().and(enabled).whileTrue(intake.RunIntakePower(() -> autonIntakePower.get()));

  //   // Start Auto in Default Mode -> Fire the preload
  //   routine.active().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));

  //   // Wait for 1.5 seconds while firing preload, then go to pickup
  //   routine
  //       .active()
  //       .onTrue(
  //           DogLog.time(
  //               "Timing/NZPickupThenDepot_pickup_124",
  //               sequence(
  //                   waitSeconds(1.65),
  //                   pickupCmd,
  //                   depotCmd,
  //                   drive.stopCommand().withTimeout(1.0),
  //                   depotExitCmd,
  //                   drive.stopCommand())));

  //   pickupTraj.done().onTrue(rampDownScore());

  //   return routine;
  // }

  //   public AutoRoutine NZBubblePickupThenDepotSidswipe(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Bubble Pickup Then Depot Sideswipe");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_bubble, routine, mirrorY);
  //     var depotTraj = withMirrorY(ChoreoTraj.LeftBumpThroughDepot_sideways, routine, mirrorY);
  //     var crossBump = withMirrorY(ChoreoTraj.LB_Cross, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var depotCmd = depotTraj.cmd();
  //     var crossCmd = crossBump.cmd();
  //     // Firing at start

  //     routine
  //         .active()
  //         .onTrue(
  //             waitUntil(shouldFire)
  //                 .andThen(autonFeed.apply(() ->
  // RotationsPerSecond.of(autonRotorScorePower.get())))
  //                 .withName("waitThenFire"));

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     // Start Auto in Default Mode -> Fire the preload
  //     routine
  //         .active()
  //         .onTrue(
  //             controlModeManager
  //                 .goToMode(ControlMode.DEFAULT_MODE)
  //                 .withTimeout(1.6)
  //                 .andThen(controlModeManager.goToMode(ControlMode.PAUSE_MODE)));

  //     pickupTraj
  //         .active()
  //         .and(
  //             controlModeManager
  //                 .isMode(ControlMode.DEFAULT_MODE)
  //                 .onTrue(
  //
  // waitUntil(shouldFire).andThen(rampDownScore()).withName("waitThenTurboFire")));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZPickupThenDepotBubbleSideswipe_pickup_124",
  //                 sequence(waitSeconds(1.65), pickupCmd, depotCmd, drive.stopCommand())
  //                     .withTimeout(18)
  //                     .andThen(crossCmd, drive.stopCommand())
  //                     .withName("Combined Auto")));

  //     return routine;
  //   }

  //   public AutoRoutine NZPickupThenDepotSideswipe(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Pickup Then Depot Sideswipe");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_half_zone, routine, mirrorY);
  //     var depotTraj = withMirrorY(ChoreoTraj.LeftBumpThroughDepot_sideways, routine, mirrorY);
  //     var crossBump = withMirrorY(ChoreoTraj.LB_Cross, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var depotCmd = depotTraj.cmd();
  //     var crossCmd = crossBump.cmd();
  //     // Firing at start

  //     routine
  //         .active()
  //         .onTrue(
  //             waitUntil(shouldFire)
  //                 .andThen(autonFeed.apply(() ->
  // RotationsPerSecond.of(autonRotorScorePower.get())))
  //                 .withName("waitThenFire"));

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     // Start Auto in Default Mode -> Fire the preload
  //     routine
  //         .active()
  //         .onTrue(
  //             controlModeManager
  //                 .goToMode(ControlMode.DEFAULT_MODE)
  //                 .withTimeout(1.6)
  //                 .andThen(controlModeManager.goToMode(ControlMode.PAUSE_MODE)));

  //     pickupTraj
  //         .active()
  //         .and(
  //             controlModeManager
  //                 .isMode(ControlMode.DEFAULT_MODE)
  //                 .onTrue(
  //
  // waitUntil(shouldFire).andThen(rampDownScore()).withName("waitThenTurboFire")));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZPickupThenDepotSideswipe_pickup_124",
  //                 sequence(waitSeconds(1.65), pickupCmd, depotCmd, drive.stopCommand())
  //                     .withTimeout(18)
  //                     .andThen(crossCmd, drive.stopCommand())
  //                     .withName("Combined Auto")));

  //     return routine;
  //   }

  //   public AutoRoutine CubeRanch(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/CubeRanch");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_half_zone, routine, mirrorY);
  //     var depotTraj = withMirrorY(ChoreoTraj.LeftBumpThroughDepot_sideways, routine, mirrorY);
  //     var crossBump = withMirrorY(ChoreoTraj.LB_Cross, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var depotCmd = depotTraj.cmd();
  //     var crossCmd = crossBump.cmd();
  //     // Firing at start

  //     routine
  //         .active()
  //         .onTrue(
  //             waitUntil(shouldFire)
  //                 .andThen(autonFeed.apply(() ->
  // RotationsPerSecond.of(autonRotorScorePower.get())))
  //                 .withName("waitThenFire"));

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     // Start Auto in Default Mode -> Fire the preload
  //     routine
  //         .active()
  //         .onTrue(
  //             controlModeManager
  //                 .goToMode(ControlMode.DEFAULT_MODE)
  //                 .withTimeout(1.6)
  //                 .andThen(controlModeManager.goToMode(ControlMode.PAUSE_MODE)));

  //     pickupTraj
  //         .active()
  //         .and(
  //             controlModeManager
  //                 .isMode(ControlMode.DEFAULT_MODE)
  //                 .onTrue(
  //
  // waitUntil(shouldFire).andThen(rampDownScore()).withName("waitThenTurboFire")));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZPickupThenDepotSideswipe_pickup_124",
  //                 sequence(waitSeconds(4.65), pickupCmd, drive.stopCommand())
  //                     .withTimeout(18)
  //                     .andThen(crossCmd, drive.stopCommand())
  //                     .withName("Combined Auto")));

  //     return routine;
  //   }

  //   public AutoRoutine NZPickupThenDepotSideswipeAvoidPartner(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Pickup Then Depot Sideswipe Avoid Partner");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_half_zone_avoid_partner, routine,
  // mirrorY);
  //     var depotTraj = withMirrorY(ChoreoTraj.LeftBumpThroughDepot_sideways, routine, mirrorY);
  //     var crossBump = withMirrorY(ChoreoTraj.LB_Cross, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var depotCmd = depotTraj.cmd();
  //     var crossCmd = crossBump.cmd();
  //     // Firing at start

  //     routine
  //         .active()
  //         .onTrue(
  //             waitUntil(shouldFire)
  //                 .andThen(autonFeed.apply(() ->
  // RotationsPerSecond.of(autonRotorScorePower.get())))
  //                 .withName("waitThenFire"));

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     // Start Auto in Default Mode -> Fire the preload
  //     routine
  //         .active()
  //         .onTrue(
  //             controlModeManager
  //                 .goToMode(ControlMode.DEFAULT_MODE)
  //                 .withTimeout(1.6)
  //                 .andThen(controlModeManager.goToMode(ControlMode.PAUSE_MODE)));

  //     pickupTraj
  //         .active()
  //         .and(
  //             controlModeManager
  //                 .isMode(ControlMode.DEFAULT_MODE)
  //                 .onTrue(
  //
  // waitUntil(shouldFire).andThen(rampDownScore()).withName("waitThenTurboFire")));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZPickupThenDepotSideswipePartnerAvoid_pickup_124",
  //                 sequence(waitSeconds(1.65), pickupCmd, depotCmd, drive.stopCommand())
  //                     .withTimeout(18)
  //                     .andThen(crossCmd, drive.stopCommand())
  //                     .withName("27's doom and demise")));

  //     return routine;
  //   }

  //   public AutoRoutine NZDoubleDip(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Pickup Double Dip");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LeftBump_DoubleDip_1$0, routine, mirrorY);
  //     var pickupTraj2 = withMirrorY(ChoreoTraj.LeftBump_DoubleDip_1$1, routine, mirrorY);

  //     var pickupTraj3 = withMirrorY(ChoreoTraj.LBThroughNZ_bubble, routine, mirrorY);
  //     var crossBump = withMirrorY(ChoreoTraj.LB_Cross_2, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var pickupCmd2 = pickupTraj2.cmd();
  //     var pickupCmd3 = pickupTraj3.cmd();
  //     var crossCmd = crossBump.cmd();
  //     // Firing at start

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     routine
  //         .active()
  //         .and(enabled)
  //         .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
  //         .and(shouldFire)
  //         .whileTrue(autonFeed.apply(() -> RotationsPerSecond.of(autonRotorScorePower.get())));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZDoubleDip_pickup_124",
  //                 sequence(
  //                         waitSeconds(0.15),
  //                         pickupCmd,
  //                         pickupCmd2,
  //                         drive.stopCommand().withTimeout(2.5),
  //                         pickupCmd3,
  //                         drive.stopCommand())
  //                     .withTimeout(19)
  //                     .andThen(crossCmd, drive.stopCommand())
  //                     .withName("Combined Auto")));

  //     return routine;
  //   }

  //   public AutoRoutine NZDoubleSweep(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Pickup Double Sweep");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_nearest, routine, mirrorY);
  //     var pickupTraj2 = withMirrorY(ChoreoTraj.LBThroughNZ_nearest, routine, mirrorY);

  //     var crossBump = withMirrorY(ChoreoTraj.LB_Cross, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var pickupCmd2 = pickupTraj2.cmd();
  //     var crossCmd = crossBump.cmd();
  //     // Firing at start

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     routine
  //         .active()
  //         .and(enabled)
  //         .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
  //         .and(shouldFire)
  //         .whileTrue(autonFeed.apply(() -> RotationsPerSecond.of(autonRotorScorePower.get())));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZDoubleDip_pickup_124",
  //                 sequence(
  //                         waitSeconds(0.15),
  //                         pickupCmd,
  //                         drive.stopCommand().withTimeout(2.5),
  //                         pickupCmd2,
  //                         drive.stopCommand())
  //                     .withTimeout(19)
  //                     .andThen(crossCmd, drive.stopCommand())
  //                     .withName("Combined Auto")));

  //     return routine;
  //   }

  //   public AutoRoutine NZSingleDipAutoDepot(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Pickup SingleDipDepot");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LeftBump_DoubleDip_1_BullDog$0, routine, mirrorY);
  //     var pickupTraj2 = withMirrorY(ChoreoTraj.LeftBump_DoubleDip_1_BullDog$1, routine, mirrorY);

  //     var pickupTraj3 = withMirrorY(ChoreoTraj.LeftBumpThroughDepot_sideways, routine, mirrorY);
  //     var crossBump = withMirrorY(ChoreoTraj.LB_Cross, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var pickupCmd2 = pickupTraj2.cmd();
  //     var pickupCmd3 = pickupTraj3.cmd();
  //     var crossCmd = crossBump.cmd();
  //     // Firing at start

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     routine
  //         .active()
  //         .and(enabled)
  //         .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
  //         .and(shouldFire)
  //         .whileTrue(autonFeed.apply(() -> RotationsPerSecond.of(autonRotorScorePower.get())));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZSingleDipDepot_pickup_124",
  //                 sequence(
  //                         waitSeconds(0.15),
  //                         pickupCmd,
  //                         pickupCmd2,
  //                         drive.stopCommand().withTimeout(2.0),
  //                         pickupCmd3,
  //                         drive.stopCommand())
  //                     .withTimeout(19)
  //                     .andThen(crossCmd, drive.stopCommand())
  //                     .withName("Combined Auto")));

  //     return routine;
  //   }

  //   public AutoRoutine NZPickupThenNZ(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Pickup Then NZ");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_half_zone, routine, mirrorY);
  //     var secondPickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_endinNZ, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var secondPickupCmd = secondPickupTraj.cmd();

  //     // Firing
  //     routine
  //         .active()
  //         .onTrue(
  //             waitUntil(shouldFire)
  //                 .andThen(autonFeed.apply(() ->
  // RotationsPerSecond.of(autonRotorScorePower.get()))));

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     // Start Auto in Default Mode -> Fire the preload
  //     routine.active().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZPickupThenNZ_pickup_124",
  //                 sequence(
  //                     waitSeconds(1.65),
  //                     pickupCmd,
  //                     drive.stopCommand().withTimeout(7.0),
  //                     secondPickupCmd,
  //                     drive.stopCommand())));

  //     pickupTraj.done().onTrue(rampDownScore());

  //     return routine;
  //   }

  //   public AutoRoutine NZPickupThenDepotShallowSideswipe(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Pickup Then Depot Shallow Sideswipe");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_half_zone_shallow, routine, mirrorY);
  //     var depotTraj = withMirrorY(ChoreoTraj.LeftBumpThroughDepot_sideways, routine, mirrorY);
  //     var crossBump = withMirrorY(ChoreoTraj.LB_Cross, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var depotCmd = depotTraj.cmd();
  //     var crossCmd = crossBump.cmd();
  //     // Firing at start

  //     routine
  //         .active()
  //         .onTrue(
  //             waitUntil(shouldFire)
  //                 .andThen(autonFeed.apply(() ->
  // RotationsPerSecond.of(autonRotorScorePower.get())))
  //                 .withName("waitThenFire"));

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     // Start Auto in Default Mode -> Fire the preload
  //     routine
  //         .active()
  //         .onTrue(
  //             controlModeManager
  //                 .goToMode(ControlMode.DEFAULT_MODE)
  //                 .withTimeout(1.6)
  //                 .andThen(controlModeManager.goToMode(ControlMode.PAUSE_MODE)));

  //     pickupTraj
  //         .active()
  //         .and(
  //             controlModeManager
  //                 .isMode(ControlMode.DEFAULT_MODE)
  //                 .onTrue(
  //
  // waitUntil(shouldFire).andThen(rampDownScore()).withName("waitThenTurboFire")));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZPickupThenDepotShallowSideswipe_pickup_124",
  //                 sequence(waitSeconds(1.65), pickupCmd, depotCmd, drive.stopCommand())
  //                     .withTimeout(18)
  //                     .andThen(crossCmd, drive.stopCommand())
  //                     .withName("503 is going down")));

  //     return routine;
  //   }

  //   public AutoRoutine NZPickupTrickyThenDepotShallowSideswipe(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Pickup Tricky Then Depot Shallow
  // Sideswipe");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LeftBump_OpponentHub, routine, mirrorY);
  //     var depotTraj = withMirrorY(ChoreoTraj.LeftBumpThroughDepot_sideways, routine, mirrorY);
  //     var crossBump = withMirrorY(ChoreoTraj.LB_Cross, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var depotCmd = depotTraj.cmd();
  //     var crossCmd = crossBump.cmd();
  //     // Firing at start

  //     routine
  //         .active()
  //         .onTrue(
  //             waitUntil(shouldFire)
  //                 .andThen(autonFeed.apply(() ->
  // RotationsPerSecond.of(autonRotorScorePower.get())))
  //                 .withName("waitThenFire"));

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     // Start Auto in Default Mode -> Fire the preload
  //     routine
  //         .active()
  //         .onTrue(
  //             controlModeManager
  //                 .goToMode(ControlMode.DEFAULT_MODE)
  //                 .withTimeout(1.6 + 1.0)
  //                 .andThen(controlModeManager.goToMode(ControlMode.PAUSE_MODE)));

  //     pickupTraj
  //         .active()
  //         .and(
  //             controlModeManager
  //                 .isMode(ControlMode.DEFAULT_MODE)
  //                 .onTrue(
  //
  // waitUntil(shouldFire).andThen(rampDownScore()).withName("waitThenTurboFire")));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZPickupThenDepotShallowSideswipe_pickup_124",
  //                 sequence(waitSeconds(1.65 + 1.0), pickupCmd, depotCmd, drive.stopCommand())
  //                     .withTimeout(18)
  //                     .andThen(crossCmd, drive.stopCommand())
  //                     .withName("27 is going down")));

  //     return routine;
  //   }

  //   // Shallower Versions of Above Autos
  //   public AutoRoutine NZPickupThenDepotShallowOld(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Pickup Then Depot Shallow Old");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_half_zone_shallow, routine, mirrorY);
  //     var depotTraj = withMirrorY(ChoreoTraj.LeftBumpThroughDepot, routine, mirrorY);
  //     var depotExitTraj = withMirrorY(ChoreoTraj.LeftBumpOutofDepot, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var depotCmd = depotTraj.cmd();
  //     var depotExitCmd = depotExitTraj.cmd();
  //     // Firing at start

  //     routine
  //         .active()
  //         .onTrue(
  //             waitUntil(shouldFire)
  //                 .andThen(autonFeed.apply(() ->
  // RotationsPerSecond.of(autonRotorScorePower.get()))));

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     // Start Auto in Default Mode -> Fire the preload
  //     routine.active().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZPickupThenDepot_Shallow_pickup_124",
  //                 sequence(
  //                     waitSeconds(1.65),
  //                     pickupCmd,
  //                     depotCmd,
  //                     drive.stopCommand().withTimeout(1.0),
  //                     depotExitCmd,
  //                     drive.stopCommand())));

  //     pickupTraj.done().onTrue(rampDownScore());

  //     return routine;
  //   }

  //   public AutoRoutine NZPickupThenNZShallow(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Pickup Then NZ Shallow");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_half_zone, routine, mirrorY);
  //     var secondPickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_endinNZ, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var secondPickupCmd = secondPickupTraj.cmd();

  //     // Firing
  //     routine
  //         .active()
  //         .onTrue(
  //             waitUntil(shouldFire)
  //                 .andThen(autonFeed.apply(() ->
  // RotationsPerSecond.of(autonRotorScorePower.get()))));

  //     // Intaking
  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     // Start Auto in Default Mode -> Fire the preload
  //     routine.active().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));

  //     // Wait for 1.5 seconds while firing preload, then go to pickup
  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZPickupThenNZ_Shallow_pickup_124",
  //                 sequence(
  //                     waitSeconds(1.65),
  //                     pickupCmd,
  //                     drive.stopCommand().withTimeout(7.0),
  //                     secondPickupCmd,
  //                     drive.stopCommand())));

  //     pickupTraj.done().onTrue(rampDownScore());

  //     return routine;
  //   }

  //   public AutoRoutine NZDoublePickupShorterFirstVolley(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Double Pickup Short First Volley");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_bubble, routine, mirrorY);
  //     var farPickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_nearest, routine, mirrorY);
  //     var lineupTraj = withMirrorY(ChoreoTraj.LB_LineUpForNextStep, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var farPickupCmd = farPickupTraj.cmd();
  //     var lineupCmd = lineupTraj.cmd();

  //     routine.active().onTrue(controlModeManager.goToMode(ControlMode.PAUSE_MODE));
  //     pickupTraj.done().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));
  //     lineupTraj.done().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));
  //     farPickupTraj.active().onTrue(controlModeManager.goToMode(ControlMode.PAUSE_MODE));
  //     farPickupTraj.done().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));

  //     pickupTraj.atTime("Score").onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));

  //     routine
  //         .active()
  //         .and(enabled)
  //         .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
  //         .and(shouldFire)
  //         .whileTrue(rampDownScore());

  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     routine
  //         .active()
  //         .onTrue(
  //             DogLog.time("Timing/NZDoublePickup_pickup_146",
  // waitSeconds(0.15).andThen(pickupCmd)));
  //     pickupTraj.done().onTrue(DogLog.time("Timing/NZDoublePickup_lineup_147", lineupCmd));
  //     lineupTraj
  //         .done()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZDoublePickup_farPickup_148", new
  // WaitCommand(1.0).andThen(farPickupCmd)));
  //     lineupTraj
  //         .done()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZDoublePickup_HoldState_152",
  //                 drive.defer(
  //                     () -> drive.HoldState(lineupTraj.getFinalPose().get(), new
  // ChassisSpeeds()))));
  //     return routine;
  //   }

  //   public AutoRoutine NZDoublePickupLongerFirstVolley(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Double Pickup Longer First Volley");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_bubble, routine, mirrorY);
  //     var farPickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_nearest, routine, mirrorY);
  //     var lineupTraj = withMirrorY(ChoreoTraj.LB_LineUpForNextStep, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     var farPickupCmd = farPickupTraj.cmd();
  //     var lineupCmd = lineupTraj.cmd();

  //     routine.active().onTrue(controlModeManager.goToMode(ControlMode.PAUSE_MODE));
  //     pickupTraj.done().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));
  //     lineupTraj.done().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));
  //     farPickupTraj.active().onTrue(controlModeManager.goToMode(ControlMode.PAUSE_MODE));
  //     farPickupTraj.done().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));

  //     routine
  //         .active()
  //         .and(enabled)
  //         .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
  //         .and(shouldFire)
  //         .whileTrue(rampDownScore());

  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     routine.active().onTrue(DogLog.time("Timing/NZDoublePickup_pickup_146", pickupCmd));
  //     pickupTraj.done().onTrue(DogLog.time("Timing/NZDoublePickup_lineup_147", lineupCmd));
  //     lineupTraj
  //         .done()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZDoublePickup_farPickup_148",
  //                 new WaitCommand(2.25).andThen(farPickupCmd)));
  //     farPickupTraj
  //         .done()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZDoublePickup_HoldState_152",
  //                 drive.defer(
  //                     () ->
  //                         drive.HoldState(farPickupTraj.getFinalPose().get(), new
  // ChassisSpeeds()))));
  //     return routine;
  //   }

  //   public AutoRoutine NZFeed(boolean mirrorY) {
  //     var routine = autoFactory.newRoutine("Auton/NZ Feed");

  //     var pickupTraj = withMirrorY(ChoreoTraj.LBThroughNZ_full_zone, routine, mirrorY);

  //     var pickupCmd = pickupTraj.cmd();
  //     pickupCmd = pickupTraj.resetOdometry().andThen(pickupCmd).withName(pickupCmd.getName());

  //     routine.active().onTrue(controlModeManager.goToMode(ControlMode.DEFAULT_MODE));

  //     routine
  //         .active()
  //         .and(enabled)
  //         .and(controlModeManager.isMode(ControlMode.DEFAULT_MODE))
  //         .and(shouldFire)
  //         .whileTrue(autonFeed.apply(() -> RotationsPerSecond.of(autonRotorFeedPower.get())));

  //     routine.active().and(enabled).whileTrue(intake.RunIntakePower(() ->
  // autonIntakePower.get()));

  //     routine.active().onTrue(DogLog.time("Timing/NZDoublePickup_pickup_146", pickupCmd));
  //     pickupTraj
  //         .done()
  //         .onTrue(
  //             DogLog.time(
  //                 "Timing/NZDoublePickup_lineup_147",
  //                 drive.defer(
  //                     () -> drive.HoldState(pickupTraj.getFinalPose().get(), new
  // ChassisSpeeds()))));
  //     return routine;
  //   }

  public AutoRoutine preheater() {
    return justDrive(ChoreoTraj.warmup, false);
  }
}
