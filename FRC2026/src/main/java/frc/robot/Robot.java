// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.SignalLogger;
import dev.doglog.DogLog;
import dev.doglog.DogLogOptions;
import edu.wpi.first.math.MathShared;
import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.MathUsageId;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.IterativeRobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.Watchdog;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.constants.BuildConstants;
import frc.robot.constants.Constants;
import frc.robot.constants.FieldConstants;
import frc.robot.lib.RJLog;
import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.lang.reflect.Field;
import java.net.InetAddress;
import java.net.UnknownHostException;
import java.util.List;

public class Robot extends TimedRobot {
  static {
    if (isReal()) {
      RJLog.setOptions(
          new DogLogOptions()
              .withCaptureConsole(true)
              .withLogExtras(true)
              .withNtPublish(false)
              .withCaptureNt(false)
              .withCaptureDs(true)
              .withUseLogThread(false)
              .withNtTunables(true));
    } else {
      RJLog.setOptions(new DogLogOptions().withCaptureNt(true).withCaptureDs(true));
    }
  }

  private final RobotContainer m_robotContainer;
  private final GcStatsCollector gcStatsCollector = new GcStatsCollector();

  public Robot() {
    SignalLogger.enableAutoLogging(true);

    // It's okay these are equal right now, it's nice to have because we will likely reconfigure
    // these.
    // TODO: Evaluate use of a log thread

    RJLog.log("Metadata/Project_Name", BuildConstants.MAVEN_NAME);
    RJLog.log("Metadata/Git_SHA", BuildConstants.GIT_SHA);
    RJLog.log("Metadata/Git_Date", BuildConstants.GIT_DATE);
    RJLog.log("Metadata/Build_Date", BuildConstants.BUILD_DATE);
    RJLog.log("Metadata/Git_Branch", BuildConstants.GIT_BRANCH);
    RJLog.log("Metadata/Build_Timestamp", BuildConstants.GIT_DATE);
    RJLog.log("Metadata/Git_Dirty", BuildConstants.DIRTY > 0);
    RJLog.log("Metadata/Real_Robot", isReal());
    RJLog.log("Metadata/Serial_NO", RobotController.getSerialNumber());

    // SmartDashboard.putString("Metadata/Serial_NO", RobotController.getSerialNumber());
    // SmartDashboard.putBoolean("Metadata/is_beta", Constants.is_beta());

    RJLog.log("Metadata/is_beta", Constants.is_beta());

    try {
      RJLog.log("Metadata/Hostname", InetAddress.getLocalHost().getHostName());
    } catch (UnknownHostException e) {
      RJLog.log("Metadata/Hostname", "Unknown");
    }

    RJLog.log(
        "Metadata/Platform",
        "%s %s (%s)"
            .formatted(
                System.getProperty("os.name").replace(" ", ""),
                System.getProperty("os.version"),
                System.getProperty("os.arch")));

    try {
      Field watchdogField = IterativeRobotBase.class.getDeclaredField("m_watchdog");
      watchdogField.setAccessible(true);
      Watchdog watchdog = (Watchdog) watchdogField.get(this);
      watchdog.setTimeout(Constants.loopPeriodWatchdogSecs);
    } catch (Exception e) {
      RJLog.logFault(Faults.WATCHDOG_SET_TIMEOUT_FAILED);
    }
    CommandScheduler.getInstance().setPeriod(Constants.loopPeriodWatchdogSecs);

    DriverStation.silenceJoystickConnectionWarning(true);

    // Silence Rotation2d warnings
    var mathShared = MathSharedStore.getMathShared();
    MathSharedStore.setMathShared(
        new MathShared() {
          @Override
          public void reportError(String error, StackTraceElement[] stackTrace) {
            if (error.startsWith("x and y components of Rotation2d are zero")) {
              return;
            }
            mathShared.reportError(error, stackTrace);
          }

          @Override
          public void reportUsage(MathUsageId id, int count) {
            mathShared.reportUsage(id, count);
          }

          @Override
          public double getTimestamp() {
            return mathShared.getTimestamp();
          }
        });

    RoboRioSim.setTeamNumber(3538);

    m_robotContainer = new RobotContainer();

    CommandScheduler.getInstance().onCommandInitialize(RJLog::logInitializedCommand);
    CommandScheduler.getInstance().onCommandFinish(RJLog::logFinishedCommand);
    CommandScheduler.getInstance().onCommandInterrupt(RJLog::logInterruptedCommand);

    RobotController.setBrownoutVoltage(Volts.of(6.0));

    warmUpCommand = m_robotContainer.warmUp();

    CommandScheduler.getInstance()
        .schedule(
            RJLog.time(
                    "Timing/warmUpCommand",
                    m_robotContainer
                        .turret
                        .sync()
                        .alongWith(m_robotContainer.autos.preheater().cmd())
                        .andThen(warmUpCommand))
                .ignoringDisable(true));

    WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
  }

  private Command warmUpCommand;
  private double end;

  @Override
  public void robotPeriodic() {
    // Threads.setCurrentThreadPriority(true, 1);
    var start = Timer.getFPGATimestamp();
    // SmartDashboard.putNumber("Timing/robotPeriodicExternal", start - end);
    RJLog.timeEnd("Timing/robotPeriodicExternal");
    RJLog.time("Timing/robotPeriodic");
    RJLog.time("Timing/canBusManagerRefreshAll");
    m_robotContainer.canBusManager.refreshAll();
    RJLog.timeEnd("Timing/canBusManagerRefreshAll");

    RJLog.time("Timing/dyerotorUpdateFilters");
    m_robotContainer.dyerotor.updateFilters();
    RJLog.timeEnd("Timing/dyerotorUpdateFilters");

    RJLog.time("Timing/dyerotorRollersUpdateFilters");
    m_robotContainer.rotorRollers.updateFilters();
    RJLog.timeEnd("Timing/dyerotorRollersUpdateFilters");

    RJLog.time("Timing/intakeUpdateFilters");
    m_robotContainer.intake.updateFilters();
    RJLog.timeEnd("Timing/intakeUpdateFilters");

    RJLog.time("Timing/mechanismTelemetry");
    m_robotContainer.mechanismTelemetry();
    RJLog.timeEnd("Timing/mechanismTelemetry");

    RJLog.time("Timing/headingSnapSelectorUpdate");
    m_robotContainer.headingSnapSelector.update();
    RJLog.timeEnd("Timing/headingSnapSelectorUpdate");

    RJLog.time("Timing/feedPresetSelectorUpdate");
    m_robotContainer.feedPresetSelector.update();
    RJLog.timeEnd("Timing/feedPresetSelectorUpdate");

    RJLog.time("Timing/deepFeedTargetSelectorUpdate");
    m_robotContainer.deepFeedTargetSelector.update();
    RJLog.timeEnd("Timing/deepFeedTargetSelectorUpdate");

    RJLog.time("Timing/feedTargetSelectorUpdate");
    m_robotContainer.feedTargetSelector.update();
    RJLog.timeEnd("Timing/feedTargetSelectorUpdate");

    RJLog.time("Timing/scorePresetSelectorUpdate");
    m_robotContainer.scorePresetSelector.update();
    RJLog.timeEnd("Timing/scorePresetSelectorUpdate");

    RJLog.time("Timing/centerOfRotationSelectorUpdate");
    m_robotContainer.centerOfRotationSelector.update();
    RJLog.timeEnd("Timing/centerOfRotationSelectorUpdate");

    RJLog.time("Timing/aimAtTarget");
    // m_robotContainer.aimAtDefaultFeed();
    // m_robotContainer.aimAtHub();
    // m_robotContainer.aimAtSpecificTarget();
    m_robotContainer.aimAtDebugTarget();
    RJLog.timeEnd("Timing/aimAtTarget");

    RJLog.time("Timing/hubTriggerScoreOrFeedShiftColor");
    m_robotContainer.hubTrigger.scoreOrFeedShiftColor();
    RJLog.timeEnd("Timing/hubTriggerScoreOrFeedShiftColor");

    RJLog.time("Timing/hubTriggerScoreOrFeedShift");
    m_robotContainer.hubTrigger.scoreOrFeedShift();
    RJLog.timeEnd("Timing/hubTriggerScoreOrFeedShift");

    RJLog.time("Timing/hubTriggerGetCurrentShift");
    m_robotContainer.hubTrigger.getCurrentShift();
    RJLog.timeEnd("Timing/hubTriggerGetCurrentShift");

    SmartDashboard.putString("Match/CurrentShift", m_robotContainer.hubTrigger.getCurrentShift());
    SmartDashboard.putString("Match/ShiftType", m_robotContainer.hubTrigger.scoreOrFeedShift());
    SmartDashboard.putString(
        "Match/ShiftColor", m_robotContainer.hubTrigger.scoreOrFeedShiftColor().toHexString());
    SmartDashboard.putNumber(
        "Match/ShiftRemainingTime", m_robotContainer.hubTrigger.getShiftRemainingTime());

    RJLog.time("Timing/commandSchedulerRun");
    CommandScheduler.getInstance().run();
    RJLog.timeEnd("Timing/commandSchedulerRun");

    RJLog.time("Timing/gcStatsCollectorUpdate");
    gcStatsCollector.update();
    RJLog.timeEnd("Timing/gcStatsCollectorUpdate");

    RJLog.log("Operator::RightTriggerValue", m_robotContainer.operator.getRightTriggerAxis());
    // SmartDashboard.putBoolean("GTSAM/Seeded", VisionIOPhotonVision.gtsamSeeded);
    RJLog.time("Timing/updateLEDs");
    m_robotContainer.updateLEDs();
    RJLog.timeEnd("Timing/updateLEDs");
    RJLog.timeEnd("Timing/robotPeriodic");
    end = Timer.getFPGATimestamp();
    // SmartDashboard.putNumber("Timing/robotPeriodic", end - start);
    RJLog.time("Timing/robotPeriodicExternal");
    // Threads.setCurrentThreadPriority(false, 1);

    DogLog.log("Field/aprilTagLayout", FieldConstants.aprilTags());
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    warmUpCommand.cancel();
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  @Override
  public void teleopInit() {
    warmUpCommand.cancel();

    if (isSimulation()) {
      m_robotContainer.hubTrigger.StartTimer(140);
    } else {
      m_robotContainer.hubTrigger.StartTimer(DriverStation.getMatchTime());
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}

  @Override
  public void simulationPeriodic() {
    m_robotContainer.physics();
  }

  private static final class GcStatsCollector {
    private List<GarbageCollectorMXBean> gcBeans = ManagementFactory.getGarbageCollectorMXBeans();
    private final long[] lastTimes = new long[gcBeans.size()];
    private final long[] lastCounts = new long[gcBeans.size()];

    public void update() {
      long accumTime = 0;
      long accumCounts = 0;
      for (int i = 0; i < gcBeans.size(); i++) {
        long gcTime = gcBeans.get(i).getCollectionTime();
        long gcCount = gcBeans.get(i).getCollectionCount();
        accumTime += gcTime - lastTimes[i];
        accumCounts += gcCount - lastCounts[i];

        lastTimes[i] = gcTime;
        lastCounts[i] = gcCount;
      }

      RJLog.log("Timing/GCTime", accumTime / 1000.0);
      RJLog.log("Timing/GCCounts", accumCounts);
      // SmartDashboard.putNumber("Timing/GCTimeMS", accumTime / 1000.0);
      // SmartDashboard.putNumber("Timing/GCCounts", accumCounts);
    }
  }
}
