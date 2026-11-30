package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static edu.wpi.first.wpilibj2.command.Commands.waitSeconds;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import dev.doglog.DogLog;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.CanBusManager;
import frc.robot.TargetStorage;
import frc.robot.constants.Constants.ShooterConfig;
import frc.robot.lib.PowerConsumptionTracker;
import frc.robot.lib.RJLog;
import java.util.function.Supplier;

public class Shooter extends SubsystemBase {
  // FieldConstants fieldConstants;
  // FieldGeometry fieldGeometry;
  Drive drivetrain;

  private final ShooterConfig config;
  private final TalonFX LeftMotor;
  // private final TalonFX LeftSecondaryMotor;
  private final TalonFX RightMotor;

  // private final TalonFX RightSecondaryMotor;

  /** Cached status signals for efficient CAN bus usage */
  private final StatusSignal<AngularVelocity> velocitySignal;

  private final StatusSignal<Current> leftTorqueCurrentSignal;
  private final StatusSignal<Voltage> leftVoltageSignal;

  private final StatusSignal<Current> rightTorqueCurrentSignal;

  private final StatusSignal<Double> closedLoopReferenceSignal;

  // private final StatusSignal<Current> rightSecondaryTorqueCurrentSignal;

  /**
   * Rotor-side velocity for SysId stop detection (distinct from mechanism {@link #velocitySignal}).
   */
  private final StatusSignal<AngularVelocity> rotorVelocitySignal;

  private final double shotThreshold = 55.0;

  private final TorqueCurrentFOC currentControl = new TorqueCurrentFOC(0);
  private final VoltageOut voltageControl = new VoltageOut(0);
  private final VelocityTorqueCurrentFOC velocityControl =
      new VelocityTorqueCurrentFOC(0).withSlot(1).withOverrideCoastDurNeutral(true);
  private final CoastOut coast = new CoastOut();
  private final Follower followMain;
  private final Follower followMainOpposed;

  private final VelocityVoltage newVelocityControl =
      new VelocityVoltage(0).withSlot(0).withEnableFOC(true);

  private final SysIdRoutine shooterRoutine;

  public Shooter(ShooterConfig config, CanBusManager canBusManager) {
    this.config = config;

    this.LeftMotor = config.LeftMotorID().TalonFX();
    // this.LeftSecondaryMotor = config.LeftSecondaryMotorID().TalonFX();

    this.RightMotor = config.RightMotorID().TalonFX();
    // this.RightSecondaryMotor = config.RightSecondaryID().TalonFX();

    this.LeftMotor.getConfigurator().apply(config.LeftMotorConfig());
    // this.LeftSecondaryMotor.getConfigurator().apply(config.LeftSecondaryMotorConfig());
    this.RightMotor.getConfigurator().apply(config.RightMotorConfig());
    // this.RightSecondaryMotor.getConfigurator().apply(config.RightSecondaryMotorConfig());

    // Initialize cached status signals (false = don't auto-refresh)
    velocitySignal = LeftMotor.getVelocity(false);
    rotorVelocitySignal = LeftMotor.getRotorVelocity(false);
    leftTorqueCurrentSignal = LeftMotor.getTorqueCurrent(false);
    // leftSecondaryTorqueCurrentSignal = LeftSecondaryMotor.getTorqueCurrent(false);
    rightTorqueCurrentSignal = RightMotor.getTorqueCurrent(false);
    // rightSecondaryTorqueCurrentSignal = RightSecondaryMotor.getTorqueCurrent(false);

    closedLoopReferenceSignal = LeftMotor.getClosedLoopReference(false);

    leftVoltageSignal = LeftMotor.getMotorVoltage(false);

    leftVoltageSignal.setUpdateFrequency(Hertz.of(500));

    // Register signals with CAN bus manager for batch refreshing
    canBusManager
        .signalsFor(config.LeftMotorID().bus())
        .register(
            velocitySignal,
            rotorVelocitySignal,
            leftTorqueCurrentSignal,
            // leftSecondaryTorqueCurrentSignal,
            rightTorqueCurrentSignal,
            closedLoopReferenceSignal,
            leftVoltageSignal); // ,
    // rightSecondaryTorqueCurrentSignal);

    this.shooterRoutine =
        new SysIdRoutine(
            config.SysIdConfig(),
            new SysIdRoutine.Mechanism(
                amps -> {
                  // Both motors pull same current to share the flywheel load
                  LeftMotor.setControl(voltageControl.withOutput(amps.in(Volts)));
                  // LeftSecondaryMotor.setControl(currentControl.withOutput(amps.in(Volts)));
                  RightMotor.setControl(voltageControl.withOutput(amps.in(Volts)));
                  // RightSecondaryMotor.setControl(currentControl.withOutput(amps.in(Volts)));
                },
                null,
                this,
                "shooter"));

    followMain = new Follower(config.LeftMotorID().ID(), MotorAlignmentValue.Aligned);
    followMainOpposed = new Follower(config.LeftMotorID().ID(), MotorAlignmentValue.Opposed);

    // this.LeftSecondaryMotor.setControl(followMain);
    this.RightMotor.setControl(followMainOpposed);
    // this.RightSecondaryMotor.setControl(followMainOpposed);

    setDefaultCommand(idle());
  }

  public void registerPowerConsumption(PowerConsumptionTracker tracker) {
    tracker.registerGroup(
        "Shooter",
        config.LeftMotorID().bus(),
        LeftMotor,
        // LeftSecondaryMotor,
        RightMotor); // ,
    // RightSecondaryMotor);
  }

  public Command idle() {
    return run(() -> LeftMotor.setControl(coast)).withName("Shooter::Idle");
  }

  public Trigger getShotDetectedTrigger() {
    return new Trigger(this::shotDetected);
  }

  private final LinearFilter velocityFilter = LinearFilter.movingAverage(4);

  public Command primeCommand(AngularVelocity shotVelocity) {
    return run(() -> prime(shotVelocity, false)).withName("Shooter::Prime");
  }

  public Command primeCommand(Supplier<LinearVelocity> shotVelocity) {
    return run(() -> prime(targetSpeedFromLaunchVelocity(shotVelocity.get()), false));
  }

  private double lastTimestamp = 0;

  public Command autoAim(TargetStorage targetStorage, Supplier<Boolean> feeding) {
    return run(() -> {
          var parameters = targetStorage.getHubConfig();
          var lastParameters = targetStorage.getLastHubTarget();
          var currentTimestamp = Timer.getFPGATimestamp();

          var accel = MetersPerSecondPerSecond.zero();
          if (lastParameters != null) {
            var lastVelocity = lastParameters.shot_config().launch_velocity();
            accel =
                parameters
                    .shot_config()
                    .launch_velocity()
                    .minus(lastVelocity)
                    .div(Seconds.of(currentTimestamp - lastTimestamp));

            if (accel.lt(MetersPerSecondPerSecond.zero())) {
              accel = MetersPerSecondPerSecond.zero();
            }
          }

          prime(parameters.shot_config().launch_velocity(), feeding.get(), accel);
          lastTimestamp = currentTimestamp;
        })
        .withName("Shooter::AutoAim");
  }

  public void prime(AngularVelocity shotVelocity, boolean feeding) {
    prime(shotVelocity, feeding, RotationsPerSecondPerSecond.zero());
  }

  public void prime(AngularVelocity shotVelocity, boolean feeding, AngularAcceleration accel) {
    double rps = shotVelocity.in(RotationsPerSecond);

    if (rps < 1) {
      LeftMotor.setControl(coast);
      // LeftSecondaryMotor.setControl(coast);
      RightMotor.setControl(coast);
      // RightSecondaryMotor.setControl(coast);

      return;
    }

    // rps = 25.8;

    if (feeding) {
      newVelocityControl.withSlot(1).withAcceleration(accel);
    } else {
      newVelocityControl.withSlot(0).withAcceleration(0);
    }

    LeftMotor.setControl(newVelocityControl.withVelocity(rps));
    // this.LeftSecondaryMotor.setControl(followMain);
    this.RightMotor.setControl(followMainOpposed);
    // this.RightSecondaryMotor.setControl(followMainOpposed);
  }

  public void prime(LinearVelocity linearVelocity, boolean feeding) {
    prime(linearVelocity, feeding, MetersPerSecondPerSecond.zero());
  }

  public void prime(
      LinearVelocity linearVelocity, boolean feeding, LinearAcceleration linearAccel) {
    var velocity = targetSpeedFromLaunchVelocity(linearVelocity);
    var accel = targetAccelFromLaunchAccel(linearAccel);
    // SmartDashboard.putNumber("Aim/SOTM/MPS", linearVelocity.in(MetersPerSecond));
    // SmartDashboard.putNumber("Aim/SOTM/RPM", velocity.in(RotationsPerSecond));
    prime(velocity, feeding, accel);
  }

  String leftConnectionFault = "Upper Left Flywheel Motor is not connected";
  String rightConnectionFault = "Upper Right Flywheel Motor is not connected";
  String leftSecondaryConnectionFault = "Lower Left Flywheel Motor is not connected";
  String rightSecondaryConnectionFault = "Lower Right Flywheel Motor is not connected";

  @Override
  public void periodic() {
    DogLog.time("Timing/periodic_Shooter");
    RJLog.log("Shooter/RPM", getVelocity());
    RJLog.log("Shooter/atTarget", atTarget());
    RJLog.log("Shooter/LaunchVelocity", getLaunchVelocity());
    // SmartDashboard.putNumber("Shooter/RPS", getVelocity().in(RotationsPerSecond));

    var reference = closedLoopReferenceSignal.getValue();
    var velocity = velocitySignal.getValue().in(RotationsPerSecond);
    velocityFilter.calculate(velocity);

    SignalLogger.writeDouble("Shooter/FilteredVelocity4", velocityFilter.lastValue());

    SignalLogger.writeDouble("Shooter/ClosedLoopError4", reference - velocityFilter.lastValue());

    if (!LeftMotor.isConnected()) {
      RJLog.logFault(leftConnectionFault);
    } else {
      RJLog.clearFault(leftConnectionFault);
    }
    if (!RightMotor.isConnected()) {
      RJLog.logFault(rightConnectionFault);
    } else {
      RJLog.clearFault(rightConnectionFault);
    }
    // if (!LeftSecondaryMotor.isConnected()) {
    //   RJLog.logFault(leftSecondaryConnectionFault);
    // } else {
    //   RJLog.clearFault(leftSecondaryConnectionFault);
    // }
    // if (!RightSecondaryMotor.isConnected()) {
    //   RJLog.logFault(rightSecondaryConnectionFault);
    // } else {
    //   RJLog.clearFault(rightSecondaryConnectionFault);
    // }

    var leftCurrentLimits = config.LeftMotorConfig().CurrentLimits;
    var rightCurrentLimits = config.LeftMotorConfig().CurrentLimits;

    if (DriverStation.isEnabled()) {
      if (reference - velocityFilter.lastValue() > 10
          && leftCurrentLimits.StatorCurrentLimit > config.lowerStatorLimit().in(Amps)) {
        LeftMotor.getConfigurator()
            .apply(leftCurrentLimits.withStatorCurrentLimit(config.lowerStatorLimit()), 0);
        RightMotor.getConfigurator()
            .apply(rightCurrentLimits.withStatorCurrentLimit(config.lowerStatorLimit()), 0);
      } else if (reference - velocityFilter.lastValue() < 10
          && leftCurrentLimits.StatorCurrentLimit < config.higherStatorLimit().in(Amps)) {
        LeftMotor.getConfigurator()
            .apply(leftCurrentLimits.withStatorCurrentLimit(config.higherStatorLimit()), 0);
        RightMotor.getConfigurator()
            .apply(rightCurrentLimits.withStatorCurrentLimit(config.higherStatorLimit()), 0);
      }
    } else if (leftCurrentLimits.StatorCurrentLimit > config.lowerStatorLimit().in(Amps)) {
      LeftMotor.getConfigurator()
          .apply(leftCurrentLimits.withStatorCurrentLimit(config.lowerStatorLimit()), 0);
      RightMotor.getConfigurator()
          .apply(rightCurrentLimits.withStatorCurrentLimit(config.lowerStatorLimit()), 0);
    }
    DogLog.timeEnd("Timing/periodic_Shooter");
  }

  private final DoubleSubscriber errorThreshold =
      DogLog.tunable("Shooter/ErrorThresholdRPS", 5.0, RotationsPerSecond);
  private final DoubleSubscriber errorLowerThreshold =
      DogLog.tunable("Shooter/ErrorLowerThresholdRPS", 1.0, RotationsPerSecond);

  /**
   * Latched by {@link #canFire()}: when closed-loop error exceeds the upper threshold, {@code
   * canFire()} stays false until error drops below the lower threshold (hysteresis in the “bad”
   * region).
   */
  private boolean velocityReadyForFire = true;

  public boolean canFire() {
    var target = closedLoopReferenceSignal.getValue();
    var measurement = velocityFilter.lastValue();
    double error = target - measurement;
    double upper = errorThreshold.get();
    double lower = errorLowerThreshold.get();

    if (error > upper) {
      velocityReadyForFire = false;
    } else if (error < lower) {
      velocityReadyForFire = true;
    }
    return velocityReadyForFire;
  }

  public LinearVelocity MaxLaunchSpeed() {
    return getLaunchVelocity(config.MaxRPM());
  }

  public AngularVelocity getSpinForLaunchVelocity(LinearVelocity launchVelocity_measure) {
    var rpm = targetSpeedFromLaunchVelocity(launchVelocity_measure);
    return getSpin(rpm);
  }

  // private DoubleSubscriber velocityDebug = RJLog.tunable("Shooter/VelocityDebug", 0.0);

  public AngularVelocity getVelocity() {
    return velocitySignal.getValue();
  }

  private LinearVelocity getLaunchVelocity(AngularVelocity velocity) {
    // Step 1: Surface speed of flywheel
    var flywheelSurfaceSpeed =
        (velocity.in(RotationsPerSecond)) * config.FlywheelDiameter().in(Meters) * Math.PI;
    // Step 2: Surface speed of hood wheel
    var hoodWheelSurfaceSpeed = 0;
    // velocity.in(RotationsPerSecond) * config.HoodwheelDiameter().in(Meters) * Math.PI;
    return MetersPerSecond.of(
        (flywheelSurfaceSpeed + hoodWheelSurfaceSpeed) / 2 * config.slipFactor().get()
            - config.fudgeFactor().get());
  }

  private AngularVelocity getSpin(AngularVelocity velocity) {
    // Step 1: Surface speed of flywheel
    var flywheelSurfaceSpeed =
        velocity.in(RotationsPerSecond) * config.FlywheelDiameter().in(Meters) * Math.PI;
    // Step 2: Surface speed of hood wheel
    var hoodWheelSurfaceSpeed =
        velocity.in(RotationsPerSecond) * config.HoodwheelDiameter().in(Meters) * Math.PI;
    var spin = (flywheelSurfaceSpeed - hoodWheelSurfaceSpeed) * config.slipFactor().get();
    return RotationsPerSecond.of(spin / (Units.inchesToMeters(5.9) * Math.PI));
  }

  public LinearVelocity getLaunchVelocity() {
    return getLaunchVelocity(getVelocity());
  }

  public AngularVelocity targetSpeedFromLaunchVelocity(LinearVelocity launchVelocity) {
    var launchSpeed = launchVelocity.in(MetersPerSecond) + config.fudgeFactor().get();

    // SmartDashboard.putNumber("AIM/SOTM/launchSpeed", launchSpeed);

    // Math says the flywheel speed is 2 the launch speed (dividied by slip factor)
    var flywheelSurfaceSpeed = launchSpeed * 2.0 / config.slipFactor().get();

    // SmartDashboard.putNumber("AIM/SOTM/SurfaceSpeed", flywheelSurfaceSpeed);

    var flywheelAngularVelocity =
        flywheelSurfaceSpeed
            / ((config.FlywheelDiameter().in(Meters)
                    + config.HoodwheelDiameter().in(Meters) * config.HoodGearRatio())
                * Math.PI);

    // SmartDashboard.putNumber("AIM/SOTM/angVel", flywheelAngularVelocity);

    return RotationsPerSecond.of(flywheelAngularVelocity);
  }

  public AngularAcceleration targetAccelFromLaunchAccel(LinearAcceleration launchAccelMeasure) {
    var launchAccel = launchAccelMeasure.in(MetersPerSecondPerSecond);

    // SmartDashboard.putNumber("AIM/SOTM/launchAccel", launchAccel);

    // Math says the flywheel speed is 2 the launch speed (dividied by slip factor)
    var flywheelSurfaceAccel = launchAccel * 2.0 / config.slipFactor().get();

    // SmartDashboard.putNumber("AIM/SOTM/SurfaceAccel", flywheelSurfaceAccel);

    var flywheelAngularAccel =
        flywheelSurfaceAccel
            / ((config.FlywheelDiameter().in(Meters)
                    + config.HoodwheelDiameter().in(Meters) * config.HoodGearRatio())
                * Math.PI);

    // SmartDashboard.putNumber("AIM/SOTM/angAccel", flywheelAngularAccel);

    return RotationsPerSecondPerSecond.of(flywheelAngularAccel);
  }

  public AngularVelocity getTargetVelocity() {
    // velocityControl stores the value in RPS
    return RotationsPerSecond.of(velocityControl.Velocity);
  }

  public boolean atTarget() {
    double error = Math.abs(getVelocity().minus(getTargetVelocity()).in(RPM));
    return error < (config.error()).in(RPM); // 50 RPM tolerance
  }

  private boolean shotDetected() {
    return shotDetected(shotThreshold);
  }

  private boolean shotDetected(double threshold) {
    double statorCurrent = leftTorqueCurrentSignal.getValueAsDouble();
    // double secondaryStatorCurrent = leftSecondaryTorqueCurrentSignal.getValueAsDouble();
    double rightStatorCurrent = rightTorqueCurrentSignal.getValueAsDouble();
    // double rightSecondaryStatorCurrent = rightSecondaryTorqueCurrentSignal.getValueAsDouble();

    boolean detected = Math.abs(statorCurrent) > threshold;
    boolean detected2 = false; // Math.abs(secondaryStatorCurrent) > threshold;
    boolean detected3 = Math.abs(rightStatorCurrent) > threshold;
    boolean detected4 = false; // Math.abs(rightSecondaryStatorCurrent) > threshold;

    boolean shotDetected = detected || detected2 || detected3 || detected4;
    return shotDetected;
  }

  public Command sysidShooter() {
    return shooterRoutine
        .quasistatic(Direction.kForward)
        .withTimeout(4)
        .andThen(stopAndWait())
        .andThen(shooterRoutine.quasistatic(Direction.kReverse).withTimeout(4))
        .andThen(stopAndWait())
        .andThen(shooterRoutine.dynamic(Direction.kForward).withTimeout(4))
        .andThen(stopAndWait())
        .andThen(shooterRoutine.dynamic(Direction.kReverse).withTimeout(4))
        .andThen(stopAndWait())
        .withName("Shooter::SysIdShooter");
  }

  private Command stopAndWait() {
    return run(() -> {
          LeftMotor.setControl(coast);
        })
        .until(() -> rotorVelocitySignal.getValue().abs(RPM) < config.STOPPED().in(RPM))
        .andThen(waitSeconds(0.5));
  }
}
