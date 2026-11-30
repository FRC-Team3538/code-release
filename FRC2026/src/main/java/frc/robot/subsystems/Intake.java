package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import dev.doglog.DogLog;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.CanBusManager;
import frc.robot.constants.Constants.IntakeConfig;
import frc.robot.lib.PowerConsumptionTracker;
import frc.robot.lib.RJLog;
import java.util.function.Supplier;

public class Intake extends SubsystemBase {

  private final IntakeConfig config;
  private final TalonFX leftMotor;
  private final TalonFX rightMotor;

  /** Cached status signal for efficient CAN bus usage */
  private final StatusSignal<Current> intakeTorqueCurrentSignal;

  private VoltageOut intakeRequest = new VoltageOut(0).withEnableFOC(false);

  private final StatusSignal<AngularVelocity> velocitySignal;

  private final StatusSignal<Current> rightTorqueCurrentSignal;

  private final StatusSignal<AngularVelocity> rightVelocitySignal;

  private final Follower followerRequest = new Follower(21, MotorAlignmentValue.Opposed);

  public Intake(IntakeConfig config, CanBusManager canBusManager) {
    this.config = config;

    this.leftMotor = config.LeftMotorID().TalonFX();
    this.rightMotor = config.RightMotorID().TalonFX();

    this.leftMotor.getConfigurator().apply(config.LeftMotorConfig());
    this.rightMotor.getConfigurator().apply(config.RightMotorConfig());

    this.rightMotor.setControl(followerRequest);

    // Initialize cached status signal (false = don't auto-refresh)
    intakeTorqueCurrentSignal = leftMotor.getTorqueCurrent(false);
    velocitySignal = leftMotor.getVelocity(false);
    rightTorqueCurrentSignal = rightMotor.getTorqueCurrent(false);
    rightVelocitySignal = rightMotor.getVelocity(false);

    // Register signal with CAN bus manager for batch refreshing
    canBusManager
        .signalsFor(config.LeftMotorID().bus())
        .register(intakeTorqueCurrentSignal, velocitySignal);
    canBusManager
        .signalsFor(config.RightMotorID().bus())
        .register(rightTorqueCurrentSignal, rightVelocitySignal);
    setDefaultCommand(idle());
  }

  public void registerPowerConsumption(PowerConsumptionTracker tracker) {
    tracker.registerGroup("Intake", config.LeftMotorID().bus(), leftMotor, rightMotor);
  }

  String leftConnectionFault = "Intake Left Motor is not connected";
  String rightConnectionFault = "Intake Right Motor is not connected";

  @Override
  public void periodic() {
    DogLog.time("Timing/periodic_Intake");
    if (!leftMotor.isConnected() || !rightMotor.isConnected()) {
      RJLog.logFault(leftConnectionFault);
    } else {
      RJLog.clearFault(leftConnectionFault);
    }
    if (!rightMotor.isConnected()) {
      RJLog.logFault(rightConnectionFault);
    } else {
      RJLog.clearFault(rightConnectionFault);
    }
    DogLog.timeEnd("Timing/periodic_Intake");
  }

  public Command unjam() {
    return Commands.none().withName("Intake::Unjam");
  }

  public Command idle() {
    return RunIntakePower(config.IdlePower()::get).withName("Intake::Idle");
  }

  public Command intake() {
    return RunIntakePower(config.IntakePower()::get).withName("Intake::Intake");
  }

  public Command poop() {
    return RunIntakePower(config.PoopPower()::get).withName("Intake::Poop");
  }

  public Command RunIntakePower(Supplier<Double> VoltagePower) {
    return run(() -> {
          leftMotor.setControl(intakeRequest.withOutput(VoltagePower.get()));
          this.rightMotor.setControl(intakeRequest);
        })
        .withName("Intake::RunIntakePower");
  }

  public boolean intakeJammed() {
    return currentAboveThreshold(config.jamCurrentThreshold().get())
        && velocityBelowThreshold(config.jamVelocityThreshold().get());
  }

  public Trigger jamDetected() {
    return new Trigger(this::intakeJammed);
  }

  LinearFilter currentFilter = LinearFilter.movingAverage(10);
  LinearFilter velocityFilter = LinearFilter.movingAverage(10);

  public void updateFilters() {
    double current = intakeTorqueCurrentSignal.getValue().abs(Amps);
    current = currentFilter.calculate(current);
    double velocity = velocitySignal.getValue().abs(RotationsPerSecond);
    velocity = velocityFilter.calculate(velocity);
  }

  private boolean currentAboveThreshold(double threshold) {
    double statorCurrentIntake = currentFilter.lastValue();
    return Math.abs(statorCurrentIntake) > threshold;
  }

  private boolean velocityBelowThreshold(double threshold) {
    double velocity = velocityFilter.lastValue();
    return Math.abs(velocity) < threshold;
  }
}
