package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import dev.doglog.DogLog;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.CanBusManager;
import frc.robot.constants.Constants.DyeRotorConfig;
import frc.robot.lib.PowerConsumptionTracker;
import frc.robot.lib.RJLog;
import java.util.function.Supplier;

public class DyeRotorRollers extends SubsystemBase {

  private final DyeRotorConfig config;
  private final TalonFX RollerMotor;

  /** Cached status signal for efficient CAN bus usage */
  private final StatusSignal<Current> RotorRollerMotorTorqueCurrentSignal;

  private final StatusSignal<AngularVelocity> rollerVelocitySignal;

  private final double senseThreshold = 30.0;
  private final VoltageOut rollerRequest = new VoltageOut(0);

  LinearFilter currentFilter = LinearFilter.movingAverage(5);
  LinearFilter velocityFilter = LinearFilter.movingAverage(5);

  public DyeRotorRollers(DyeRotorConfig config, CanBusManager canBusManager) {
    this.config = config;

    this.RollerMotor = config.RotorRollersID().TalonFX();
    this.RollerMotor.getConfigurator().apply(config.RotorRollersConfig());

    RotorRollerMotorTorqueCurrentSignal = RollerMotor.getTorqueCurrent(false);
    rollerVelocitySignal = RollerMotor.getVelocity(false);

    // Register signal with CAN bus manager for batch refreshing
    canBusManager
        .signalsFor(config.RotorRollersID().bus())
        .register(RotorRollerMotorTorqueCurrentSignal, rollerVelocitySignal);

    setDefaultCommand(idle());
  }

  public void registerPowerConsumption(PowerConsumptionTracker tracker) {
    tracker.registerGroup("DyeRotorRollers", config.RotorRollersID().bus(), RollerMotor);
  }

  String connectionFault = "Dye Rotor Rollers Motor is not connected";

  @Override
  public void periodic() {
    DogLog.time("Timing/periodic_DyeRotorRollers");
    RJLog.log("Rotor Rollers:: RPS", rollerVelocitySignal.getValue());
    if (!RollerMotor.isConnected()) {
      RJLog.logFault(connectionFault);
    } else {
      RJLog.clearFault(connectionFault);
    }
    DogLog.timeEnd("Timing/periodic_DyeRotorRollers");
  }

  public Command RunRollerPower(Supplier<Double> VoltagePower) {
    return run(() -> {
          RollerMotor.setControl(rollerRequest.withOutput(VoltagePower.get()));
        })
        .withName("RotorRollers::RunRollerPower");
  }

  public Command unjam() {
    return Commands.none().withName("RotorRollers::Unjam");
  }

  public Command idle() {
    return RunRollerPower(config.RollerIdlePower()::get).withName("RotorRollers::Idle");
  }

  public Command feed() {
    return RunRollerPower(config.RollerFeedPower()::get).withName("RotorRollers::Feed");
  }

  public Command mix() {
    return RunRollerPower(config.RollerMixPower()::get).withName("RotorRollers::Mix");
  }

  public boolean rollersStalled() {
    return currentAboveThreshold(config.rollerFeedJamCurrentThreshold().get())
        && velocityBelowThreshold(config.rollerJamVelocityThreshold().get());
  }

  public Trigger jamDetected() {
    return new Trigger(this::rollersStalled);
  }

  private boolean currentAboveThreshold(double threshold) {
    double current = RotorRollerMotorTorqueCurrentSignal.getValueAsDouble();
    return current > threshold;
  }

  private boolean velocityBelowThreshold(double threshold) {
    double velocity = rollerVelocitySignal.getValue().in(RotationsPerSecond);
    return velocity < threshold;
  }

  public void updateFilters() {
    double current = RotorRollerMotorTorqueCurrentSignal.getValueAsDouble();
    current = currentFilter.calculate(Math.abs(current));
    double velocity = rollerVelocitySignal.getValue().in(RotationsPerSecond);
    velocity = velocityFilter.calculate(Math.abs(velocity));
  }
}
