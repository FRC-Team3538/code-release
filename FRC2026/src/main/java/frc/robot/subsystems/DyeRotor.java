package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.CanBusManager;
import frc.robot.constants.Constants.DyeRotorConfig;
import frc.robot.lib.PowerConsumptionTracker;
import frc.robot.lib.RJLog;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public class DyeRotor extends SubsystemBase {

  private final DyeRotorConfig config;
  private final TalonFX RotorMotor;

  /** Cached status signals */
  private final StatusSignal<Current> rotorMotorTorqueCurrentSignal;

  private final StatusSignal<AngularVelocity> rotorVelocitySignal;
  private final StatusSignal<Angle> rotorPosition;

  // Use Velocity control mode
  private final VelocityVoltage velocityControl = new VelocityVoltage(0).withSlot(0);
  private final PositionVoltage positionRequest = new PositionVoltage(0.0).withSlot(1);
  private final MotionMagicVelocityVoltage motionMagicRequest = new MotionMagicVelocityVoltage(0.0);
  private final CoastOut coast = new CoastOut();

  private final DoubleSubscriber feedRampRate;

  /** Linear system model for rotor dynamics (used in simulation). */
  private final LinearSystem<N2, N1, N2> rotorSystem;

  /** DC motor simulation for rotor dynamics. */
  private final DCMotorSim rotorSim;

  public DyeRotor(DyeRotorConfig config, CanBusManager canBusManager) {
    this.config = config;

    rotorSystem =
        LinearSystemId.createDCMotorSystem(
            config.RotorMotorConfig().Slot0.kV, config.RotorMotorConfig().Slot0.kA);
    rotorSim = new DCMotorSim(rotorSystem, DCMotor.getKrakenX44Foc(1));

    this.RotorMotor = config.RotorMotorID().TalonFX();

    this.RotorMotor.getConfigurator().apply(config.RotorMotorConfig());

    // Initialize cached status signals
    rotorMotorTorqueCurrentSignal = RotorMotor.getTorqueCurrent(false);
    rotorVelocitySignal = RotorMotor.getVelocity(false);
    rotorPosition = RotorMotor.getPosition(false);

    feedRampRate =
        DogLog.tunable(
            "Rotor/FeedRampRate",
            config.RotorMotorConfig().MotionMagic.MotionMagicAcceleration,
            RotationsPerSecondPerSecond,
            (accel) -> {
              RotorMotor.getConfigurator()
                  .apply(config.RotorMotorConfig().MotionMagic.withMotionMagicAcceleration(accel));
            });

    // Register signals with CAN bus manager
    canBusManager
        .signalsFor(config.RotorMotorID().bus())
        .register(rotorMotorTorqueCurrentSignal, rotorVelocitySignal, rotorPosition);

    setDefaultCommand(idle());
  }

  public void registerPowerConsumption(PowerConsumptionTracker tracker) {
    tracker.registerGroup("DyeRotor", config.RotorMotorID().bus(), RotorMotor);
  }

  String connectionFault = "Dye Rotor Motor is not connected";

  @Override
  public void periodic() {
    DogLog.time("Timing/periodic_DyeRotor");
    RJLog.log("Rotor::RPS", rotorVelocitySignal.getValue());
    if (!RotorMotor.isConnected()) {
      RJLog.logFault(connectionFault);
    } else {
      RJLog.clearFault(connectionFault);
    }
    DogLog.timeEnd("Timing/periodic_DyeRotor");
  }

  /**
   * Simulation periodic update: advances the rotor simulation based on motor voltage.
   *
   * <p>Runs multiple simulation steps per cycle to maintain stability. Updates motor sim state with
   * simulated position and velocity.
   */
  @Override
  public void simulationPeriodic() {
    var simState = RotorMotor.getSimState();
    var gearRatio = config.RotorMotorConfig().Feedback.SensorToMechanismRatio;
    for (int i = 0; i < 20; i++) {
      rotorSim.setInputVoltage(simState.getMotorVoltage());
      rotorSim.update(0.001);

      simState.setRawRotorPosition(rotorSim.getAngularPosition().times(gearRatio));
      simState.setRotorVelocity(rotorSim.getAngularVelocity().times(gearRatio));
    }

    RJLog.log("Rotor/InputVoltage", rotorSim.getInputVoltage());
    RJLog.log("Rotor/SimPosition", rotorSim.getAngularPosition());
    RJLog.log("Rotor/SimVelocity", rotorSim.getAngularVelocity());
  }

  /**
   * Main execution method for rotor velocity
   *
   * @param velocity Supplier of AngularVelocity (e.g., RotationsPerSecond.of(50))
   */
  public Command runRotorVelocity(Supplier<AngularVelocity> velocity) {
    return run(() -> {
          RotorMotor.setControl(velocityControl.withVelocity(velocity.get()));
        })
        .withName("Rotor::RunRotorVelocity");
  }

  public Command stop() {
    return run(() -> RotorMotor.setControl(coast)).withName("Rotor::Stop");
  }

  public Command turbo() {
    return runRotorVelocity(() -> RotationsPerSecond.of(config.RotorFeedTurbo().get()))
        .withName("Rotor::Turbo");
  }

  public Command feed() {
    var timer = new Timer();
    return runOnce(
            () -> {
              timer.restart();
            })
        .andThen(
            run(
                () -> {
                  var scalar = timer.get() / config.rampDownPeriod().get();
                  var interpolatedValue =
                      MathUtil.interpolate(
                          config.RotorFeedTurbo().get(), config.RotorFeedPower().get(), scalar);

                  RotorMotor.setControl(
                      velocityControl.withVelocity(RotationsPerSecond.of(interpolatedValue)));
                }))
        .unless(
            () ->
                RotorMotor.getVelocity().getValue().in(RotationsPerSecond)
                    < config.RotorFeedPower().get() * 1.5)
        .andThen(
            run(
                () ->
                    RotorMotor.setControl(
                        velocityControl.withVelocity(
                            RotationsPerSecond.of(config.RotorFeedPower().get())))))
        .withName("Rotor::Feed");
  }

  public Command idle() {
    return runRotorVelocity(() -> RotationsPerSecond.of(config.RotorIdlePower().get()))
        .withName("Rotor::Idle");
  }

  public Command mix() {
    return runRotorVelocity(() -> RotationsPerSecond.of(config.RotorMixPower().get()))
        .withName("Rotor::Mix");
  }

  public Command unjam() {
    return defer(
            () -> {
              var startPosition = rotorPosition.getValue();
              var tolerance = Degrees.of(config.RotorTolerance().get());
              var forward = startPosition.plus(Degrees.of(config.ForwardUnjamDeg().get()));
              var back = startPosition.minus(Degrees.of(config.BackwardUnjamDeg().get()));

              return goToPosition(forward)
                  .until(atPositionReached(forward, tolerance))
                  .withTimeout(0.3)
                  .andThen(
                      goToPosition(back)
                          .until(atPositionReached(back, tolerance))
                          .withTimeout(0.3));
            })
        .withName("Rotor::Unjam");
  }

  private BooleanSupplier atPositionReached(Angle target, Angle tolerance) {
    return () -> {
      double currentAngle = rotorPosition.getValue().in(Degrees);
      double targetAngle = target.in(Degrees);
      double toleranceAngle = tolerance.in(Degrees);
      return Math.abs(currentAngle - targetAngle) < toleranceAngle;
    };
  }

  public Command goToPosition(Angle angle) {
    return run(() -> RotorMotor.setControl(positionRequest.withPosition(angle)))
        .withName(String.format("Rotor::goToPosition(%s)", angle));
  }

  LinearFilter currentFilter = LinearFilter.movingAverage(5);
  LinearFilter velocityFilter = LinearFilter.movingAverage(5);

  public void updateFilters() {
    double current = rotorMotorTorqueCurrentSignal.getValueAsDouble();
    current = currentFilter.calculate(Math.abs(current));
    double velocity = rotorVelocitySignal.getValue().in(RotationsPerSecond);
    velocity = velocityFilter.calculate(Math.abs(velocity));
  }

  public boolean rotorStalled() {
    return currentAboveThreshold(config.feedJamCurrentThreshold().get())
        && velocityBelowThreshold(config.jamVelocityThreshold().get());
  }

  public Trigger feedJamDetected() {
    return new Trigger(this::rotorStalled);
  }

  public Trigger mixJamDetected() {
    return new Trigger(
        () ->
            currentAboveThreshold(config.mixJamCurrentThreshold().get())
                && velocityBelowThreshold(config.jamVelocityThreshold().get()));
  }

  private boolean currentAboveThreshold(double threshold) {
    double current = currentFilter.lastValue();
    return current > threshold;
  }

  private boolean velocityBelowThreshold(double threshold) {
    double velocity = velocityFilter.lastValue();
    return velocity < threshold;
  }

  public AngularVelocity getVelocity() {
    return rotorVelocitySignal.getValue();
  }

  public Angle getPosition() {
    return rotorPosition.getValue();
  }

  public void applyFeedHz(double feedHz) {
    double rps = config.getRps(feedHz);
    RotorMotor.setControl(velocityControl.withVelocity(RotationsPerSecond.of(rps)));
  }
}
