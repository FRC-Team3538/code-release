package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.wpilibj2.command.Commands.*;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import dev.doglog.DogLog;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.CanBusManager;
import frc.robot.constants.Constants.IntakeDeployConfig;
import frc.robot.lib.PowerConsumptionTracker;
import frc.robot.lib.RJLog;
import java.util.function.Supplier;

public class IntakeDeploy extends SubsystemBase {
  public final IntakeDeployConfig config;
  private final TalonFX Motor;
  private final CANcoder Encoder;

  private final StatusSignal<Angle> motorPosition;

  private final StatusSignal<AngularVelocity> motorVelocity;

  private final StatusSignal<Current> motorTorqueCurrent;

  private final StatusSignal<Boolean> motionMagicAtTarget;

  /** CANcoder absolute position (fused feedback source; batched for CAN efficiency). */
  private final StatusSignal<Angle> encoderAbsolutePosition;

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0.0);
  private final DynamicMotionMagicVoltage otherRequest =
      new DynamicMotionMagicVoltage(
          Rotations.zero(), RotationsPerSecond.of(0.28), RotationsPerSecondPerSecond.of(2.75));

  private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0);

  private VoltageOut manualRequest = new VoltageOut(0);

  /** Linear system model for intake deploy dynamics (used in simulation). */
  private final LinearSystem<N2, N1, N2> intakeDeploySystem;

  /** DC motor simulation for intake deploy dynamics. */
  private final DCMotorSim intakeDeploySim;

  private final SysIdRoutine routine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(1).per(Second),
              Volts.of(5),
              Seconds.of(5),
              (state) -> SignalLogger.writeString("IntakeDeploy/SysId/State", state.toString())),
          new SysIdRoutine.Mechanism(this::jog, null, this));

  public IntakeDeploy(IntakeDeployConfig config, CanBusManager canBusManager) {
    this.config = config;

    var kA = config.MotorConfig().Slot0.kA;
    if (kA < 1e-5) {
      kA = 0.1;
    }

    intakeDeploySystem = LinearSystemId.createDCMotorSystem(config.MotorConfig().Slot0.kV, kA);
    intakeDeploySim = new DCMotorSim(intakeDeploySystem, DCMotor.getKrakenX44Foc(1));

    this.Motor = config.deployID().TalonFX();
    this.Motor.getConfigurator().apply(config.MotorConfig());

    this.Encoder = config.deployEncoderID().CANcoder();
    this.Encoder.getConfigurator().apply(config.EncoderConfig());

    motorPosition = Motor.getPosition(false);
    motorVelocity = Motor.getVelocity(false);
    motorTorqueCurrent = Motor.getTorqueCurrent(false);
    motionMagicAtTarget = Motor.getMotionMagicAtTarget(false);
    encoderAbsolutePosition = Encoder.getAbsolutePosition(false);

    canBusManager
        .signalsFor(config.deployID().bus())
        .register(motorPosition, motorVelocity, motorTorqueCurrent, motionMagicAtTarget);
    canBusManager.signalsFor(config.deployEncoderID().bus()).register(encoderAbsolutePosition);

    setDefaultCommand(goToIntakePosition());
  }

  public void registerPowerConsumption(PowerConsumptionTracker tracker) {
    tracker.registerGroup("IntakeDeploy", config.deployID().bus(), Motor);
  }

  String connectionFault = "Intake Deploy Motor is not connected";
  String encoderConnectionFault = "Intake Deploy Encoder is not connected";

  @Override
  public void periodic() {
    DogLog.time("Timing/periodic_IntakeDeploy");
    if (!Motor.isConnected()) {
      RJLog.logFault(connectionFault);
    } else {
      RJLog.clearFault(connectionFault);
    }
    if (!Encoder.isConnected()) {
      RJLog.logFault(encoderConnectionFault);
    } else {
      RJLog.clearFault(encoderConnectionFault);
    }
    DogLog.timeEnd("Timing/periodic_IntakeDeploy");
  }

  /**
   * Simulation periodic update: advances the intake deploy simulation based on motor voltage.
   *
   * <p>Runs multiple simulation steps per cycle to maintain stability. Updates motor sim state with
   * simulated position and velocity.
   */
  @Override
  public void simulationPeriodic() {
    var simState = Motor.getSimState();
    var gearRatio =
        config.MotorConfig().Feedback.SensorToMechanismRatio
            * config.MotorConfig().Feedback.RotorToSensorRatio;
    for (int i = 0; i < 20; i++) {
      intakeDeploySim.setInputVoltage(simState.getMotorVoltage());
      intakeDeploySim.update(0.001);

      simState.setRawRotorPosition(intakeDeploySim.getAngularPosition().times(gearRatio));
      simState.setRotorVelocity(intakeDeploySim.getAngularVelocity().times(gearRatio));
    }

    RJLog.log("IntakeDeploy/InputVoltage", intakeDeploySim.getInputVoltage());
    RJLog.log("IntakeDeploy/SimPosition", intakeDeploySim.getAngularPosition());
    RJLog.log("IntakeDeploy/SimVelocity", intakeDeploySim.getAngularVelocity());
  }

  public boolean intakeReady() {
    var current_position = motorPosition.getValue();
    return current_position.lt(config.StowPosition());
  }

  public Angle MinAngle() {
    return config.MotorConfig().SoftwareLimitSwitch.getReverseSoftLimitThresholdMeasure();
  }

  public Angle MaxAngle() {
    return config.MotorConfig().SoftwareLimitSwitch.getForwardSoftLimitThresholdMeasure();
  }

  public Angle getMotorPosition() {
    return motorPosition.getValue();
  }

  public Command zero() {
    var request = new DutyCycleOut(0).withIgnoreSoftwareLimits(true);

    return run(() -> Motor.setControl(request.withOutput(0.1)))
        .withDeadline(
            waitSeconds(0.1)
                .andThen(
                    waitUntil(
                        () -> {
                          return motorVelocity.getValue().abs(RotationsPerSecond) < 1
                              && motorTorqueCurrent.getValue().abs(Amps) > 10;
                        })))
        .andThen(runOnce(() -> Motor.setPosition(config.StowPosition())))
        .withName("IntakeDeploy::zero");
  }

  private void jog(Voltage volts) {
    Motor.setControl(manualRequest.withOutput(volts).withIgnoreSoftwareLimits(true));
  }

  private Command coast() {
    var coast = new CoastOut();
    return run(() -> Motor.setControl(coast));
  }

  private Command brake() {
    var brake = new StaticBrake();
    return run(() -> Motor.setControl(brake));
  }

  private Command lightTorqueCurrent() {
    var torqueCurrent = new TorqueCurrentFOC(-20);
    return run(() -> Motor.setControl(torqueCurrent));
  }

  public Command goToIntakePosition() {
    return goToPosition(config.IntakePosition())
        .withDeadline(waitSeconds(0.05).andThen(waitUntil(() -> motionMagicAtTarget.getValue())))
        .andThen(
            lightTorqueCurrent()
                .until(() -> Motor.getPosition().getValue().gt(config.ReDeployThreshold())))
        .repeatedly()
        .withName("IntakeDeploy::GoToIntakePosition");
  }

  public Command goToStowPosition() {
    return goToPosition(config.StowPosition()).withName("IntakeDeploy::GoToStowPosition");
  }

  public Command jostle() {
    return run(() -> Motor.setControl(otherRequest.withPosition(config.MidPosition())))
        .withName("IntakeDeploy::GoToMidPosition");
  }

  public Command goToPosition(Angle angle) {
    return run(() -> Motor.setControl(positionRequest.withPosition(angle)))
        .withName(String.format("IntakeDeploy::goToPosition(%s)", angle));
  }

  public Command goToPosition(Supplier<Angle> angleSupplier) {
    return run(() -> Motor.setControl(positionRequest.withPosition(angleSupplier.get())))
        .withName("IntakeDeploy::goToPosition");
  }

  public void aim(Angle angle) {
    Motor.setControl(positionRequest.withPosition(angle));
  }

  public Command idle() {
    return brake();
  }

  public Command manual(Supplier<Double> percentOutput) {
    return run(() -> Motor.setControl(dutyCycleRequest.withOutput(percentOutput.get())))
        .withName("IntakeDeploy::manual");
  }

  public Command sysid() {
    return routine
        .quasistatic(Direction.kForward)
        .until(() -> getMotorPosition().gt(config.StowPosition()))
        .andThen(run(() -> jog(Volts.zero())).withTimeout(0.5))
        .andThen(
            routine
                .quasistatic(Direction.kReverse)
                .until(() -> getMotorPosition().lt(config.IntakePosition())))
        .andThen(run(() -> jog(Volts.zero())).withTimeout(0.5))
        .andThen(
            routine
                .dynamic(Direction.kForward)
                .until(() -> getMotorPosition().gt(config.StowPosition())))
        .andThen(run(() -> jog(Volts.zero())).withTimeout(0.5))
        .andThen(
            routine
                .dynamic(Direction.kReverse)
                .until(() -> getMotorPosition().lt(config.IntakePosition())))
        .withName("IntakeDeploy::sysid");
  }
}
