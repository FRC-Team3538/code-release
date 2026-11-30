package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.wpilibj2.command.Commands.*;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.CanBusManager;
import frc.robot.TargetStorage;
import frc.robot.constants.Constants.HoodConfig;
import frc.robot.lib.PowerConsumptionTracker;
import frc.robot.lib.RJLog;
import java.util.function.Supplier;

/**
 * Hood subsystem that controls the angle of the shooter hood mechanism.
 *
 * <p>This subsystem controls the hood angle using a single Kraken X60 motor with integrated encoder
 * feedback. The hood angle is adjusted to control the trajectory of game pieces shot from the
 * shooter mechanism.
 *
 * <p>The hood can be controlled using MotionMagic for precise position control, coast mode for idle
 * state, or duty cycle control for manual jogging. SysId characterization routines are also
 * available for tuning control parameters.
 */
public class Hood extends SubsystemBase {
  /** Configuration for the hood subsystem. */
  public final HoodConfig config;

  /** Motor controller for the hood angle adjustment. */
  private final TalonFX Motor;

  /** Cached motor position signal for efficient reads. */
  private final StatusSignal<Angle> motorPosition;

  private final StatusSignal<AngularVelocity> motorVelocity;

  private final StatusSignal<Current> motorTorqueCurrent;

  /** Motion Magic control request for position control. */
  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0.0);

  /** Coast control request for idle mode. */
  private final CoastOut coastRequest = new CoastOut();

  /** Duty cycle control request for manual jogging. */
  private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0);

  /** Voltage control request for SysId characterization. */
  private VoltageOut manualRequest = new VoltageOut(0);

  /** Linear system model for the hood mechanism. */
  private final LinearSystem<N2, N1, N2> hoodSystem;

  /** DC motor simulator for the hood. */
  private final DCMotorSim hoodSim;

  /** 2D mechanism visualization. */
  private final Mechanism2d mech2d = new Mechanism2d(2, 2);

  /** Root node for the mechanism visualization. */
  private final MechanismRoot2d root = mech2d.getRoot("Center", 1.0, 1.0);

  /** Ligament representing the hood in the visualization. */
  private final MechanismLigament2d hoodModel =
      root.append(new MechanismLigament2d("Hood", 1.0, 0.0));

  /** SysId routine for characterizing the hood mechanism. */
  private final SysIdRoutine routine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(1).per(Second),
              Volts.of(5),
              Seconds.of(5),
              (state) -> SignalLogger.writeString("Hood/SysId/State", state.toString())),
          new SysIdRoutine.Mechanism(this::jog, null, this));

  /**
   * Constructs a new Hood subsystem.
   *
   * <p>Initializes the motor with the provided configuration and applies all motor configurations.
   * Sets up simulation models and registers status signals with the CAN bus manager.
   *
   * @param config The hood configuration containing motor ID, gear ratios, and configuration
   *     objects
   * @param canBusManager The CAN bus manager for registering status signals
   */
  public Hood(HoodConfig config, CanBusManager canBusManager) {
    this.config = config;

    hoodSystem =
        LinearSystemId.createDCMotorSystem(
            config.MotorConfig().Slot0.kV, config.MotorConfig().Slot0.kA);
    hoodSim = new DCMotorSim(hoodSystem, DCMotor.getKrakenX44Foc(1));

    this.Motor = config.HoodID().TalonFX();
    this.Motor.getConfigurator().apply(config.MotorConfig());

    SmartDashboard.putData("Hood/Mechanism", mech2d);

    motorPosition = Motor.getPosition(false);
    motorVelocity = Motor.getVelocity(false);
    motorTorqueCurrent = Motor.getTorqueCurrent(false);

    canBusManager
        .signalsFor(config.HoodID().bus())
        .register(motorPosition, motorVelocity, motorTorqueCurrent);

    setDefaultCommand(idle());
  }

  public void registerPowerConsumption(PowerConsumptionTracker tracker) {
    tracker.registerGroup("Hood", config.HoodID().bus(), Motor);
  }

  String connectionFault = "Hood Motor is not connected";

  @Override
  public void periodic() {
    DogLog.time("Timing/periodic_Hood");
    RJLog.log("Hood/Position/Motor", getMotorPosition());

    if (!Motor.isConnected()) {
      RJLog.logFault(connectionFault);
    } else {
      RJLog.clearFault(connectionFault);
    }

    hoodModel.setAngle(new Rotation2d(getMotorPosition()));
    DogLog.timeEnd("Timing/periodic_Hood");
  }

  @Override
  public void simulationPeriodic() {
    var simState = Motor.getSimState();
    var gearRatio = config.MotorConfig().Feedback.SensorToMechanismRatio;
    for (int i = 0; i < 20; i++) {
      hoodSim.setInputVoltage(simState.getMotorVoltage());
      hoodSim.update(0.001);

      simState.setRawRotorPosition(hoodSim.getAngularPosition().times(gearRatio));
      simState.setRotorVelocity(hoodSim.getAngularVelocity().times(gearRatio));
    }

    RJLog.log("Hood/InputVoltage", hoodSim.getInputVoltage());
    RJLog.log("Hood/SimPosition", hoodSim.getAngularPosition());
    RJLog.log("Hood/SimVelocity", hoodSim.getAngularVelocity());
  }

  public Angle MinAngle() {
    return config.ReverseLimit();
  }

  public Angle MaxAngle() {
    return config.ForwardLimit();
  }

  /**
   * Gets the current position reported by the motor controller.
   *
   * @return The motor position as an Angle
   */
  public Angle getMotorPosition() {
    return motorPosition.getValue();
  }

  /**
   * Creates a command to zero/home the hood.
   *
   * <p>Currently a no-op placeholder as the hood uses absolute positioning through the motor's
   * integrated encoder.
   *
   * @return A no-op command
   */
  private boolean zeroed = false;

  public boolean isZeroed() {
    return zeroed;
  }

  // TUNE: velocity and current thresholds for zeroing
  public Command zero() {
    var request = new DutyCycleOut(0).withIgnoreSoftwareLimits(true);

    return run(() -> {
          zeroed = false;
          Motor.setControl(request.withOutput(0.1));
        })
        .withDeadline(
            waitSeconds(0.1)
                .andThen(
                    waitUntil(
                        () -> {
                          return motorVelocity.getValue().abs(RotationsPerSecond) < 1
                              && motorTorqueCurrent.getValue().abs(Amps) > 10;
                        })))
        .andThen(
            runOnce(
                () -> {
                  Motor.setPosition(config.ForwardLimit().in(Rotations));
                  zeroed = true;
                }))
        .withName("Hood::zero");
  }

  public Command zeroReverse() {
    var request = new DutyCycleOut(0).withIgnoreSoftwareLimits(true);

    return run(() -> {
          zeroed = false;
          Motor.setControl(request.withOutput(-0.1));
        })
        .withDeadline(
            waitSeconds(0.1)
                .andThen(
                    waitUntil(
                        () -> {
                          return motorVelocity.getValue().abs(RotationsPerSecond) < 1
                              && motorTorqueCurrent.getValue().abs(Amps) > 10;
                        })))
        .andThen(
            runOnce(
                () -> {
                  Motor.setPosition(config.ReverseLimit().in(Rotations));
                  zeroed = true;
                }))
        .withName("Hood::zeroReverse");
  }

  private final DoubleSubscriber hoodAdjustment =
      DogLog.tunable("Shooter/HoodOffset", 0.0, Degrees);

  public Command autoAim(TargetStorage targetStorage) {
    return run(() -> {
          var parameters = targetStorage.getHubConfig();

          aim(parameters.shot_config().pitch().plus(Degrees.of(hoodAdjustment.get())));
        })
        .withName("Hood::autoAim");
  }

  /**
   * Creates a command to aim the hood at a specific angle using MotionMagic control.
   *
   * <p>The command will continuously update the motor control to maintain the target angle. Uses
   * MotionMagic for smooth, precise motion control.
   *
   * @param angle The target angle to aim at
   * @return A command that aims the hood at the specified angle
   */
  public Command aimAt(Angle angle) {
    return run(() -> Motor.setControl(positionRequest.withPosition(angle)))
        .withName(String.format("Hood::aimAt(%s)", angle));
  }

  /**
   * Creates a command to aim the hood at an angle provided by a supplier.
   *
   * <p>This overload allows for dynamic targeting where the angle can change over time. The
   * supplier is evaluated each iteration to get the current target angle.
   *
   * @param angleSupplier A supplier that provides the target angle
   * @return A command that aims the hood at the angle provided by the supplier
   */
  public Command aimAt(Supplier<Angle> angleSupplier) {
    return run(() -> Motor.setControl(positionRequest.withPosition(angleSupplier.get())))
        .withName("Hood::aimAt");
  }

  public void aim(Angle angle) {
    Motor.setControl(positionRequest.withPosition(angle));
  }

  /**
   * Creates a command to put the hood in idle mode (coast).
   *
   * <p>When idle, the motor is set to coast mode, allowing the hood to move freely without active
   * control.
   *
   * @return A command that sets the hood to idle/coast mode
   */
  public Command idle() {
    return defer(
            () -> {
              var position = getMotorPosition();
              return holdPosition(position);
            })
        .withName("Hood::idle");
  }

  private Command holdPosition(Angle position) {
    return run(() -> Motor.setControl(positionRequest.withPosition(position)))
        .withName("Hood::holdPosition");
  }

  public Command brake() {
    var request = new StaticBrake();
    return run(() -> Motor.setControl(request));
  }

  /**
   * Creates a command to manually jog the hood at a specified percent output.
   *
   * <p>Allows direct control of the hood motor using duty cycle control. The percent output is
   * provided by a supplier, allowing for dynamic control from joysticks or other inputs.
   *
   * @param percentOutput A supplier that provides the percent output (-1.0 to 1.0)
   * @return A command that jogs the hood at the specified percent output
   */
  public Command jog(Supplier<Double> percentOutput) {
    return run(() -> Motor.setControl(dutyCycleRequest.withOutput(percentOutput.get())))
        .withName("Hood::jog");
  }

  /**
   * Applies a voltage to the hood motor for SysId characterization.
   *
   * <p>This private method is used by the SysId routine to apply controlled voltages during
   * characterization tests.
   *
   * @param volts The voltage to apply to the motor
   */
  private void jog(Voltage volts) {
    Motor.setControl(manualRequest.withOutput(volts).withIgnoreSoftwareLimits(true));
  }

  /**
   * Creates a command to run SysId characterization routines for the hood.
   *
   * <p>This command executes both quasistatic and dynamic SysId tests in forward and reverse
   * directions. The command automatically ends each test when the hood has reached a predefined
   * angular displacement in either direction.
   *
   * @return A command that runs SysId characterization tests on the hood.
   */
  public Command sysid() {
    return routine
        .quasistatic(Direction.kForward)
        .until(() -> getMotorPosition().gt(config.ForwardLimit()))
        .andThen(
            routine
                .quasistatic(Direction.kReverse)
                .until(() -> getMotorPosition().lt(config.ReverseLimit())))
        .andThen(
            routine
                .dynamic(Direction.kForward)
                .until(() -> getMotorPosition().gt(config.ForwardLimit())))
        .andThen(
            routine
                .dynamic(Direction.kReverse)
                .until(() -> getMotorPosition().lt(config.ReverseLimit())))
        .withName("Hood::sysid");
  }
}
