package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.wpilibj2.command.Commands.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import dev.doglog.DogLog;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.CanBusManager;
import frc.robot.TargetStorage;
import frc.robot.constants.Constants.TurretConfig;
import frc.robot.lib.PowerConsumptionTracker;
import frc.robot.lib.RJLog;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Supplier;

/**
 * Turret subsystem that controls the rotation of the turret mechanism.
 *
 * <p>This subsystem uses a dual-encoder system to determine absolute position. Two encoders with
 * different gear ratios are used to calculate the absolute turret position by comparing their
 * relative positions. This approach allows for absolute positioning without requiring a homing
 * sequence.
 *
 * <p>The turret can be controlled using MotionMagic for precise position control, coast mode for
 * idle state, or duty cycle control for manual jogging.
 */
public class Turret extends SubsystemBase {

  /** Configuration for the turret subsystem. */
  private final TurretConfig config;

  /** Motor controller for the turret rotation. */
  private final TalonFX Motor;

  /** First encoder (Encoder A) used in the dual-encoder system. */
  private final CANcoder EncoderA;

  /** Second encoder (Encoder B) used in the dual-encoder system. */
  private final CANcoder EncoderB;

  /**
   * Dual-encoder constant that relates the difference in encoder measurements to the absolute
   * position of the turret.
   *
   * <p>This constant is calculated based on the gear ratios of both encoders and the turret gear
   * ratio. It allows conversion from the normalized difference between encoder positions to the
   * actual turret position.
   */
  private final double K;

  /** Status signal for encoder A absolute position. */
  private final StatusSignal<Angle> encoderAPosition;

  /** Status signal for encoder B absolute position. */
  private final StatusSignal<Angle> encoderBPosition;

  /** Status signal for motor integrated encoder position. */
  private final StatusSignal<Angle> motorPosition;

  /** Status signal for motor velocity (closed-loop / ready checks). */
  private final StatusSignal<AngularVelocity> motorVelocity;

  /** Closed-loop position reference (rotations, mechanism). */
  private final StatusSignal<Double> closedLoopReference;

  /** MotionMagic position control request for smooth motion control. */
  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0.0);

  /** Coast output request for idle mode. */
  private final CoastOut coastRequest = new CoastOut();

  /** Duty cycle output request for manual jogging. */
  private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0);

  /** Voltage output request for SysId and manual control. */
  private VoltageOut manualRequest = new VoltageOut(0);

  /** Linear system model for turret dynamics (used in simulation). */
  private final LinearSystem<N2, N1, N2> turretSystem;

  /** DC motor simulation for turret dynamics. */
  private final DCMotorSim turretSim;

  /** Mechanism visualization for the turret in the dashboard. */
  private final Mechanism2d mech2d = new Mechanism2d(2, 2);

  /** Root of the mechanism visualization at center. */
  private final MechanismRoot2d root = mech2d.getRoot("Center", 1.0, 1.0);

  /** Ligament representing the turret in the mechanism visualization. */
  private final MechanismLigament2d turretModel =
      root.append(new MechanismLigament2d("Turret", 1.0, 0.0));

  private final LinearFilter encoderFilter = LinearFilter.movingAverage(10);

  /** SysId characterization routine for the turret. */
  private final SysIdRoutine routine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(1).per(Second),
              Volts.of(5),
              Seconds.of(5),
              (state) -> SignalLogger.writeString("Turret/SysId/State", state.toString())),
          new SysIdRoutine.Mechanism(this::jog, null, this));

  /**
   * Constructs a new Turret subsystem.
   *
   * <p>Initializes the motor and encoders with the provided configuration, calculates the
   * dual-encoder constant K, and applies all motor and encoder configurations.
   *
   * @param config The turret configuration containing motor IDs, encoder IDs, gear ratios, and
   *     configuration objects
   */
  public Turret(TurretConfig config, CanBusManager canBusManager) {
    this.config = config;

    turretSystem =
        LinearSystemId.createDCMotorSystem(
            config.MotorConfig().Slot0.kV, config.MotorConfig().Slot0.kA);
    turretSim = new DCMotorSim(turretSystem, DCMotor.getKrakenX44Foc(1));

    K =
        config.EncoderAGear()
            * config.EncoderBGear()
            / (config.TurretGear() * (config.EncoderAGear() - config.EncoderBGear()));

    this.Motor = config.TurretID().TalonFX();
    this.EncoderA = config.EncoderAID().CANcoder();
    this.EncoderB = config.EncoderBID().CANcoder();

    this.Motor.getConfigurator().apply(config.MotorConfig());
    this.EncoderA.getConfigurator().apply(config.EncoderAConfig());
    this.EncoderB.getConfigurator().apply(config.EncoderBConfig());

    SmartDashboard.putData("Turret/Mechanism", mech2d);

    motorPosition = Motor.getPosition(false);
    motorVelocity = Motor.getVelocity(false);
    closedLoopReference = Motor.getClosedLoopReference(false);
    encoderAPosition = EncoderA.getAbsolutePosition(false);
    encoderBPosition = EncoderB.getAbsolutePosition(false);

    canBusManager
        .signalsFor(config.TurretID().bus())
        .register(
            motorPosition, motorVelocity, closedLoopReference, encoderAPosition, encoderBPosition);

    syncMotorPosition();

    setDefaultCommand(idle());
  }

  public void registerPowerConsumption(PowerConsumptionTracker tracker) {
    tracker.registerGroup("Turret", config.TurretID().bus(), Motor);
  }

  String connectionFault = "Turret Motor is not connected";
  String encoderAConnectionFault = "Turret Encoder A is not connected";
  String encoderBConnectionFault = "Turret Encoder B is not connected";
  String divergenceFault = "Turret Position Mismatch";
  String notZeroedFault = "Turret is not zeroed";

  public Command sync() {
    LinearFilter frontEncoderFilter = LinearFilter.movingAverage(10);
    LinearFilter backEncoderFilter = LinearFilter.movingAverage(10);

    var request = new StaticBrake();
    var samples = new AtomicInteger(0);

    return new FunctionalCommand(
            () -> {
              samples.set(0);
              zeroed = false;
              Motor.setControl(request);
            },
            () -> {
              if (EncoderA.isConnected() && EncoderB.isConnected()) {
                samples.incrementAndGet();
                frontEncoderFilter.calculate(encoderAPosition.getValue().in(Rotations));
                backEncoderFilter.calculate(encoderBPosition.getValue().in(Rotations));
              }
            },
            (interrupted) -> {
              var frontEncoderPosition = frontEncoderFilter.lastValue();
              var backEncoderPosition = backEncoderFilter.lastValue();

              var position = getEncoderPosition(frontEncoderPosition, backEncoderPosition);
              if (!interrupted) {
                Motor.setPosition(position, 0);
                zeroed = true;
                System.out.println("Turret Zeroed!");
              } else {
                System.out.println("Turret Zero was Interrupted, Be Careful!");
              }
            },
            () -> samples.get() > 50,
            this)
        .ignoringDisable(true)
        .withName("Turret::zero");
  }

  /**
   * Periodic update: checks encoder/motor position divergence and logs state.
   *
   * <p>Logs a fault if the motor position diverges from the encoder position beyond the configured
   * threshold. Updates the mechanism visualization to reflect current turret angle.
   */
  @Override
  public void periodic() {
    DogLog.time("Timing/periodic_Turret");
    if (Motor.hasResetOccurred()) {
      zeroed = false;
    }

    if (!zeroed) {
      RJLog.logFault(notZeroedFault);
    } else {
      RJLog.clearFault(notZeroedFault);
    }
    if (!Motor.isConnected()) {
      RJLog.logFault(connectionFault);
    } else {
      RJLog.clearFault(connectionFault);
    }
    if (!EncoderA.isConnected()) {
      RJLog.logFault(encoderAConnectionFault);
    } else {
      RJLog.clearFault(encoderAConnectionFault);
    }
    if (!EncoderB.isConnected()) {
      RJLog.logFault(encoderBConnectionFault);
    } else {
      RJLog.clearFault(encoderBConnectionFault);
    }

    var divergence = getMotorPosition().minus(getEncoderPosition());
    if (divergence.in(Degrees) > config.DivergenceThreshold().get()) {
      RJLog.logFault(divergenceFault);
    } else {
      RJLog.clearFault(divergenceFault);
    }

    RJLog.log("Turret/Position/Motor", getMotorPosition());
    RJLog.log("Turret/Position/Encoder", getEncoderPosition());
    RJLog.log("Turret/Position/EncoderA", encoderAPosition.getValue());
    RJLog.log("Turret/Position/EncoderB", encoderBPosition.getValue());

    turretModel.setAngle(new Rotation2d(getMotorPosition()));
    DogLog.timeEnd("Timing/periodic_Turret");
  }

  /**
   * Simulation periodic update: advances the turret simulation based on motor voltage.
   *
   * <p>Runs multiple simulation steps per cycle to maintain stability. Updates motor sim state with
   * simulated position and velocity.
   */
  @Override
  public void simulationPeriodic() {
    var simState = Motor.getSimState();
    var gearRatio = config.MotorConfig().Feedback.SensorToMechanismRatio;
    for (int i = 0; i < 20; i++) {
      turretSim.setInputVoltage(simState.getMotorVoltage());
      turretSim.update(0.001);

      simState.setRawRotorPosition(turretSim.getAngularPosition().times(gearRatio));
      simState.setRotorVelocity(turretSim.getAngularVelocity().times(gearRatio));
    }

    RJLog.log("Turret/InputVoltage", turretSim.getInputVoltage());
    RJLog.log("Turret/SimPosition", turretSim.getAngularPosition());
    RJLog.log("Turret/SimVelocity", turretSim.getAngularVelocity());
  }

  /**
   * Gets the absolute position of the turret using the dual-encoder system.
   *
   * <p>Calculates the turret position by comparing the positions of the two encoders with different
   * gear ratios. The difference between encoder positions is normalized and scaled by the constant
   * K to determine the absolute turret position.
   *
   * @return The absolute position of the turret as an Angle
   */
  public Angle getEncoderPosition() {
    var enc_a_position = encoderAPosition.getValue().in(Rotations);
    var enc_b_position = encoderBPosition.getValue().in(Rotations);
    return getEncoderPosition(enc_a_position, enc_b_position);
  }

  private Angle getEncoderPosition(double enc_a_position, double enc_b_position) {
    var position_difference = enc_b_position - enc_a_position;
    var centered_difference = ((position_difference + 1.5) % 1) - 0.5;
    return Rotations.of(centered_difference * K);
  }

  /**
   * Checks whether the turret is ready to shoot based on position, velocity, and limits.
   *
   * <p>Considers the current position relative to the motor target, and projects the future
   * position using velocity and lag to ensure the turret will remain within limits when the shot is
   * taken.
   *
   * @param lag_constant Time constant (seconds) for projecting future position based on velocity
   * @return true if the turret is at target, within limits, and projected to stay in limits
   */
  public boolean turretReady(double lag_constant) {
    var forward_limit = config.ForwardLimit().in(Rotations);
    var reverse_limit = config.ReverseLimit().in(Rotations);
    var current_position = motorPosition.getValue().in(Rotations);
    var turret_velocity = motorVelocity.getValue().in(RotationsPerSecond);

    // TODO - is the correct acceptable range one in which the ball is scored, based on the turret
    // position at launch or the current turret position?
    // is our lag constant correct?

    var future_position = current_position + turret_velocity * lag_constant;
    var isPositionControl =
        Motor.getControlMode().getValue().equals(ControlModeValue.PositionVoltageFOC);
    var motorTarget = closedLoopReference.getValue();

    RJLog.log("turret/ready/lagConstant", lag_constant);
    RJLog.log("turret/ready/current_position", Units.rotationsToDegrees(current_position));
    RJLog.log("turret/ready/turret_velocity", Units.rotationsToDegrees(turret_velocity));
    RJLog.log("turret/ready/motor_target", Units.rotationsToDegrees(motorTarget));
    RJLog.log("turret/ready/reverse_limit", Units.rotationsToDegrees(reverse_limit));
    RJLog.log("turret/ready/forward_limit", Units.rotationsToDegrees(forward_limit));
    RJLog.log("turret/ready/future_position", Units.rotationsToDegrees(future_position));
    RJLog.log("turret/ready/acceptable_range", turretAcceptableRange.get());
    RJLog.log(
        "turret/ready/position_error",
        Units.rotationsToDegrees(Math.abs(current_position - motorTarget)));
    RJLog.log(
        "turret/ready/future_position_error",
        Units.rotationsToDegrees(Math.abs(future_position - motorTarget)));

    // SmartDashboard.putNumber("turret/ready/lagConstant", lag_constant);
    // SmartDashboard.putNumber(
    //     "turret/ready/current_position", Units.rotationsToDegrees(current_position));
    // SmartDashboard.putNumber(
    //     "turret/ready/turret_velocity", Units.rotationsToDegrees(turret_velocity));
    // SmartDashboard.putNumber("turret/ready/motor_target", Units.rotationsToDegrees(motorTarget));
    // SmartDashboard.putNumber("turret/ready/reverse_limit",
    // Units.rotationsToDegrees(reverse_limit));
    // SmartDashboard.putNumber("turret/ready/forward_limit",
    // Units.rotationsToDegrees(forward_limit));
    // SmartDashboard.putNumber(
    //     "turret/ready/future_position", Units.rotationsToDegrees(future_position));
    // SmartDashboard.putNumber("turret/ready/acceptable_range", turretAcceptableRange.get());
    // SmartDashboard.putNumber(
    //     "turret/ready/position_error",
    //     Units.rotationsToDegrees(Math.abs(current_position - motorTarget)));
    // SmartDashboard.putNumber(
    //     "turret/ready/future_position_error",
    //     Units.rotationsToDegrees(Math.abs(future_position - motorTarget)));

    return isPositionControl
        && Math.abs(future_position - motorTarget)
            < Units.degreesToRotations(turretAcceptableRange.get())
        && reverse_limit < future_position
        && future_position < forward_limit
        && Motor.isConnected();
  }

  private DoubleSubscriber acceptableLateralErrorAllianceZone =
      DogLog.tunable("Turret/LateralToleranceAllianceZone", 20.0, Inches);

  private DoubleSubscriber acceptableLateralErrorFeed =
      DogLog.tunable("Turret/LateralToleranceFeed", 40.0, Inches);

  private BooleanSubscriber useRealTarget = DogLog.tunable("Turret/useRealTarget", false);

  public boolean turretReady(
      Translation2d realTargetVector,
      Translation2d targetVector,
      ChassisSpeeds robotVelocity,
      Rotation2d robotHeading,
      Angle robotCentricOffset,
      double lag_constant,
      boolean inAllianceZone) {
    var target =
        aimFirstOrderFieldCentricTarget(
            targetVector, robotVelocity, robotHeading, robotCentricOffset);
    var turretCentricAngle = target.angle().in(Degrees);
    var turretCentricOmega = target.velocity().in(DegreesPerSecond);
    var turretAngle = getMotorPosition().in(Degrees);
    var turretVelocity = motorVelocity.getValue().in(DegreesPerSecond);

    var future_position = turretAngle + turretVelocity * lag_constant;
    var isPositionControl =
        Motor.getControlMode().getValue().equals(ControlModeValue.PositionVoltageFOC);

    var forward_limit = config.ForwardLimit().in(Degrees);
    var reverse_limit = config.ReverseLimit().in(Degrees);

    var acceptableLateralError =
        inAllianceZone
            ? acceptableLateralErrorAllianceZone.get()
            : acceptableLateralErrorFeed.get();

    var turretAngularRange =
        Units.radiansToDegrees(
            Math.atan2(Units.inchesToMeters(acceptableLateralError), targetVector.getNorm()));

    if (useRealTarget.get()) {
      turretAngularRange =
          Units.radiansToDegrees(
              Math.atan2(Units.inchesToMeters(acceptableLateralError), realTargetVector.getNorm()));
    }

    RJLog.log("turret/ready/lagConstant", lag_constant);
    RJLog.log("turret/ready/current_position", turretAngle);
    RJLog.log("turret/ready/turret_velocity", turretVelocity);
    RJLog.log("turret/ready/motor_target", turretCentricAngle);
    RJLog.log("turret/ready/reverse_limit", reverse_limit);
    RJLog.log("turret/ready/forward_limit", forward_limit);
    RJLog.log("turret/ready/future_position", future_position);
    RJLog.log("turret/ready/acceptable_range", turretAcceptableRange.get());
    RJLog.log(
        "turret/ready/position_error",
        Units.rotationsToDegrees(Math.abs(turretAngle - turretCentricAngle)));
    RJLog.log(
        "turret/ready/future_position_error",
        Units.rotationsToDegrees(Math.abs(future_position - turretCentricAngle)));

    RJLog.log("turret/ready/angularRange", turretAngularRange);

    RJLog.log(
        "turret/ready/result",
        Math.abs(future_position - turretCentricAngle) < turretAngularRange
            && reverse_limit < future_position
            && future_position < forward_limit);

    // SmartDashboard.putNumber("turret/ready/lagConstant", lag_constant);
    // SmartDashboard.putNumber("turret/ready/current_position", turretAngle);
    // SmartDashboard.putNumber("turret/ready/turret_velocity", turretVelocity);
    // SmartDashboard.putNumber("turret/ready/motor_target", turretCentricAngle);
    // SmartDashboard.putNumber("turret/ready/reverse_limit", reverse_limit);
    // SmartDashboard.putNumber("turret/ready/forward_limit", forward_limit);
    // SmartDashboard.putNumber("turret/ready/future_position", future_position);
    // SmartDashboard.putNumber("turret/ready/acceptable_range", turretAcceptableRange.get());
    // SmartDashboard.putNumber(
    //     "turret/ready/position_error", Math.abs(turretAngle - turretCentricAngle));
    // SmartDashboard.putNumber(
    //     "turret/ready/future_position_error", Math.abs(future_position - turretCentricAngle));
    //
    // SmartDashboard.putNumber("turret/ready/angularRange", turretAngularRange);
    //
    // SmartDashboard.putBoolean(
    //     "turret/ready/result",
    //     Math.abs(future_position - turretCentricAngle) < turretAngularRange
    //         && reverse_limit < future_position
    //         && future_position < forward_limit);
    //
    return isPositionControl
        && Math.abs(future_position - turretCentricAngle) < turretAngularRange
        && reverse_limit < future_position
        && future_position < forward_limit
        && Motor.isConnected();
  }

  private boolean zeroed = false;

  public boolean isZeroed() {
    return zeroed;
  }

  private DoubleSubscriber turretAcceptableRange =
      DogLog.tunable("Turret/AccuracyRange_Degrees", 10.0);

  /**
   * Gets the current position reported by the motor controller.
   *
   * <p>This returns the position from the motor's integrated encoder, which is used as the
   * source-of-truth after initialization and synchronization. The integrated encoder does not drift
   * under normal operation. Divergence between the encoder position and the motor position
   * indicates a failure of some sort, software or hardware.
   *
   * @return The motor position as an Angle
   */
  public Angle getMotorPosition() {
    return BaseStatusSignal.getLatencyCompensatedValue(motorPosition, motorVelocity);
  }

  /**
   * Synchronizes the motor controller's position with the absolute encoder position.
   *
   * <p>Sets the motor's position to match the absolute position calculated from the dual-encoder
   * system. This should be called when the turret is initialized.
   */
  public void syncMotorPosition() {
    var encoderPosition = getEncoderPosition();
    var position = encoderFilter.calculate(encoderPosition.in(Rotations));
    Motor.setPosition(Rotations.of(position), 0);
  }

  public void measureEncoderPosition() {
    var encoderPosition = getEncoderPosition();
    encoderFilter.calculate(encoderPosition.in(Rotations));
  }

  /**
   * Returns the closest angle equivalent to the target that lies within the turret limits.
   *
   * <p>Uses the shortest path from the current position. Wraps the target by ±1 rotation if needed
   * to keep it within forward and reverse limits.
   *
   * @param angle The desired target angle
   * @return The equivalent angle within limits, taking the shortest path from current position
   */
  private Angle ClosestEquivalentWithinLimits(Angle angle) {
    var forward_limit = config.ForwardLimit();
    var reverse_limit = config.ReverseLimit();
    var current_position = getMotorPosition();

    var current_rotation = new Rotation2d(current_position);
    var target_rotation = new Rotation2d(angle);
    var difference = target_rotation.minus(current_rotation).getMeasure();

    var closest_equivalent = current_position.plus(difference);
    var result = closest_equivalent;
    if (closest_equivalent.gt(forward_limit)) {
      result = closest_equivalent.minus(Rotations.of(1));
    } else if (closest_equivalent.lt(reverse_limit)) {
      result = closest_equivalent.plus(Rotations.of(1));
    }

    RJLog.log("Turret/Position/Current", current_position);
    RJLog.log("Turret/Position/CurrentRotation", current_rotation);
    RJLog.log("Turret/Position/Target", angle);
    RJLog.log("Turret/Position/TargetRotation", target_rotation);
    RJLog.log("Turret/Position/Difference", difference);
    RJLog.log("Turret/Position/ForwardLimit", forward_limit);
    RJLog.log("Turret/Position/ReverseLimit", reverse_limit);
    RJLog.log("Turret/Position/ClosestEquivalent", closest_equivalent);
    RJLog.log("Turret/Position/Result", result);

    return result;
  }

  /**
   * Converts a field-centric angle to robot-centric given the robot's heading.
   *
   * @param fieldAngle Angle in field coordinates
   * @param robotHeading Robot's current heading in field coordinates
   * @return The angle in robot-centric coordinates
   */
  private Rotation2d fieldToRobotCentric(Rotation2d fieldAngle, Rotation2d robotHeading) {
    return fieldAngle.minus(robotHeading);
  }

  /**
   * Sets the turret position to the given robot-centric angle using MotionMagic.
   *
   * @param robotCentricAngle Target angle in robot-centric coordinates
   */
  private void setTurretToRobotCentric(Rotation2d robotCentricAngle) {
    Motor.setControl(positionRequest.withPosition(robotCentricAngle.getMeasure()).withSlot(0));
  }

  public Command poop() {
    return aimAt(Rotations.of(0.0)).withName("Turret:HopperClear");
  }

  /**
   * Creates a command to aim the turret at a field-centric angle.
   *
   * <p>Continuously updates the turret to point at the given field angle by converting to
   * robot-centric coordinates using the robot's heading.
   *
   * @param fieldAngle Target angle in field coordinates
   * @param robotHeading Robot's current heading (supplier recommended for live updates)
   * @return A command that aims at the field angle
   */
  public Command aimAtFieldAngle(Rotation2d fieldAngle, Rotation2d robotHeading) {
    return run(() -> {
          var robotAngle = fieldToRobotCentric(fieldAngle, robotHeading);
          setTurretToRobotCentric(robotAngle);
        })
        .withName("Turret::aimAtFieldAngle(%s)".formatted(fieldAngle));
  }

  /**
   * Creates a command to aim the turret at a field-centric angle using suppliers.
   *
   * <p>Continuously updates the turret based on the latest field angle and robot heading from the
   * suppliers. Does nothing if either supplier returns null.
   *
   * @param fieldAngleSupplier Supplier of the target angle in field coordinates
   * @param robotHeadingSupplier Supplier of the robot's current heading
   * @return A command that aims at the supplied field angle
   */
  public Command aimAtFieldAngle(
      Supplier<Rotation2d> fieldAngleSupplier, Supplier<Rotation2d> robotHeadingSupplier) {
    return run(() -> {
          Rotation2d field = fieldAngleSupplier.get();
          Rotation2d robot = robotHeadingSupplier.get();
          if (field == null || robot == null) return;
          aimFieldCentric(field, robot);
          ;
        })
        .withName("Turret::aimAtFieldAngle");
  }

  /**
   * Creates a command to aim the turret at a specific angle using MotionMagic control.
   *
   * <p>The command will continuously update the motor control to maintain the target angle. Uses
   * MotionMagic for smooth, precise motion control.
   *
   * @param angle The target angle to aim at
   * @return A command that aims the turret at the specified angle
   */
  public Command aimAt(Angle angle) {
    return run(() -> aimTurretCentric(angle)).withName(String.format("Turret::aimAt(%s)", angle));
  }

  /**
   * Creates a command to aim the turret at a specific angle using MotionMagic control.
   *
   * <p>The command will continuously update the motor control to maintain the target angle. Uses
   * MotionMagic for smooth, precise motion control.
   *
   * @param angle The target angle to aim at
   * @return A command that aims the turret at the specified angle
   */
  public Command aimAt(Supplier<Angle> angle) {
    return run(() -> aimTurretCentric(angle.get()))
        .withName(String.format("Turret::aimAt(%s)", angle));
  }

  public Command autoAim(
      Supplier<SwerveDriveState> driveState, TargetStorage targetStorage, Supplier<Angle> offset) {
    return run(() -> {
          var parameters = targetStorage.getHubConfig();
          var state = driveState.get();
          var speeds =
              ChassisSpeeds.fromRobotRelativeSpeeds(state.Speeds, state.Pose.getRotation());

          aimFirstOrderFieldCentric(
              parameters.target().toTranslation2d(),
              speeds,
              state.Pose.getRotation(),
              offset.get());
        })
        .withName("Turret::autoAim");
  }

  /**
   * Sets the turret to aim at the given turret-centric angle using MotionMagic.
   *
   * @param angle Target angle in turret-centric coordinates
   */
  private void aimTurretCentric(Angle angle) {
    Motor.setControl(
        positionRequest.withPosition(ClosestEquivalentWithinLimits(angle)).withSlot(0));
  }

  /**
   * Sets the turret to aim at the given robot-centric angle.
   *
   * <p>Converts from robot-centric (0 = forward) to turret-centric (0.5 rotations offset).
   *
   * @param angle Target angle in robot-centric coordinates
   */
  private void aimRobotCentric(Angle angle) {
    var turretCentric = angle.plus(Rotations.of(0.5));

    aimTurretCentric(turretCentric);
  }

  /**
   * Aims the turret at a field-centric angle.
   *
   * <p>Converts the field-centric target to robot-centric, then applies turret aim. Call this from
   * periodic or a command for continuous field-relative aiming.
   *
   * @param turretHeading Target heading in field coordinates (where the turret should point)
   * @param robotHeading Robot's current heading in field coordinates
   */
  public void aimFieldCentric(Rotation2d turretHeading, Rotation2d robotHeading) {
    var robotCentric = fieldToRobotCentric(turretHeading, robotHeading);
    aimRobotCentric(robotCentric.getMeasure());
  }

  /** Position+velocity control request for first-order lead aiming. */
  private final PositionVoltage firstOrderVelocityRequest =
      new PositionVoltage(0.0).withEnableFOC(true);

  private final DoubleSubscriber turretOffset = DogLog.tunable("Turret/offsetDeg", 0.0, Degrees);

  public boolean isInMotionMagic() {
    return Motor.getMotionMagicIsRunning().getValue();
  }

  /**
   * First-order lead aiming: computes turret angle and velocity to lead a moving target.
   *
   * <p>Uses the target vector and robot velocity to compute the angular rate needed to keep the
   * turret pointed at the target. Supports optional spray pattern for shot variation. When far from
   * target uses MotionMagic; when close uses position+velocity control for smoother tracking.
   *
   * @param targetVector Vector from robot to target in field coordinates (meters)
   * @param robotVelocity Robot's chassis velocities (translational and rotational)
   * @param robotHeading Robot's current heading in field coordinates
   */
  public void aimFirstOrderFieldCentric(
      Translation2d targetVector,
      ChassisSpeeds robotVelocity,
      Rotation2d robotHeading,
      Angle robotCentricOffset) {

    var target =
        aimFirstOrderFieldCentricTarget(
            targetVector, robotVelocity, robotHeading, robotCentricOffset);
    var turretCentricAngle = target.angle();
    var turretCentricOmega = target.velocity();
    var turretAngle = getMotorPosition();

    if (turretCentricAngle.minus(turretAngle).abs(Degrees) > 45) {
      // Far from target: use slot 1 gains to close the gap
      Motor.setControl(positionRequest.withPosition(turretCentricAngle).withSlot(1));
    } else {
      Motor.setControl(
          firstOrderVelocityRequest
              .withPosition(turretCentricAngle)
              .withVelocity(turretCentricOmega)
              .withSlot(0)
              .withUpdateFreqHz(Hertz.of(200)));
    }

    // SmartDashboard.putString("Turret/ControlMode", Motor.getAppliedControl().getName());
    RJLog.log("Turret/ControlMode", Motor.getAppliedControl().getName());
  }

  private TurretTarget aimFirstOrderFieldCentricTarget(
      Translation2d targetVector,
      ChassisSpeeds robotVelocity,
      Rotation2d robotHeading,
      Angle robotCentricOffset) {
    // omega = -(s_x * v_y - s_y * v_x) / norm_sq(s)

    var top =
        (targetVector.getX() * robotVelocity.vyMetersPerSecond
            - targetVector.getY() * robotVelocity.vxMetersPerSecond);
    var bottom = targetVector.getSquaredNorm();

    // Offset robot angular velocity
    var fieldCentricOmega = 0.0;
    // Offset robot translational velocity
    if (bottom > 1e-9) {
      // We shouldn't usually have to deal with this; if our target is directly above us, we can't
      // make the shot
      fieldCentricOmega = -top / bottom;
    }
    // Check - this is in radians per second, I think?

    var fieldCentricAngle = targetVector.getAngle();
    var robotCentricAngle = fieldCentricAngle.minus(robotHeading);

    // Apply operator-provided robot-centric offset (if non-null)
    robotCentricAngle = robotCentricAngle.plus(new Rotation2d(robotCentricOffset));

    var robotCentricOmega = fieldCentricOmega - robotVelocity.omegaRadiansPerSecond;

    var turretCentricAngle =
        robotCentricAngle
            .minus(Rotation2d.k180deg)
            .getMeasure()
            .plus(Degrees.of(turretOffset.get()));
    // .plus(Radians.of(robotCentricOmega * 0.05));
    var turretCentricOmega = RadiansPerSecond.of(robotCentricOmega);

    // Spray calc
    // Maximum left/right variation
    var sprayDistance = config.SprayConfig().SprayDistance().get();
    // Frequency of the spray pattern
    var sprayFrequency = config.SprayConfig().SprayFrequency().get();

    // Angular range of the spray pattern
    var sprayRange = Math.atan2(Units.inchesToMeters(sprayDistance), targetVector.getNorm());

    // Angle of the spray pattern at current time t
    var sprayAngle =
        Degrees.of(Math.sin(Timer.getFPGATimestamp() * sprayFrequency * 2 * Math.PI) * sprayRange);
    // Angular Velocity of the spray pattern at current time t
    var sprayOmega =
        DegreesPerSecond.of(
            Math.cos(Timer.getFPGATimestamp() * sprayFrequency * 2 * Math.PI)
                * sprayFrequency
                * 2
                * Math.PI
                * sprayRange);

    if (config.SprayConfig().EnableSpray().get()) {
      turretCentricAngle = turretCentricAngle.plus(sprayAngle);
      turretCentricOmega = turretCentricOmega.plus(sprayOmega);
    }

    turretCentricAngle = ClosestEquivalentWithinLimits(turretCentricAngle);

    var turretAngle = motorPosition.getValue();
    var turretVelocity = motorVelocity.getValue();

    RJLog.log("Turret/FirstOrder/FieldCentricOmega", fieldCentricOmega, RadiansPerSecond);
    RJLog.log("Turret/FirstOrder/RobotCentricOmega", robotCentricOmega, RadiansPerSecond);
    RJLog.log("Turret/FirstOrder/SprayAngle", sprayAngle);
    RJLog.log("Turret/FirstOrder/TurretCentricOmega", turretCentricOmega);
    RJLog.log("Turret/FirstOrder/FieldCentricAngle", fieldCentricAngle);
    RJLog.log("Turret/FirstOrder/RobotCentricAngle", robotCentricAngle);
    RJLog.log("Turret/FirstOrder/SprayOmega", sprayOmega);
    RJLog.log("Turret/FirstOrder/TurretCentricAngle", turretCentricAngle);
    RJLog.log("Turret/FirstOrder/OperatorOffset", robotCentricOffset);
    RJLog.log("Turret/FirstOrder/TurretAngle", turretAngle);
    RJLog.log("Turret/FirstOrder/TurretVelocity", turretVelocity);

    // SmartDashboard.putNumber("Turret/FirstOrder/FieldCentricOmega", fieldCentricOmega);
    // SmartDashboard.putNumber("Turret/FirstOrder/RobotCentricOmega", robotCentricOmega);
    // SmartDashboard.putNumber("Turret/FirstOrder/SprayAngle", sprayAngle.in(Degrees));
    // SmartDashboard.putNumber(
    //     "Turret/FirstOrder/TurretCentricOmega", turretCentricOmega.in(DegreesPerSecond));
    // SmartDashboard.putNumber("Turret/FirstOrder/FieldCentricAngle",
    // fieldCentricAngle.getDegrees());
    // SmartDashboard.putNumber("Turret/FirstOrder/RobotCentricAngle",
    // robotCentricAngle.getDegrees());
    // SmartDashboard.putNumber("Turret/FirstOrder/SprayOmega", sprayOmega.in(DegreesPerSecond));
    // SmartDashboard.putNumber(
    //     "Turret/FirstOrder/TurretCentricAngle", turretCentricAngle.in(Degrees));
    // SmartDashboard.putNumber("Turret/FirstOrder/OperatorOffset", robotCentricOffset.in(Degrees));
    // SmartDashboard.putNumber("Turret/FirstOrder/TurretAngle", turretAngle.in(Degrees));
    // SmartDashboard.putNumber(
    //     "Turret/FirstOrder/TurretVelocity", turretVelocity.in(DegreesPerSecond));

    return new TurretTarget(turretCentricAngle, turretCentricOmega);
  }

  private record TurretTarget(Angle angle, AngularVelocity velocity) {}

  /**
   * Creates a command to put the turret in idle mode (coast).
   *
   * <p>When idle, the motor is set to coast mode, allowing the turret to rotate freely without
   * active control.
   *
   * @return A command that sets the turret to idle/coast mode
   */
  public Command brake() {
    var request = new StaticBrake();
    return run(() -> Motor.setControl(request)).withName("Turret::brake");
  }

  public Command idle() {
    return defer(
            () -> {
              var position = getMotorPosition();
              return holdPositionLowGains(position);
            })
        .withName("Turret::idle");
  }

  private Command holdPosition(Angle position) {
    return run(() -> Motor.setControl(positionRequest.withPosition(position).withSlot(0)))
        .withName("Turret::holdPosition");
  }

  private Command holdPositionLowGains(Angle position) {
    return run(() -> Motor.setControl(positionRequest.withPosition(position).withSlot(1)))
        .withName("Turret::holdPosition");
  }

  /**
   * Creates a command to manually jog the turret at a specified percent output.
   *
   * <p>Allows direct control of the turret motor using duty cycle control. The percent output is
   * provided by a supplier, allowing for dynamic control from joysticks or other inputs.
   *
   * @param percentOutput A supplier that provides the percent output (-1.0 to 1.0)
   * @return A command that jogs the turret at the specified percent output
   */
  public Command jog(Supplier<Double> percentOutput) {
    return run(() -> Motor.setControl(dutyCycleRequest.withOutput(percentOutput.get())))
        .withName("Turret::jog");
  }

  /**
   * Applies a fixed voltage to the turret motor (used by SysId and internal control).
   *
   * @param volts Voltage to apply to the motor
   */
  private void jog(Voltage volts) {
    Motor.setControl(manualRequest.withOutput(volts));
  }

  /**
   * Creates a command to find the center position of the turret.
   *
   * <p>Currently returns a no-op command. This method should be implemented to move the turret to
   * its center/home position.
   *
   * @return A command that finds the turret center (currently a no-op)
   */
  public Command findCenter() {
    return none().withName("Turret::findCenter");
  }

  /**
   * Creates a command to run SysId characterization routines for the turret.
   *
   * <p>This command executes both quasistatic and dynamic SysId tests in forward and reverse
   * directions. The command automatically ends each test when the turret has reached a predefined
   * angular displacement in either direction.
   *
   * @return A command that runs SysId characterization tests on the turret.
   */
  public Command sysid() {
    return routine
        .quasistatic(Direction.kForward)
        .until(() -> getMotorPosition().gt(config.ForwardLimit()))
        .andThen(run(() -> Motor.setControl(new StaticBrake())).withTimeout(0.5))
        .andThen(
            routine
                .quasistatic(Direction.kReverse)
                .until(() -> getMotorPosition().lt(config.ReverseLimit())))
        .andThen(run(() -> Motor.setControl(new StaticBrake())).withTimeout(0.5))
        .andThen(
            routine
                .dynamic(Direction.kForward)
                .until(() -> getMotorPosition().gt(config.ForwardLimit())))
        .andThen(run(() -> Motor.setControl(new StaticBrake())).withTimeout(0.5))
        .andThen(
            routine
                .dynamic(Direction.kReverse)
                .until(() -> getMotorPosition().lt(config.ReverseLimit())))
        .andThen(run(() -> Motor.setControl(new StaticBrake())).withTimeout(0.5))
        .withName("Turret::sysid");
  }
}
