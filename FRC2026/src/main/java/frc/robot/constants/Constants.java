package frc.robot.constants;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.configs.ClosedLoopGeneralConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.HardwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.Slot2Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import dev.doglog.DogLog;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.units.AngularAccelerationUnit;
import edu.wpi.first.units.LinearAccelerationUnit;
import edu.wpi.first.units.VelocityUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.generated.BetaTunerConstants;
import frc.robot.generated.CompTunerConstants;
import frc.robot.lib.gtsam.GtsamInterface;
import frc.robot.model.AimSystem.AimParameters;
import frc.robot.model.AimSystem.SprayParameters;
import frc.robot.oi.ControlMode;
import frc.robot.subsystems.Drive;
import java.util.Map;

public class Constants {
  private static final String BETA_SERIAL_NO = "032238A3";

  public static boolean is_beta() {
    return RobotController.getSerialNumber().equals(BETA_SERIAL_NO);
  }

  public static Drive createDrivetrain(GtsamInterface gtsam) {
    if (is_beta()) {
      return BetaTunerConstants.createDrivetrain(gtsam);
    }

    return CompTunerConstants.createDrivetrain(gtsam);
  }

  public static final double loopPeriodWatchdogSecs = 0.2;
  private static final CANBus rioBus = CANBus.roboRIO();
  private static final CANBus canivBus = new CANBus("3538_Robot");

  private static final VelocityUnit<AngularAccelerationUnit> ANGULAR_JERK =
      RotationsPerSecondPerSecond.per(Second);

  private static final VelocityUnit<LinearAccelerationUnit> LINEAR_JERK =
      MetersPerSecondPerSecond.per(Second);

  public static record ControlsConfig(
      DoubleSubscriber MaxSpeed,
      DoubleSubscriber NZCappedMaxSpeed,
      DoubleSubscriber CappedMaxSpeed,
      DoubleSubscriber MaxRotationalRate,
      DoubleSubscriber NZCappedRotationalRate,
      DoubleSubscriber CappedRotationalRate,
      DoubleSubscriber DPadMaxSpeed,
      DoubleSubscriber DPadCappedMaxSpeed,
      ControlMode DefaultControlMode,
      BooleanSubscriber PathToAnyFace,
      BooleanSubscriber UseForceField) {
    public static final ControlsConfig DEFAULT =
        new ControlsConfig(
            DogLog.tunable("Controls/MaxSpeed", 5.0, MetersPerSecond),
            DogLog.tunable("Controls/NZCappedMaxSpeed", 3.0, MetersPerSecond),
            DogLog.tunable("Controls/CappedMaxSpeed", 1.75, MetersPerSecond),
            DogLog.tunable("Controls/MaxRotationalRate", 1.0, RotationsPerSecond),
            DogLog.tunable("Controls/NZCappedRotationalRate", 1.0, RotationsPerSecond),
            DogLog.tunable("Controls/CappedRotationalRate", 0.6, RotationsPerSecond),
            DogLog.tunable("Controls/DPadMaxSpeed", 5.0, MetersPerSecond),
            DogLog.tunable("Controls/DPadCappedMaxSpeed", 1.75, MetersPerSecond),
            ControlMode.DEFAULT_MODE,
            DogLog.tunable("Controls/PathToAnyFace", false),
            DogLog.tunable("Controls/UseForceField", false));

    public ControlsConfig {}
  }

  public static record SprayConfig(
      BooleanSubscriber EnableSpray,
      DoubleSubscriber SprayDistance,
      DoubleSubscriber SprayFrequency) {

    public SprayParameters toSprayParameters() {
      return new SprayParameters(
          EnableSpray.get(), Inches.of(SprayDistance.get()), Hertz.of(SprayFrequency.get()));
    }
  }

  public static record AimConfig(
      DoubleSubscriber MinDt,
      DoubleSubscriber MaxIterations,
      DoubleSubscriber TargetBias,
      DoubleSubscriber LagConstant,
      DoubleSubscriber Mode,
      SprayConfig SprayConfig) {
    public static final AimConfig DEFAULT =
        new AimConfig(
            DogLog.tunable("Aim/MinDt", 0.001, Seconds),
            DogLog.tunable("Aim/MaxIterations", 50.0),
            DogLog.tunable("Aim/TargetBias", 0.0, Inches),
            DogLog.tunable("Aim/LagConstant", 0.0, Seconds),
            DogLog.tunable("Aim/Mode", 1.0),
            new SprayConfig(
                DogLog.tunable("Aim/Spray/EnableSpray", false),
                DogLog.tunable("Aim/Spray/SprayDistance", 0.0, Inches),
                DogLog.tunable("Aim/Spray/SprayFrequency", 0.0, Hertz)));

    public AimParameters toAimParameters() {
      return new AimParameters(
          Seconds.of(MinDt.get()),
          (int) MaxIterations.get(),
          Inches.of(TargetBias.get()),
          Seconds.of(LagConstant.get()),
          (int) Mode.get(),
          SprayConfig.toSprayParameters());
    }
  }

  public static record ShooterConfig(
      CtreDeviceID LeftMotorID,
      CtreDeviceID LeftSecondaryMotorID,
      CtreDeviceID RightMotorID,
      CtreDeviceID RightSecondaryID,
      TalonFXConfiguration LeftMotorConfig,
      TalonFXConfiguration LeftSecondaryMotorConfig,
      TalonFXConfiguration RightMotorConfig,
      TalonFXConfiguration RightSecondaryMotorConfig,
      SysIdRoutine.Config SysIdConfig,
      Distance FlywheelDiameter,
      Distance HoodwheelDiameter,
      Double HoodGearRatio,
      DoubleSubscriber slipFactor,
      DoubleSubscriber fudgeFactor,
      DoubleSubscriber SysIDMaxRPM,
      DoubleSubscriber SysIDStoppedRPM,
      DoubleSubscriber bufferRPM,
      DoubleSubscriber errorRPM,
      AngularVelocity MaxRPM,
      Current lowerStatorLimit,
      Current higherStatorLimit) {

    public ShooterConfig {}

    public AngularVelocity CUTOFF_SPEED() {
      return RPM.of(SysIDMaxRPM.get());
    }

    public AngularVelocity STOPPED() {
      return RPM.of(SysIDStoppedRPM.get());
    }

    public AngularVelocity ShooterBuffer() {
      return RPM.of(bufferRPM.get());
    }

    public AngularVelocity error() {
      return RPM.of(errorRPM.get());
    }

    // motion magic stuff from blackout
    private static final double kMM_CruiseV = 50;
    private static final double kMM_Accel = 84;
    private static final double kMM_kV = 0;
    private static final double kMM_kA = 0;

    private static final double krakenGear = 20;
    private static final double flywheelGear = 30;
    private static final double hoodGearRatio = 30.0 / 18.0; // * 32.0 / 20.0;

    private static final Distance flywheelDiameter = Inches.of(4);
    private static final Distance hoodwheelDiameter = Inches.of(1.25 + 1.0 / 32.0); // Tape

    public static final ShooterConfig BETA =
        new ShooterConfig(
            new CtreDeviceID(11, canivBus),
            new CtreDeviceID(12, canivBus),
            new CtreDeviceID(13, canivBus),
            new CtreDeviceID(14, canivBus),
            new TalonFXConfiguration()
                .withFeedback(
                    new FeedbackConfigs().withSensorToMechanismRatio(flywheelGear / krakenGear))
                .withSlot0(
                    new Slot0Configs()
                        .withKS(3) // with sds flywheels: 8.8259 // without sds (FOC):9.4482
                        .withKV(0.002) // with sds flywheels: 0.23279 // without sds (FOC):0.11364
                        .withKA(0) // with sds flywheels: 0.71218 // without sds (FOC):0.11796
                        .withKP(12)) // with sds flywheels: 18.004 without // sds (FOC):3.1934
                .withSlot1(new Slot1Configs().withKP(99999))
                .withMotionMagic(
                    new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(kMM_CruiseV)
                        .withMotionMagicAcceleration(kMM_Accel)
                        .withMotionMagicExpo_kV(kMM_kV)
                        .withMotionMagicExpo_kA(kMM_kA))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withInverted(InvertedValue.CounterClockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Coast))
                .withTorqueCurrent(
                    new TorqueCurrentConfigs()
                        .withPeakForwardTorqueCurrent(Amps.of(45))
                        .withPeakReverseTorqueCurrent(Amps.zero()))
                .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLowerTime(0))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new TalonFXConfiguration()
                .withFeedback(
                    new FeedbackConfigs().withSensorToMechanismRatio(flywheelGear / krakenGear))
                .withSlot0(
                    new Slot0Configs()
                        .withKS(3) // with sds flywheels: 8.8259 // without sds (FOC):9.4482
                        .withKV(0.002) // with sds flywheels: 0.23279 // without sds (FOC):0.11364
                        .withKA(0) // with sds flywheels: 0.71218 // without sds (FOC):0.11796
                        .withKP(12)) // with sds flywheels: 18.004 without // sds (FOC):3.1934
                .withSlot1(new Slot1Configs().withKP(99999))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withInverted(InvertedValue.CounterClockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Coast))
                .withTorqueCurrent(
                    new TorqueCurrentConfigs()
                        .withPeakForwardTorqueCurrent(Amps.of(45))
                        .withPeakReverseTorqueCurrent(Amps.zero()))
                .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLowerTime(0))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new TalonFXConfiguration()
                .withFeedback(
                    new FeedbackConfigs().withSensorToMechanismRatio(flywheelGear / krakenGear))
                .withSlot0(
                    new Slot0Configs()
                        .withKS(3) // with sds flywheels: 8.8259 // without sds (FOC):9.4482
                        .withKV(0.002) // with sds flywheels: 0.23279 // without sds (FOC):0.11364
                        .withKA(0) // with sds flywheels: 0.71218 // without sds (FOC):0.11796
                        .withKP(12)) // with sds flywheels: 18.004 without // sds (FOC):3.1934
                .withSlot1(new Slot1Configs().withKP(99999))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withInverted(InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Coast))
                .withTorqueCurrent(
                    new TorqueCurrentConfigs()
                        .withPeakForwardTorqueCurrent(Amps.of(45))
                        .withPeakReverseTorqueCurrent(Amps.zero()))
                .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLowerTime(0))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new TalonFXConfiguration()
                .withFeedback(
                    new FeedbackConfigs().withSensorToMechanismRatio(flywheelGear / krakenGear))
                .withSlot0(
                    new Slot0Configs()
                        .withKS(3) // with sds flywheels: 8.8259 // without sds (FOC):9.4482
                        .withKV(0.002) // with sds flywheels: 0.23279 // without sds (FOC):0.11364
                        .withKA(0) // with sds flywheels: 0.71218 // without sds (FOC):0.11796
                        .withKP(12)) // with sds flywheels: 18.004 without // sds (FOC):3.1934
                .withSlot1(new Slot1Configs().withKP(99999))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withInverted(InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Coast))
                .withTorqueCurrent(
                    new TorqueCurrentConfigs()
                        .withPeakForwardTorqueCurrent(Amps.of(45))
                        .withPeakReverseTorqueCurrent(Amps.zero()))
                .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLowerTime(0))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new SysIdRoutine.Config(
                Volts.of(5).per(Second), // Treated as Amps/sec
                Volts.of(25), // Treated as Amps
                Seconds.of(5),
                state -> SignalLogger.writeString("shooter-sysid-state", state.toString())),
            flywheelDiameter,
            hoodwheelDiameter,
            hoodGearRatio,
            DogLog.tunable("Shooter/SlipFactor", 1.0),
            DogLog.tunable("Shooter/VelocityOffset", 0.0),
            DogLog.tunable("Shooter/MaxRPM", 5000.0),
            DogLog.tunable("SysID/ShooterStopped", 10.0),
            DogLog.tunable("Shooter/Buffer", 100.0),
            DogLog.tunable("Shooter/Error", 50.0),
            RPM.of(5000),
            Amps.of(50),
            Amps.of(80));

    public static final ShooterConfig COMP =
        new ShooterConfig(
            new CtreDeviceID(11, canivBus),
            new CtreDeviceID(12, canivBus),
            new CtreDeviceID(13, canivBus),
            new CtreDeviceID(14, canivBus),
            new TalonFXConfiguration()
                .withFeedback(
                    new FeedbackConfigs().withSensorToMechanismRatio(flywheelGear / krakenGear))
                .withSlot0(new Slot0Configs().withKS(0.315).withKV(0.158).withKA(0.04).withKP(0.5))
                .withSlot1(new Slot1Configs().withKS(0.315).withKV(0.158).withKA(0.04).withKP(0.5))
                .withSlot2(new Slot2Configs().withKV(0.1431).withKP(0.63))
                .withMotionMagic(
                    new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(kMM_CruiseV)
                        .withMotionMagicAcceleration(kMM_Accel)
                        .withMotionMagicExpo_kV(kMM_kV)
                        .withMotionMagicExpo_kA(kMM_kA))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withInverted(InvertedValue.CounterClockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Coast))
                .withVoltage(
                    new VoltageConfigs().withPeakForwardVoltage(12).withPeakReverseVoltage(0))
                // .withTorqueCurrent(
                //     new TorqueCurrentConfigs()
                //         .withPeakForwardTorqueCurrent(Amps.of(35))
                //         .withPeakReverseTorqueCurrent(Amps.zero()))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(50)
                        .withSupplyCurrentLowerTime(0))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new TalonFXConfiguration()
                .withFeedback(
                    new FeedbackConfigs().withSensorToMechanismRatio(flywheelGear / krakenGear))
                .withSlot0(new Slot0Configs().withKV(0.138).withKP(0.7))
                .withSlot1(new Slot1Configs().withKP(99999))
                .withSlot2(new Slot2Configs().withKV(0.138).withKP(0.5))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withInverted(InvertedValue.CounterClockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Coast))
                .withVoltage(
                    new VoltageConfigs().withPeakForwardVoltage(12).withPeakReverseVoltage(0))
                .withTorqueCurrent(
                    new TorqueCurrentConfigs()
                        .withPeakForwardTorqueCurrent(Amps.of(35))
                        .withPeakReverseTorqueCurrent(Amps.zero()))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(50)
                        .withSupplyCurrentLowerTime(0))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new TalonFXConfiguration()
                .withFeedback(
                    new FeedbackConfigs().withSensorToMechanismRatio(flywheelGear / krakenGear))
                .withSlot0(new Slot0Configs().withKV(0.138).withKP(0.7))
                .withSlot1(new Slot1Configs().withKP(99999))
                .withSlot2(new Slot2Configs().withKV(0.138).withKP(0.5))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withInverted(InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Coast))
                .withVoltage(
                    new VoltageConfigs().withPeakForwardVoltage(12).withPeakReverseVoltage(0))
                // .withTorqueCurrent(
                //     new TorqueCurrentConfigs()
                //         .withPeakForwardTorqueCurrent(Amps.of(35))
                //         .withPeakReverseTorqueCurrent(Amps.zero()))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(50)
                        .withSupplyCurrentLowerTime(0))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new TalonFXConfiguration()
                .withFeedback(
                    new FeedbackConfigs().withSensorToMechanismRatio(flywheelGear / krakenGear))
                .withSlot0(new Slot0Configs().withKV(0.138).withKP(0.7))
                .withSlot1(new Slot1Configs().withKP(99999))
                .withSlot2(new Slot2Configs().withKV(0.138).withKP(0.5))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withInverted(InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Coast))
                .withVoltage(
                    new VoltageConfigs().withPeakForwardVoltage(12).withPeakReverseVoltage(-12))
                .withTorqueCurrent(
                    new TorqueCurrentConfigs()
                        .withPeakForwardTorqueCurrent(Amps.of(35))
                        .withPeakReverseTorqueCurrent(Amps.zero()))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(50)
                        .withSupplyCurrentLowerTime(0))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new SysIdRoutine.Config(
                Volts.of(1).per(Second), // Treated as Amps/sec
                Volts.of(3.5), // Treated as Amps
                Seconds.of(4),
                state -> SignalLogger.writeString("shooter-sysid-state", state.toString())),
            flywheelDiameter,
            hoodwheelDiameter,
            hoodGearRatio,
            DogLog.tunable("Shooter/SlipFactor", 1.0),
            DogLog.tunable("Shooter/VelocityOffset", 0.0),
            DogLog.tunable("Shooter/MaxRPM", 5000.0),
            DogLog.tunable("SysID/ShooterStopped", 10.0),
            DogLog.tunable("Shooter/Buffer", 100.0),
            DogLog.tunable("Shooter/Error", 50.0),
            RPM.of(5000),
            Amps.of(50),
            Amps.of(80));

    public static final ShooterConfig getConfig() {
      if (is_beta()) {
        return BETA;
      }

      return COMP;
    }
  }

  public static record IntakeConfig(
      CtreDeviceID LeftMotorID,
      CtreDeviceID RightMotorID,
      TalonFXConfiguration LeftMotorConfig,
      TalonFXConfiguration RightMotorConfig,
      DoubleSubscriber IntakePower,
      DoubleSubscriber PoopPower,
      DoubleSubscriber IdlePower,
      DoubleSubscriber jamCurrentThreshold,
      DoubleSubscriber jamVelocityThreshold) {
    public IntakeConfig {}

    private static final double RollerGearRatio = (24.0 / 12.0) * (48.0 / 54.0);

    public static final IntakeConfig BETA =
        new IntakeConfig(
            new CtreDeviceID(21, rioBus),
            new CtreDeviceID(20, rioBus),
            new TalonFXConfiguration()
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Coast)
                        .withInverted(InvertedValue.Clockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(80))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(40))
                        .withSupplyCurrentLimitEnable(true))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new TalonFXConfiguration()
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Coast)
                        .withInverted(InvertedValue.CounterClockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(80))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(40))
                        .withSupplyCurrentLimitEnable(true))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            DogLog.tunable("Intake/Intake Power", 9.0),
            DogLog.tunable("Intake/Poop Power", -4.0),
            DogLog.tunable("Intake/Idle Power", 0.0),
            DogLog.tunable("Intake/Jam Current Threshold", 70.0),
            DogLog.tunable("Intake/Jam Velocity Threshold", 5.0));

    public static final IntakeConfig COMP =
        new IntakeConfig(
            new CtreDeviceID(21, rioBus),
            new CtreDeviceID(20, rioBus),
            new TalonFXConfiguration()
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Coast)
                        .withInverted(InvertedValue.Clockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(80))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(40))
                        .withSupplyCurrentLowerLimit(Amps.of(20))
                        .withSupplyCurrentLowerTime(0)
                        .withSupplyCurrentLimitEnable(true))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new TalonFXConfiguration()
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Coast)
                        .withInverted(InvertedValue.CounterClockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(80))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(40))
                        .withSupplyCurrentLowerLimit(Amps.of(20))
                        .withSupplyCurrentLowerTime(0)
                        .withSupplyCurrentLimitEnable(true))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            DogLog.tunable("Intake/Intake Power", 9.0),
            DogLog.tunable("Intake/Poop Power", -9.0),
            DogLog.tunable("Intake/Idle Power", 0.0),
            DogLog.tunable("Intake/Jam Current Threshold", 70.0),
            DogLog.tunable("Intake/Jam Velocity Threshold", 10.0));

    public static final IntakeConfig getConfig() {
      if (is_beta()) {
        return BETA;
      }

      return COMP;
    }
  }

  public static record DyeRotorConfig(
      CtreDeviceID RotorMotorID,
      CtreDeviceID RotorRollersID,
      TalonFXConfiguration RotorMotorConfig,
      TalonFXConfiguration RotorRollersConfig,
      DoubleSubscriber RotorFeedTurbo,
      DoubleSubscriber RotorFeedPower,
      DoubleSubscriber RotorMixPower,
      DoubleSubscriber RotorIdlePower,
      DoubleSubscriber RollerFeedPower,
      DoubleSubscriber RollerMixPower,
      DoubleSubscriber RollerIdlePower,
      DoubleSubscriber RotorTolerance,
      DoubleSubscriber ForwardUnjamDeg,
      DoubleSubscriber BackwardUnjamDeg,
      DoubleSubscriber feedJamCurrentThreshold,
      DoubleSubscriber mixJamCurrentThreshold,
      DoubleSubscriber jamVelocityThreshold,
      DoubleSubscriber rollerFeedJamCurrentThreshold,
      DoubleSubscriber rollerJamVelocityThreshold,
      InterpolatingDoubleTreeMap InterpolationMap,
      DoubleSubscriber rampDownPeriod) {

    public DyeRotorConfig {}

    public double getRps(double hz) {
      return InterpolationMap.get(hz);
    }

    private static final double RotorGearRatio_OLD = (62.0 / 15.0) * (84.0 / 24.0);
    private static final double RollerGearRatio = (24.0 / 12.0) * (15.0 / 12.0);

    private static final double RotorGearRatio = (66.0 / 11.0) * (84.0 / 24.0);

    private static final double ratio = RotorGearRatio / RotorGearRatio_OLD;

    public static final DyeRotorConfig BETA =
        new DyeRotorConfig(
            new CtreDeviceID(17, canivBus),
            new CtreDeviceID(18, rioBus),
            new TalonFXConfiguration()
                .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(RotorGearRatio))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Coast)
                        .withInverted(InvertedValue.CounterClockwise_Positive))
                .withClosedLoopGeneral(new ClosedLoopGeneralConfigs().withContinuousWrap(true))
                .withSlot0(
                    new Slot0Configs() // velocity loop gains
                        .withKS(0.453)
                        .withKV(1.54)
                        .withKA(0.085)
                        .withKP(2.23))
                .withSlot1(
                    new Slot1Configs() // position loop gains
                        .withKS(0.453)
                        .withKV(1.54) // 1.54
                        .withKA(0.085) // 0.085
                        .withKP(63.51)
                        .withKD(3.46))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(80))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(60))
                        .withSupplyCurrentLimitEnable(true)
                        .withSupplyCurrentLowerTime(0))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new TalonFXConfiguration()
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Coast)
                        .withInverted(InvertedValue.Clockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(80))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(60))
                        .withSupplyCurrentLimitEnable(true))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            DogLog.tunable("Rotor/Rotor Turbo RPS", 2.0),
            DogLog.tunable("Rotor/Rotor Feed RPS", 1.25),
            DogLog.tunable("Rotor/Rotor Mix RPS", -0.75),
            DogLog.tunable("Rotor/Rotor Idle RPS", 0.0),
            DogLog.tunable("Rotor/Roller Feed Voltage", 7.0),
            DogLog.tunable("Rotor/Roller Mix Voltage", -6.0),
            DogLog.tunable("Rotor/Roller Idle Voltage", 0.0),
            DogLog.tunable("Rotor/Tolerance", 2.0),
            DogLog.tunable("Rotor/Forward Unjam Deg", 30.0),
            DogLog.tunable("Rotor/Backward Unjam Deg", 30.0),
            DogLog.tunable("Rotor/Jam/FeedCurrentThreshold", 60.0),
            DogLog.tunable("Rotor/Jam/MixCurrentThreshold", 30.0),
            DogLog.tunable("Rotor/Jam/VelocityThreshold", 0.1),
            DogLog.tunable("Rotor/Roller Jam/FeedCurrentThreshold", 70.0),
            DogLog.tunable("Rotor/Roller Jam/VelocityThreshold", 10.0),
            InterpolatingDoubleTreeMap.ofEntries(Map.entry(0.0, 0.0), Map.entry(12.0, 2.0)),
            DogLog.tunable("Rotor/Turbo Ramp Down Period", 2.0, Seconds));

    public static final DyeRotorConfig COMP =
        new DyeRotorConfig(
            new CtreDeviceID(17, canivBus),
            new CtreDeviceID(18, rioBus),
            new TalonFXConfiguration()
                .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(RotorGearRatio))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Coast)
                        .withInverted(InvertedValue.CounterClockwise_Positive))
                .withClosedLoopGeneral(new ClosedLoopGeneralConfigs().withContinuousWrap(true))
                .withSlot0(
                    new Slot0Configs() // velocity loop gains
                        .withKS(0.453)
                        .withKV(2.23) // 1.54
                        .withKA(0.12) // 0.085
                        .withKP(3.41))
                .withSlot1(
                    new Slot1Configs() // position loop gains
                        .withKS(0.453)
                        .withKV(2.23) // 1.54
                        .withKA(0.12) // 0.085
                        .withKP(63.51)
                        .withKD(3.46))
                .withMotionMagic(
                    new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(RotationsPerSecond.of(5.0))
                        .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(0.75)))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(120))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(60))
                        .withSupplyCurrentLimitEnable(true)
                        .withSupplyCurrentLowerTime(0))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new TalonFXConfiguration()
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Coast)
                        .withInverted(InvertedValue.Clockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(80))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(60))
                        .withSupplyCurrentLimitEnable(true))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            DogLog.tunable("Rotor/Rotor Turbo RPS", 2.5),
            DogLog.tunable("Rotor/Rotor Feed RPS", 1.0),
            DogLog.tunable("Rotor/Rotor Mix RPS", -1.25),
            DogLog.tunable("Rotor/Rotor Idle RPS", 0.0),
            DogLog.tunable("Rotor/Roller Feed Voltage", 10.25),
            DogLog.tunable("Rotor/Roller Mix Voltage", -6.0),
            DogLog.tunable("Rotor/Roller Idle Voltage", 0.0),
            DogLog.tunable("Rotor/Tolerance", 2.0),
            DogLog.tunable("Rotor/Forward Unjam Deg", 30.0),
            DogLog.tunable("Rotor/Backward Unjam Deg", 30.0),
            DogLog.tunable("Rotor/Jam/FeedCurrentThreshold", 80.0),
            DogLog.tunable("Rotor/Jam/MixCurrentThreshold", 60.0),
            DogLog.tunable("Rotor/Jam/VelocityThreshold", 0.2),
            DogLog.tunable("Rotor/Jam/Roller FeedCurrentThreshold", 70.0),
            DogLog.tunable("Rotor/Jam/Roller VelocityThreshold", 10.0),
            InterpolatingDoubleTreeMap.ofEntries(Map.entry(0.0, 0.0), Map.entry(12.0, 2.0)),
            DogLog.tunable("Rotor/Turbo Ramp Down Period", 3.0, Seconds));

    public static final DyeRotorConfig getConfig() {
      if (is_beta()) {
        return BETA;
      }

      return COMP;
    }
  }

  public static record IntakeDeployConfig(
      CtreDeviceID deployID,
      CtreDeviceID deployEncoderID,
      TalonFXConfiguration MotorConfig,
      CANcoderConfiguration EncoderConfig,
      Angle StowPosition,
      Angle IntakePosition,
      Angle ReDeployThreshold,
      Angle MidPosition) {

    // 25 * (44.0 / 34.0) * 3 = ~ 97.06 so 1650 / 17
    private static final double IntakeDeployGearRatio = 25.0 * (44.0 / 34.0);
    private static final double EncoderResolution = 3.0 / 1.0;

    private static final Angle _BetaForwardLimit = Rotations.of(0.0);
    private static final Angle _BetaReverseLimit = Rotations.of(-0.235);
    private static final Angle _BetaStowPosition = Rotations.of(-0.079);
    private static final Angle _BetaIntakePosition = Rotations.of(-0.19);

    private static final Angle _CompForwardLimit = Rotations.of(0);
    private static final Angle _CompReverseLimit = Rotations.of(-0.2);
    private static final Angle _CompStowPosition = Rotations.of(-0.03);
    private static final Angle _CompIntakePosition = Rotations.of(-0.199);

    public static final IntakeDeployConfig BETA =
        new IntakeDeployConfig(
            new CtreDeviceID(19, canivBus),
            new CtreDeviceID(19, canivBus),
            new TalonFXConfiguration()
                .withSlot0(new Slot0Configs().withKP(170).withKD(20).withKS(0.1).withKV(11))
                .withFeedback(
                    new FeedbackConfigs()
                        .withFeedbackRemoteSensorID(19)
                        .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
                        .withRotorToSensorRatio(IntakeDeployGearRatio)
                        .withSensorToMechanismRatio(EncoderResolution))
                .withSoftwareLimitSwitch(
                    new SoftwareLimitSwitchConfigs()
                        .withForwardSoftLimitEnable(true)
                        .withForwardSoftLimitThreshold(_BetaForwardLimit)
                        .withReverseSoftLimitEnable(true)
                        .withReverseSoftLimitThreshold(_BetaReverseLimit))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(
                            NeutralModeValue.Brake) // Switched to Brake for intake stability
                        .withInverted(InvertedValue.CounterClockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(80))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(40))
                        .withSupplyCurrentLimitEnable(true))
                .withMotionMagic(
                    new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(RotationsPerSecond.of(0.75))
                        .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(7)))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new CANcoderConfiguration()
                .withMagnetSensor(
                    new MagnetSensorConfigs()
                        .withSensorDirection(SensorDirectionValue.Clockwise_Positive)
                        .withMagnetOffset(Rotations.of(0.252685546875))
                        .withAbsoluteSensorDiscontinuityPoint(Rotations.of(0.25))),
            _BetaStowPosition,
            _BetaIntakePosition,
            _BetaIntakePosition.plus(Rotations.of(0.02)),
            _BetaStowPosition);

    public static final IntakeDeployConfig COMP =
        new IntakeDeployConfig(
            new CtreDeviceID(19, canivBus),
            new CtreDeviceID(19, canivBus),
            new TalonFXConfiguration()
                .withSlot0(new Slot0Configs().withKP(170).withKD(30).withKS(0.1).withKV(11))
                .withFeedback(
                    new FeedbackConfigs()
                        .withFeedbackRemoteSensorID(19)
                        .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
                        .withRotorToSensorRatio(IntakeDeployGearRatio)
                        .withSensorToMechanismRatio(EncoderResolution))
                .withSoftwareLimitSwitch(
                    new SoftwareLimitSwitchConfigs()
                        .withForwardSoftLimitEnable(true)
                        .withForwardSoftLimitThreshold(_CompForwardLimit)
                        .withReverseSoftLimitEnable(true)
                        .withReverseSoftLimitThreshold(_CompReverseLimit))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(
                            NeutralModeValue.Brake) // Switched to Brake for intake stability
                        .withInverted(InvertedValue.CounterClockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(80))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(40))
                        .withSupplyCurrentLimitEnable(true))
                .withMotionMagic(
                    new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(RotationsPerSecond.of(0.75))
                        .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(7)))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            new CANcoderConfiguration()
                .withMagnetSensor(
                    new MagnetSensorConfigs()
                        .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)
                        .withMagnetOffset(Rotations.of(0.304931640625))
                        .withAbsoluteSensorDiscontinuityPoint(Rotations.of(0.25))),
            _CompStowPosition,
            _CompIntakePosition,
            _CompIntakePosition.plus(Rotations.of(0.08)),
            _CompIntakePosition.plus(Rotations.of(0.06)));

    public static final IntakeDeployConfig getConfig() {
      if (is_beta()) {
        return BETA;
      }

      return COMP;
    }
  }

  public static record TurretConfig(
      CtreDeviceID TurretID,
      TalonFXConfiguration MotorConfig,
      CtreDeviceID EncoderAID,
      CtreDeviceID EncoderBID,
      CANcoderConfiguration EncoderAConfig,
      CANcoderConfiguration EncoderBConfig,
      double TurretGear,
      double EncoderAGear,
      double EncoderBGear,
      Angle ForwardLimit,
      Angle ReverseLimit,
      SprayConfig SprayConfig,
      DoubleSubscriber DivergenceThreshold) {
    public TurretConfig {}

    private static final double TurretPulleyTeeth = 196;
    private static final double MinorPulleyTeeth = 30;
    private static final double MinorGearTeeth = 44;
    private static final double PinionGearTeeth = 14;
    private static final double EncoderAGearTeeth = 28;
    private static final double EncoderBGearTeeth = 30;

    private static final double MinorGearRatio = MinorGearTeeth / PinionGearTeeth;
    private static final double TurretPulleyRatio = TurretPulleyTeeth / MinorPulleyTeeth;
    private static final double EncoderAGearRatio = EncoderAGearTeeth / MinorGearTeeth;
    private static final double EncoderBGearRatio = EncoderBGearTeeth / MinorGearTeeth;

    private static final double TurretMechanismRatio = TurretPulleyRatio * MinorGearRatio;

    private static final Angle SymmetricLimit = Degrees.of(200.0);
    private static final Angle SysIdLimit = Degrees.of(180.0);

    public static final TurretConfig BETA =
        new TurretConfig(
            new CtreDeviceID(16, canivBus),
            new TalonFXConfiguration()
                .withSlot0(
                    new Slot0Configs()
                        .withKS(0.50283) // 0.27827
                        .withKV(2.0965) // 2.2393
                        .withKA(0.2203) // 0.084282
                        .withKG(0) // 0
                        .withKP(53.084) // 69.222
                        .withKD(4)) // 4.4913
                .withFeedback(
                    new FeedbackConfigs().withSensorToMechanismRatio(TurretMechanismRatio))
                .withSoftwareLimitSwitch(
                    new SoftwareLimitSwitchConfigs()
                        .withForwardSoftLimitEnable(true)
                        .withForwardSoftLimitThreshold(SymmetricLimit)
                        .withReverseSoftLimitEnable(true)
                        .withReverseSoftLimitThreshold(SymmetricLimit.unaryMinus()))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Brake)
                        .withInverted(InvertedValue.Clockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(120))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(60))
                        .withSupplyCurrentLimitEnable(true)
                        .withSupplyCurrentLowerTime(0))
                .withMotionMagic(
                    new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(RotationsPerSecond.of(2))
                        .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(1))),
            new CtreDeviceID(22, canivBus),
            new CtreDeviceID(23, canivBus),
            new CANcoderConfiguration()
                .withMagnetSensor(
                    new MagnetSensorConfigs()
                        .withMagnetOffset(0.038818359375)
                        .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)),
            new CANcoderConfiguration()
                .withMagnetSensor(
                    new MagnetSensorConfigs()
                        .withMagnetOffset(0.485595703125)
                        .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)),
            TurretPulleyRatio,
            EncoderAGearRatio,
            EncoderBGearRatio,
            SymmetricLimit,
            SymmetricLimit.unaryMinus(),
            new SprayConfig(
                DogLog.tunable("Turret/Spray/EnableSpray", false),
                DogLog.tunable("Turret/Spray/SprayDistance", 0.0, Inches),
                DogLog.tunable("Turret/Spray/SprayFrequency", 0.0, Hertz)),
            DogLog.tunable("Turret/DivergenceThreshold", 5.0, Degrees));

    public static final TurretConfig COMP =
        new TurretConfig(
            new CtreDeviceID(16, canivBus),
            new TalonFXConfiguration()
                .withSlot0(
                    new Slot0Configs()
                        .withKS(0.22) // 0.27827
                        .withKV(2.2) // 2.2393
                        .withKA(0.2203) // 0.084282
                        .withKG(0) // 0
                        .withKP(160) // 69.222
                        .withKD(6) // 4.4913
                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign))
                .withSlot1(
                    new Slot1Configs()
                        .withKS(0.22) // 0.27827
                        .withKV(2.2) // 2.2393
                        .withKA(0.2203) // 0.084282
                        .withKG(0) // 0
                        .withKP(50) // 69.222
                        .withKD(2) // 4.4913
                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign))
                .withFeedback(
                    new FeedbackConfigs().withSensorToMechanismRatio(TurretMechanismRatio))
                .withSoftwareLimitSwitch(
                    new SoftwareLimitSwitchConfigs()
                        .withForwardSoftLimitEnable(true)
                        .withForwardSoftLimitThreshold(Degrees.of(195))
                        .withReverseSoftLimitEnable(true)
                        .withReverseSoftLimitThreshold(Degrees.of(-185)))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Brake)
                        .withInverted(InvertedValue.Clockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(120))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(60))
                        .withSupplyCurrentLimitEnable(true)
                        .withSupplyCurrentLowerTime(0))
                .withMotionMagic(
                    new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(RotationsPerSecond.of(2))
                        .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(3))),
            new CtreDeviceID(22, canivBus),
            new CtreDeviceID(23, canivBus),
            new CANcoderConfiguration()
                .withMagnetSensor(
                    new MagnetSensorConfigs()
                        .withMagnetOffset(0.322998046875)
                        .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)),
            new CANcoderConfiguration()
                .withMagnetSensor(
                    new MagnetSensorConfigs()
                        .withMagnetOffset(-0.452880859375)
                        .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)),
            TurretPulleyRatio,
            EncoderAGearRatio,
            EncoderBGearRatio,
            Degrees.of(205),
            Degrees.of(-200),
            new SprayConfig(
                DogLog.tunable("Turret/Spray/EnableSpray", false),
                DogLog.tunable("Turret/Spray/SprayDistance", 0.0, Inches),
                DogLog.tunable("Turret/Spray/SprayFrequency", 0.0, Hertz)),
            DogLog.tunable("Turret/DivergenceThreshold", 5.0, Degrees));

    public static final TurretConfig getConfig() {
      if (is_beta()) {
        return BETA;
      }

      return COMP;
    }
  }

  public static record HoodConfig(
      CtreDeviceID HoodID,
      TalonFXConfiguration MotorConfig,
      Angle ForwardLimit,
      Angle ReverseLimit) {

    private static final double HoodMechanismRatio = (42.0 / 8.0) * (24.0 / 14.0) * (350.0 / 14.0);

    private static final Angle _ForwardLimit = Degrees.of(80);
    private static final Angle _ReverseLimit = Degrees.of(50);

    public static final HoodConfig BETA =
        new HoodConfig(
            new CtreDeviceID(15, canivBus),
            new TalonFXConfiguration()
                .withSlot0(
                    new Slot0Configs()
                        .withKS(0.22236)
                        .withKV(21.596)
                        .withKA(0.20249)
                        .withKG(0)
                        .withKP(64.475) // 377.83
                        .withKD(29.125)) // 272.69
                .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(HoodMechanismRatio))
                .withSoftwareLimitSwitch(
                    new SoftwareLimitSwitchConfigs()
                        .withForwardSoftLimitEnable(true)
                        .withForwardSoftLimitThreshold(_ForwardLimit)
                        .withReverseSoftLimitEnable(true)
                        .withReverseSoftLimitThreshold(_ReverseLimit))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Brake)
                        .withInverted(InvertedValue.CounterClockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(40))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(40))
                        .withSupplyCurrentLimitEnable(true))
                .withMotionMagic(
                    new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(RotationsPerSecond.of(0.5))
                        .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(4)))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            _ForwardLimit,
            _ReverseLimit);

    public static final HoodConfig COMP =
        new HoodConfig(
            new CtreDeviceID(15, canivBus),
            new TalonFXConfiguration()
                .withSlot0(
                    new Slot0Configs()
                        .withKS(0.29275)
                        .withKV(19.215)
                        .withKA(0.2297)
                        .withKG(0)
                        .withKP(59.951) // 377.83
                        .withKD(23.8)) // 272.69
                .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(HoodMechanismRatio))
                .withSoftwareLimitSwitch(
                    new SoftwareLimitSwitchConfigs()
                        .withForwardSoftLimitEnable(true)
                        .withForwardSoftLimitThreshold(_ForwardLimit)
                        .withReverseSoftLimitEnable(true)
                        .withReverseSoftLimitThreshold(_ReverseLimit))
                .withMotorOutput(
                    new MotorOutputConfigs()
                        .withNeutralMode(NeutralModeValue.Brake)
                        .withInverted(InvertedValue.CounterClockwise_Positive))
                .withCurrentLimits(
                    new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(40))
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(Amps.of(40))
                        .withSupplyCurrentLimitEnable(true))
                .withMotionMagic(
                    new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(RotationsPerSecond.of(0.5))
                        .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(4)))
                .withHardwareLimitSwitch(
                    new HardwareLimitSwitchConfigs()
                        .withForwardLimitEnable(false)
                        .withReverseLimitEnable(false)),
            _ForwardLimit,
            _ReverseLimit);

    public static final HoodConfig getConfig() {
      if (is_beta()) {
        return BETA;
      }

      return COMP;
    }
  }

  /**
   * Represents a CTRE (Cross The Road Electronics) device identifier. This record contains both the
   * CAN device ID and the CAN bus instance, and provides factory methods to quickly instantiate any
   * supported CTRE device using these identifiers.
   *
   * <p>Supported device constructors include:
   *
   * <ul>
   *   <li>{@link CANcoder} - for CANcoder absolute encoders
   *   <li>{@link CANdi} - for CANdi input/output modules
   *   <li>{@link CANdle} - for CANdle RGB light controllers
   *   <li>{@link CANrange} - for distance sensor CANrange
   *   <li>{@link Pigeon2} - for Pigeon2 IMU sensor
   *   <li>{@link TalonFXS} - for standalone Talon FX motor controllers
   *   <li>{@link TalonFX} - for Talon FX motor controllers
   * </ul>
   *
   * <p>This utility simplifies the creation and management of CTRE device instances, ensuring
   * consistent device ID and bus assignment throughout the project.
   */
  public static record CtreDeviceID(int ID, CANBus bus) {
    /**
     * Constructs a CANcoder device with this ID and CANBus.
     *
     * @return new CANcoder instance
     */
    public CANcoder CANcoder() {
      return new CANcoder(ID, bus);
    }

    /**
     * Constructs a CANdi (digital IO module) device with this ID and CANBus.
     *
     * @return new CANdi instance
     */
    public CANdi CANdi() {
      return new CANdi(ID, bus);
    }

    /**
     * Constructs a CANdle (LED controller) device with this ID and CANBus.
     *
     * @return new CANdle instance
     */
    public CANdle CANdle() {
      return new CANdle(ID, bus);
    }

    /**
     * Constructs a CANrange (distance sensor) device with this ID and CANBus.
     *
     * @return new CANrange instance
     */
    public CANrange CANrange() {
      return new CANrange(ID, bus);
    }

    /**
     * Constructs a Pigeon2 (IMU sensor) device with this ID and CANBus.
     *
     * @return new Pigeon2 instance
     */
    public Pigeon2 Pigeon2() {
      return new Pigeon2(ID, bus);
    }

    /**
     * Constructs a TalonFXS (secondary Talon FX) motor controller device with this ID and CANBus.
     *
     * @return new TalonFXS instance
     */
    public TalonFXS TalonFXS() {
      return new TalonFXS(ID, bus);
    }

    /**
     * Constructs a TalonFX (primary Talon FX) motor controller device with this ID and CANBus.
     *
     * @return new TalonFX instance
     */
    public TalonFX TalonFX() {
      return new TalonFX(ID, bus);
    }
  }

  public static record LEDConfig(CtreDeviceID CANdleID, CANdleConfiguration CANdleConfig) {
    public static final LEDConfig COMP =
        new LEDConfig(new CtreDeviceID(20, canivBus), new CANdleConfiguration());
  }

  public static record LinearSimConfig(
      boolean SimulateGravity,
      Distance InitialPosition,
      Distance PositionStdDev,
      LinearVelocity VelocityStdDev) {}

  public static record LinearMechanismConfig(
      Double GearboxRatio, Double DrumRatio, Distance MinPosition, Distance MaxPosition) {}

  public static record AngularSimConfig(
      boolean SimulateGravity,
      Angle InitialPosition,
      Angle PositionStdDev,
      AngularVelocity VelocityStdDev) {}

  public static record AngularMechanismConfig(
      Double GearboxRatio, Distance ArmLength, Angle MinPosition, Angle MaxPosition) {}
}
