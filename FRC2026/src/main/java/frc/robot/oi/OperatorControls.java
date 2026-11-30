package frc.robot.oi;

import static edu.wpi.first.units.Units.Degrees;

import dev.doglog.DogLog;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.units.measure.Angle;
import frc.robot.constants.Constants.ControlsConfig;

public class OperatorControls {
  private final GuliKitController operator;
  private final ControlsConfig config;

  private final DoubleSubscriber leftDeadband =
      DogLog.tunable("Controller/Operator/Left_Deadband", 0.0);
  private final DoubleSubscriber leftLimit = DogLog.tunable("Controller/Operator/Left_Limit", 1.0);
  private final DoubleSubscriber rightDeadband =
      DogLog.tunable("Controller/Operator/Right_Deadband", 0.1);
  private final DoubleSubscriber rightLimit =
      DogLog.tunable("Controller/Operator/Right_Limit", 1.0);
  private final DoubleSubscriber rightExponent =
      DogLog.tunable("Controller/Operator/Right_Exponent", 1.0);

  private final DoubleSubscriber turretOffsetRange =
      DogLog.tunable("Controller/Operator/TurretOffsetRange", 5.0);

  public OperatorControls(GuliKitController operator, ControlsConfig config) {
    this.operator = operator;
    this.config = config;
  }

  public double manualElevator() {
    var deadband = leftDeadband.get();
    var limit = leftLimit.get();

    var manual = -operator.getLeftY();

    return Utils.scaleAxis(manual, deadband, 1, limit);
  }

  public double manualTurret() {
    var deadband = rightDeadband.get();
    var limit = rightLimit.get();
    var power = rightExponent.get();

    var manual = -operator.getRightY();

    return Utils.scaleAxis(manual, deadband, power, limit);
  }

  public double climbertrigger() {
    return (operator.getLeftTriggerAxis() - operator.getRightTriggerAxis()) / 2;
  }

  /**
   * Returns a turret offset Angle based on the operator right-stick X axis. Maps joystick X in
   * [-1,1] to an angular offset in [-15 deg, 15 deg]. This offset is in robot-centric coordinates
   * (0 = forward).
   */
  public Angle turretOffset() {
    var deadband = rightDeadband.get();
    var power = rightExponent.get();

    var raw = operator.getRightX();

    var scaled = Utils.scaleAxis(raw, deadband, power, 1.0);

    // Map to +/- 15 degrees
    return Degrees.of(scaled * turretOffsetRange.get());
  }
}
