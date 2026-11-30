package frc.robot.oi;

import static java.lang.Math.cos;
import static java.lang.Math.sin;

import dev.doglog.DogLog;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.units.Units;
import frc.robot.constants.Constants.ControlsConfig;
import frc.robot.lib.RJLog;

public class DriverControls {
  private final GuliKitController driver;
  public final ControlsConfig config;

  private final DoubleSubscriber leftdeadband =
      DogLog.tunable("Controller/Driver/Left_Deadband", 0.05);
  private final DoubleSubscriber leftLimit = DogLog.tunable("Controller/Driver/Left_Limit", 1.0);
  private final DoubleSubscriber leftExponent =
      DogLog.tunable("Controller/Driver/Left_Exponent", 1.0);
  private final DoubleSubscriber rightDeadband =
      DogLog.tunable("Controller/Driver/Right_Deadband", 0.05);
  private final DoubleSubscriber rightLimit = DogLog.tunable("Controller/Driver/Right_Limit", 1.0);
  private final DoubleSubscriber rightExponent =
      DogLog.tunable("Controller/Driver/Right_Exponent", 1.75);

  public DriverControls(GuliKitController driver, ControlsConfig config) {
    this.driver = driver;
    this.config = config;
  }

  public ChassisSpeeds fieldCentric(boolean fullSpeed, boolean inNZ) {
    var translation = fieldCentricInternal();
    var rotation = rotateInternal();

    var maxSpeed =
        fullSpeed
            ? config.MaxSpeed().get()
            : inNZ ? config.NZCappedMaxSpeed().get() : config.CappedMaxSpeed().get();
    var maxRotationalRate =
        edu.wpi.first.math.util.Units.rotationsToRadians(
            fullSpeed
                ? config.MaxRotationalRate().get()
                : inNZ
                    ? config.NZCappedRotationalRate().get()
                    : config.CappedRotationalRate().get());

    RJLog.log("Driver/MaxSpeed", maxSpeed);

    return new ChassisSpeeds(
        translation.get(0) * maxSpeed, translation.get(1) * maxSpeed, rotation * maxRotationalRate);
  }

  public boolean shouldUseDPad() {
    return driver.getPOV() != -1;
  }

  public ChassisSpeeds dpadControls(boolean fullSpeed) {
    var translation = dpadInternal();
    var rotation = rotateInternal();

    var maxSpeed = fullSpeed ? config.DPadMaxSpeed().get() : config.DPadCappedMaxSpeed().get();
    var maxRotationalRate =
        edu.wpi.first.math.util.Units.rotationsToRadians(
            fullSpeed ? config.MaxRotationalRate().get() : config.CappedRotationalRate().get());

    return new ChassisSpeeds(
        translation.get(0) * maxSpeed, translation.get(1) * maxSpeed, rotation * maxRotationalRate);
  }

  public double rotateInternal() {
    var deadband = rightDeadband.get();
    var limit = rightLimit.get();
    var power = rightExponent.get();

    var rotate = -driver.getRightX();

    return Utils.scaleAxis(rotate, deadband, power, limit);
  }

  private Vector<N2> dpadInternal() {
    var pov = driver.getPOV();

    if (pov == -1) {
      return VecBuilder.fill(0, 0);
    } else {
      var angle = Units.Degrees.of(pov).in(Units.Radians);
      return VecBuilder.fill(cos(angle), sin(-angle));
    }
  }

  private Vector<N2> fieldCentricInternal() {
    var deadband = leftdeadband.get();
    var limit = leftLimit.get();
    var power = leftExponent.get();
    var translate = VecBuilder.fill(-driver.getLeftY(), -driver.getLeftX());

    var magnitude = translate.norm();

    if (magnitude == 0) {
      return translate;
    }

    magnitude = Utils.scaleAxis(magnitude, deadband, power, limit);

    return translate.unit().times(magnitude);
  }
}
