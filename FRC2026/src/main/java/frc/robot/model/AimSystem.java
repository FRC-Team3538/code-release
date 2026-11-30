package frc.robot.model;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.generated.ShooterInterpolator;
import frc.robot.generated.ShooterInterpolator.ShotConfiguration;
import frc.robot.lib.RJLog;
import frc.robot.subsystems.Drive;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Turret;

/**
 * The AimSystem class handles the ballistic calculations and firing solutions for the robot's
 * shooter system. It computes optimal hood angles, turret angles, and launch velocities needed to
 * score game pieces at 3D target positions while accounting for robot motion and flight time.
 *
 * <p>This system uses physics-based projectile motion equations to calculate the minimum launch
 * speed and optimal launch angle for any given target position (horizontal distance and height). It
 * then iteratively refines the firing solution by accounting for the target's relative motion
 * during the projectile's time of flight. The system automatically adjusts parameters when the
 * optimal angle falls outside the hood's mechanical constraints.
 */
public class AimSystem {
  private final Drive drivetrain;
  private final Shooter shooter;
  private final Hood hood;
  private final Turret turret;

  private final boolean debug = false && RobotBase.isSimulation();

  /**
   * Constructs a new AimSystem with the required subsystems.
   *
   * @param drivetrain The robot's drive subsystem for accessing robot velocity.
   * @param shooter The shooter subsystem for controlling launch velocity.
   * @param hood The hood subsystem for controlling launch angle.
   * @param turret The turret subsystem for controlling shot direction.
   */
  public AimSystem(Drive drivetrain, Shooter shooter, Hood hood, Turret turret) {
    this.drivetrain = drivetrain;
    this.shooter = shooter;
    this.hood = hood;
    this.turret = turret;
  }

  /**
   * Calculates the displacement caused by moving at a constant velocity for a given time.
   *
   * @param velocity The chassis speeds (vx, vy, vz in m/s).
   * @param dt The time duration of the motion.
   * @return A Translation3d representing the displacement in meters (z=0 for horizontal motion).
   */
  private static Translation3d constantVelocity(Translation3d velocity, Time dt) {
    var dt_seconds = dt.in(Seconds);
    return new Translation3d(
        velocity.getX() * dt_seconds, velocity.getY() * dt_seconds, velocity.getZ() * dt_seconds);
  }

  /**
   * Calculates the displacement caused by moving at a constant velocity for a given time.
   *
   * @param velocity The chassis speeds (vx, vy in m/s).
   * @param dt The time duration of the motion.
   * @return A Translation3d representing the displacement in meters (z=0 for horizontal motion).
   */
  private static Translation3d constantVelocity(ChassisSpeeds velocity, Time dt) {
    var dt_seconds = dt.in(Seconds);
    return new Translation3d(
        velocity.vxMetersPerSecond * dt_seconds, velocity.vyMetersPerSecond * dt_seconds, 0);
  }

  // to find drivetrain speed limits:
  // first impl: limit x and y individually
  // check shape

  /**
   * Record containing the chosen firing state and the number of iterations taken during aiming.
   *
   * @param superstructureState The final computed firing state.
   * @param iterations The number of iterations performed to reach convergence or stop.
   */
  public record AimResult(
      Translation3d target,
      Translation3d real_target,
      ShotConfiguration shot_config,
      Rotation2d turret_angle,
      int iterations,
      boolean valid,
      ShooterInterpolator interpolator) {

    public Frequency feed_rate(ChassisSpeeds driveSpeed) {
      var projectileSpeedXy =
          shot_config.launch_velocity().in(MetersPerSecond)
              * Math.cos(shot_config.pitch().in(Radians));
      var projectileSpeedX = projectileSpeedXy * turret_angle.getCos();
      var projectileSpeedY = projectileSpeedXy * turret_angle.getSin();
      var projectileSpeed =
          new Translation2d(
              projectileSpeedX + driveSpeed.vxMetersPerSecond,
              projectileSpeedY + driveSpeed.vyMetersPerSecond);

      RJLog.log("AimSystem/FeedRate/projectileSpeed/x", projectileSpeedX);
      RJLog.log("AimSystem/FeedRate/projectileSpeed/y", projectileSpeedY);
      RJLog.log(
          "AimSystem/FeedRate/shot_vector/norm", Math.hypot(projectileSpeedX, projectileSpeedY));
      RJLog.log("AimSystem/FeedRate/robot_vector/x", driveSpeed.vxMetersPerSecond);
      RJLog.log("AimSystem/FeedRate/robot_vector/y", driveSpeed.vyMetersPerSecond);
      RJLog.log(
          "AimSystem/FeedRate/robot_vector/norm",
          Math.hypot(driveSpeed.vxMetersPerSecond, driveSpeed.vyMetersPerSecond));
      RJLog.log(
          "AimSystem/FeedRate/total_vector/x", projectileSpeedX + driveSpeed.vxMetersPerSecond);
      RJLog.log(
          "AimSystem/FeedRate/total_vector/y", projectileSpeedY + driveSpeed.vyMetersPerSecond);
      RJLog.log(
          "AimSystem/FeedRate/total_vector/norm",
          Math.hypot(
              projectileSpeedX + driveSpeed.vxMetersPerSecond,
              projectileSpeedY + driveSpeed.vyMetersPerSecond));
      RJLog.log(
          "AimSystem/FeedRate/feed_rate",
          interpolator.getFeedRate(MetersPerSecond.of(projectileSpeed.getNorm())));

      return interpolator.getFeedRate(MetersPerSecond.of(projectileSpeed.getNorm()));
    }
  }

  public static record SprayParameters(
      Boolean enable_spray, Distance spray_distance, Frequency spray_frequency) {
    public Translation3d apply(Translation3d robot, Translation3d target) {
      var robot_to_target = target.minus(robot);
      var direction = robot_to_target.toTranslation2d().getAngle();
      var perpendicular = direction.plus(Rotation2d.kCW_90deg);

      var timestamp = Timer.getFPGATimestamp();
      var spray_magnitude =
          Math.sin(timestamp * spray_frequency.in(Hertz) * 2 * Math.PI) * spray_distance.in(Meters);
      var spray_translation = new Translation2d(spray_magnitude, perpendicular);

      if (enable_spray) {
        return target.plus(new Translation3d(spray_translation));
      } else {
        return target;
      }
    }
  }

  public static record AimParameters(
      Time min_tof_dt,
      int max_iterations,
      Distance target_bias,
      Time lag_constant,
      int mode,
      SprayParameters spray_parameters) {
    // Mode 0: Newton's method
    // Mode 1: Iterative Refinement
    // Mode 2: adjust for idealized shot (cannot handle pitch limits)
    public Translation3d applyBias(Translation3d target) {
      var target_adjustment =
          new Translation2d(target_bias.in(Meters), target.toTranslation2d().getAngle());

      return target.plus(new Translation3d(target_adjustment));
    }

    public Translation3d lookahead(Translation3d target, ChassisSpeeds target_velocity) {
      return target.plus(constantVelocity(target_velocity, lag_constant));
    }

    public Translation3d lookahead(Translation3d target, Translation3d target_velocity) {
      var motion = target_velocity.times(lag_constant.in(Seconds));
      return target.plus(motion);
    }

    public Pose3d lookahead(Pose3d target, Translation3d target_velocity) {
      var motion = target_velocity.times(lag_constant.in(Seconds));
      return new Pose3d(target.getTranslation().plus(motion), target.getRotation());
    }

    public boolean converged(Time dt, int iter) {
      if (iter >= max_iterations) {
        return true;
      }

      return dt.abs(Seconds) < min_tof_dt.in(Seconds);
    }
  }

  /**
   * Iteratively refines a firing solution for a moving target.
   *
   * <p>This method accounts for the target's motion during projectile flight by:
   *
   * <ol>
   *   <li>Predicting where the target will be based on current time-of-flight estimate
   *   <li>Computing optimal firing parameters for that predicted position
   *   <li>Using the new time-of-flight to update the prediction
   *   <li>Repeating until convergence or max iterations
   * </ol>
   *
   * <p>Convergence is achieved when the change in time-of-flight between iterations falls below the
   * threshold, indicating the predicted target position has stabilized.
   *
   * @param target The current 3D position of the target relative to the robot.
   * @param targetVelocity The velocity of the target (typically negative robot velocity for
   *     stationary field targets).
   * @param time_to_goal Initial estimate of projectile time of flight.
   * @param min_tof_dt Minimum time-of-flight change (seconds) required for convergence.
   * @param max_iterations Maximum number of refinement iterations to prevent infinite loops.
   * @return AimResult containing the final firing solution and number of iterations performed.
   */
  public AimResult _aimAt(
      ShooterInterpolator interpolator,
      Translation3d robotPose,
      Translation3d robotVelocity,
      Translation3d target,
      AimParameters aim_parameters) {
    // Start with a reasonable guess
    var time_to_goal = Seconds.of(0.75);
    robotPose = aim_parameters.lookahead(robotPose, robotVelocity);
    target = target.minus(robotPose);
    target = aim_parameters.applyBias(target);
    target = target.plus(robotPose);

    int iter = 0;
    while (true) {
      iter++;
      var iter_robot_pose = robotPose.plus(constantVelocity(robotVelocity, time_to_goal));
      var iter_target = target.minus(iter_robot_pose);
      var shot_config =
          interpolator.getShooterParameters(Meters.of(iter_target.toTranslation2d().getNorm()));

      if (debug) {
        System.out.println("Iter: %s".formatted(iter));
        System.out.println("TimeToGoal: %s".formatted(time_to_goal));
        System.out.println("IterTarget: %s".formatted(iter_target));
        System.out.println("FiringState: %s".formatted(shot_config));
      }

      var dt = shot_config.time_of_flight().minus(time_to_goal);
      if (aim_parameters.converged(dt, iter)) {
        RJLog.log("AimSystem/Solver/dt", dt);
        RJLog.log("AimSystem/Solver/iter", iter);
        if (debug) {
          System.out.println("Converged? %s".formatted(dt.abs(Seconds)));
          System.out.println("min_dt: %s".formatted(aim_parameters.min_tof_dt()));
          System.out.println("Iter: %s".formatted(iter));
          System.out.println("MaxIterations: %s".formatted(aim_parameters.max_iterations()));
        }

        return new AimResult(
            iter_target,
            target.minus(robotPose),
            shot_config,
            iter_target.toTranslation2d().getAngle(),
            iter,
            dt.abs(Seconds) < aim_parameters.min_tof_dt().in(Seconds),
            interpolator);
      }

      if (aim_parameters.mode() == 0) {
        // Todo this misbehaves but might eventually converge quicker
        // TLDR newton's method
        // Probably unnecessary
        var time_to_goal_seconds = time_to_goal.in(Seconds);
        var distance_to_goal = iter_target.toTranslation2d().getNorm();
        var floor_speed = shot_config.floor_speed().in(MetersPerSecond);
        var floor_speed_x = floor_speed * iter_target.toTranslation2d().getAngle().getCos();
        var floor_speed_y = floor_speed * iter_target.toTranslation2d().getAngle().getSin();
        var vx = robotVelocity.getX();
        var vy = robotVelocity.getY();
        var dx = iter_target.getX();
        var dy = iter_target.getY();

        floor_speed = Math.hypot(floor_speed_x + vx, floor_speed_y + vy);

        var top = time_to_goal_seconds - shot_config.time_of_flight().in(Seconds);
        var bottom = 1 + (dx * vx + dy * vy) / (floor_speed * distance_to_goal);

        time_to_goal = Seconds.of(time_to_goal_seconds - top / bottom);
      } else {
        time_to_goal = shot_config.time_of_flight();
      }
    }
  }

  public AimResult _aimAt2(
      ShooterInterpolator interpolator,
      Translation3d robotPose,
      Translation3d robotVelocity,
      Translation3d target,
      AimParameters aim_parameters) {
    robotPose = aim_parameters.lookahead(robotPose, robotVelocity);
    // A. Relative Position
    Translation3d rangeVec = target.minus(robotPose);
    double dist = rangeVec.toTranslation2d().getNorm();

    // B. Get Ideal Static Launch Params (Ground Relative)
    ShotConfiguration shotConfig = interpolator.getShooterParameters(Meters.of(dist));
    double idealSpeed = shotConfig.launch_velocity().in(MetersPerSecond);
    double idealPitchRad = shotConfig.pitch().in(Radians);

    // C. Construct Ideal Velocity Vector
    // Normalized horizontal direction to goal
    Translation3d horizontalDir =
        new Translation3d(rangeVec.getX(), rangeVec.getY(), 0)
            .div(rangeVec.toTranslation2d().getNorm());

    // Combine Horizontal and Vertical components
    Translation3d idealVelocity =
        horizontalDir
            .times(idealSpeed * Math.cos(idealPitchRad))
            .plus(new Translation3d(0, 0, idealSpeed * Math.sin(idealPitchRad)));

    // D. Subtract Robot Velocity (V_muzzle = V_ideal - V_robot)
    Translation3d neededMuzzleVelocity = idealVelocity.minus(robotVelocity);

    // E. Extract Parameters from Resulting Vector
    double newSpeed = neededMuzzleVelocity.getNorm();

    // Vertical Angle (Pitch)
    double newPitch =
        Math.atan2(
            neededMuzzleVelocity.getZ(),
            Math.hypot(neededMuzzleVelocity.getX(), neededMuzzleVelocity.getY()));

    // Horizontal Angle (Yaw)
    double newYaw = Math.atan2(neededMuzzleVelocity.getY(), neededMuzzleVelocity.getX());

    if (Units.radiansToDegrees(newPitch) < hood.MinAngle().in(Degrees)) {
      newPitch = hood.MinAngle().in(Radians);
    }

    var newShotConfig =
        new ShotConfiguration(
            MetersPerSecond.of(newSpeed), Radians.of(newPitch), shotConfig.time_of_flight());

    var floor_v = Math.cos(newPitch) * newSpeed;
    var floor_distance = floor_v * shotConfig.time_of_flight().in(Seconds);

    var target_imaginary =
        new Translation3d(
            floor_distance * Math.cos(newYaw),
            floor_distance * Math.sin(newYaw),
            target.getZ() - robotPose.getZ());

    return new AimResult(
        target_imaginary,
        target,
        newShotConfig,
        Rotation2d.fromRadians(newYaw),
        0,
        newShotConfig.withinLimits(shooter, hood),
        interpolator);
  }

  double hubRadius = Units.inchesToMeters(24);
  Translation3d feedGoalRight = new Translation3d(3.5, 2.0, Units.inchesToMeters(0));
  Translation3d feedGoalLeft = new Translation3d(3.5, 6.0, Units.inchesToMeters(0));

  public AimResult aimAt(
      ShooterInterpolator interpolator,
      Translation3d target,
      Translation3d robotPosition,
      ChassisSpeeds robotVelocity,
      AimParameters aim_parameters,
      boolean DoNotCompensate) {
    var robotSpeeds =
        new Translation3d(robotVelocity.vxMetersPerSecond, robotVelocity.vyMetersPerSecond, 0);

    target = aim_parameters.spray_parameters().apply(robotPosition, target);

    if (DoNotCompensate) {
      robotSpeeds = new Translation3d(0, 0, 0);
    }

    if (aim_parameters.mode() < 2) {
      return _aimAt(interpolator, robotPosition, robotSpeeds, target, aim_parameters);
    } else {
      return _aimAt2(interpolator, robotPosition, robotSpeeds, target, aim_parameters);
    }
  }

  // max chassis velocity depends on horizontal velocity and minimum acceptable feed rate
  // max chassis velocity limits the velocity component toward / away from the actual target (not
  // the ghost target (I'm pretty sure))
  // max chassis acceleration depends on actual feed rate
  // max chassis acceleration limits the acceleration component toward / away from the actual target
  // (not the ghost target (I'm pretty sure))
  // stretch goal - limit angular velocity and angular accel
  // if you assume your feed rate is higher than it actually is, acceleration will be over-limited,
  // but this might as well be good enough
  // it's more than anyone else has done at least

  // given:
  // goal
  // current lauch speed
  // current hood angle
  // current turret angle
  // robot pose
  // robot velocity
  // min_hood_angle
  // max_hood_angle

  // initial:
  // distance = distance(robot pose, goal)
  // time_to_goal = 0
  // iter_hood_angle = current hood angle
  // iter_turret_angle = current turret angle
  // iter_launch_speed = current launch speed

  // iter to find goal, floor speed and tof
  // given:
  // goal - robot transform
  // current robot velocity
  // last_tof = 0

  // iter:
  //    tof = lookup(robot-goal distance)
  //    tof_dt
  //    goal-robot + (tof - last_tof) * current robot velocity
  //    if tof_

  // iter:
  //
  // iter_hood_angle = lookup(distance, iter_launch_speed)
  // iter_floor_speed = iter_launch_speed * cos(iter_hood_angle)
  // iter_floor_velocity = vector(current turret angle) * iter_floor_speed + robot velocity
  // iter_floor_speed = magnitude(iter_floor_velocity)
  //
  // iter_goal = goal + iter_floor_velocity * time to goal
  // distance = distance(robot_pose, iter_goal)
  // time_to_goal = distance /
  //
  // iter_hood_angle = lookup(distance, iter_launch_speed)
  // iter_hood_angle = clamp(iter_hood_angle, min_hood_angle, max_hood_angle)
  // iter_launch_speed = lookup(distance, iter_hood_angle)
  // iter_floor_speed =
  //
  //

  // lookup(distance, velocity) to get hood angle
  // clamp hood angle to [min, max]
  // use lookup(distance, hood angle) to get velocity
  // ^^ only changes things when hood angle falls outside [min, max]
  // use
}
