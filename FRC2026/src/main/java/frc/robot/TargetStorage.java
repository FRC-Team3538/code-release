package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;

import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import frc.robot.constants.FieldConstants;
import frc.robot.lib.AllianceFlipUtil;
import frc.robot.lib.RJLog;
import frc.robot.model.AimSystem.AimResult;
import java.util.List;

public class TargetStorage {
  private AimResult hubTarget;
  private AimResult leftFeedTarget;
  private AimResult rightFeedTarget;
  private AimResult lastHubTarget;

  private final DoubleSubscriber feedTargetDistanceFromWall;
  private final DoubleSubscriber feedTargetLateralLimit;
  private FeedTarget autonFeedTarget = FeedTarget.DEFAULT;

  private final BooleanSubscriber useDeepTargets =
      DogLog.tunable("TargetStorage/UseDeepTargets", true);
  private final DoubleSubscriber deepTargetDistanceFromCorner =
      DogLog.tunable("TargetStorage/DeepTargetDistanceFromCorner", 2.5, Meters);
  private final DoubleSubscriber deepTargetDistanceFromWall =
      DogLog.tunable("TargetStorage/DeepTargetDistanceFromWall", 1.0, Meters);

  public void setAutonFeedTarget(FeedTarget feedTarget) {
    autonFeedTarget = feedTarget;
  }

  public FeedTarget getAutonFeedTarget() {
    return autonFeedTarget;
  }

  public boolean useDeepTargets() {
    return useDeepTargets.get();
  }

  public TargetStorage() {
    feedTargetDistanceFromWall =
        DogLog.tunable("TargetStorage/FeedTargetDistanceFromWall", 3.0, Meters);
    feedTargetLateralLimit = DogLog.tunable("TargetStorage/FeedTargetLateralLimit", 1.7, Meters);
  }

  public Translation3d getHubTarget() {
    return AllianceFlipUtil.mirror(FieldConstants.Hub.topCenterPoint);
  }

  public Translation3d getFeedTarget(Pose2d drivePose) {
    var blueTarget = new Translation3d(feedTargetDistanceFromWall.get(), drivePose.getY(), 0.0);
    return AllianceFlipUtil.mirror(blueTarget);
  }

  public Translation3d getLeftFeedTarget(Pose2d drivePose) {
    var bluePose = AllianceFlipUtil.rotate(drivePose);
    var blueTarget =
        new Translation3d(
            feedTargetDistanceFromWall.get(), getLeftFeedTargetLateral(bluePose.getY()), 0.0);
    return AllianceFlipUtil.rotate(blueTarget);
  }

  public Translation3d getRightFeedTarget(Pose2d drivePose) {
    var bluePose = AllianceFlipUtil.rotate(drivePose);

    var blueTarget =
        new Translation3d(
            feedTargetDistanceFromWall.get(), getRightFeedTargetLateral(bluePose.getY()), 0.0);
    return AllianceFlipUtil.rotate(blueTarget);
  }

  public Translation3d getDeepLeftFeedTarget(Pose2d drivePose) {
    var bluePose = AllianceFlipUtil.rotate(drivePose).getTranslation();
    var distanceFromWall = deepTargetDistanceFromWall.get();
    var blueTarget = new Translation2d(0, FieldConstants.fieldWidth - distanceFromWall);

    var adjustment = bluePose.minus(blueTarget);
    var distance = deepTargetDistanceFromCorner.get();

    var floorTarget = blueTarget.plus(adjustment.times(distance / adjustment.getNorm()));
    var realTarget = AllianceFlipUtil.rotate(new Translation3d(floorTarget));

    RJLog.log("DeepLeftFeedTarget/drivePose", drivePose);
    RJLog.log("DeepLeftFeedTarget/bluePose", bluePose);
    RJLog.log("DeepLeftFeedTarget/distanceFromWall", distanceFromWall);
    RJLog.log("DeepLeftFeedTarget/blueTarget", blueTarget);
    RJLog.log("DeepLeftFeedTarget/adjustment", adjustment);
    RJLog.log("DeepLeftFeedTarget/distance", distance);
    RJLog.log("DeepLeftFeedTarget/floorTarget", floorTarget);
    RJLog.log("DeepLeftFeedTarget/realTarget", realTarget);

    return realTarget;
  }

  public Translation3d getDeepRightFeedTarget(Pose2d drivePose) {
    var bluePose = AllianceFlipUtil.rotate(drivePose).getTranslation();
    var distanceFromWall = deepTargetDistanceFromWall.get();
    var blueTarget = new Translation2d(0, distanceFromWall);

    var adjustment = bluePose.minus(blueTarget);
    var distance = deepTargetDistanceFromCorner.get();

    var floorTarget = blueTarget.plus(adjustment.times(distance / adjustment.getNorm()));
    var realTarget = AllianceFlipUtil.rotate(new Translation3d(floorTarget));

    RJLog.log("DeepRightFeedTarget/drivePose", drivePose);
    RJLog.log("DeepRightFeedTarget/bluePose", bluePose);
    RJLog.log("DeepRightFeedTarget/distanceFromWall", distanceFromWall);
    RJLog.log("DeepRightFeedTarget/blueTarget", blueTarget);
    RJLog.log("DeepRightFeedTarget/adjustment", adjustment);
    RJLog.log("DeepRightFeedTarget/distance", distance);
    RJLog.log("DeepRightFeedTarget/floorTarget", floorTarget);
    RJLog.log("DeepRightFeedTarget/realTarget", realTarget);

    return realTarget;
  }

  public void setHubParameters(AimResult parameters) {
    lastHubTarget = hubTarget;
    hubTarget = parameters;
  }

  public AimResult getLastHubTarget() {
    return lastHubTarget;
  }

  public void setLeftFeedParameters(AimResult parameters) {
    leftFeedTarget = parameters;
  }

  public void setRightFeedParameters(AimResult parameters) {
    rightFeedTarget = parameters;
  }

  public AimResult getHubConfig() {
    return hubTarget;
  }

  public AimResult getLeftFeedConfig() {
    return leftFeedTarget;
  }

  public AimResult getRightFeedConfig() {
    return rightFeedTarget;
  }

  public boolean isBlindSpot(Translation2d drivePose, Translation3d target) {
    var hubCorner =
        drivePose.nearest(
            List.of(
                AllianceFlipUtil.mirror(FieldConstants.Hub.farLeftCorner),
                AllianceFlipUtil.mirror(FieldConstants.Hub.farRightCorner)));

    var robotToHub =
        FieldConstants.Hub.innerCenterPoint.toTranslation2d().minus(drivePose).getAngle();
    var robotToCorner = hubCorner.minus(drivePose).getAngle();
    var robotToTarget = target.toTranslation2d().minus(drivePose).getAngle();

    var hubToCorner = robotToCorner.minus(robotToHub);
    var hubToTarget = robotToTarget.minus(robotToHub);

    return hubToTarget.getMeasure().abs(Degrees) > hubToCorner.getMeasure().abs(Degrees);
  }

  private double getLeftFeedTargetLateral(double y) {
    var lateralLimit = feedTargetLateralLimit.get();

    // if (y < FieldConstants.fieldWidth - lateralLimit) {
    return FieldConstants.fieldWidth - lateralLimit;
    // } else {
    //   return y;
    // }
  }

  private double getRightFeedTargetLateral(double y) {
    var lateralLimit = feedTargetLateralLimit.get();

    // if (y < lateralLimit) {
    // return y;
    // } else {
    return lateralLimit;
    // }
  }

  /**
   * /** Determines whether the line segment from the given robot pose to the target position is
   * obstructed by the HUB. The HUB is modeled as a circle at its known center point with a defined
   * radius.
   *
   * @param pose the current robot position on the field
   * @param target the target location on the field
   * @param hubCenter the center point of the HUB as a Translation2d
   * @return true if the line segment from pose to target intersects the HUB, false otherwise
   */
  public boolean doesHubObscureShot(
      Translation2d pose, Translation2d target, Translation2d hubCenter, double hubRadius) {
    // Vector from pose to target
    Translation2d d = target.minus(pose);
    Translation2d f = pose.minus(hubCenter);

    double a = d.getNorm() * d.getNorm();
    double b = 2 * (f.getX() * d.getX() + f.getY() * d.getY());
    double c = (f.getX() * f.getX()) + (f.getY() * f.getY()) - hubRadius * hubRadius;

    double discriminant = b * b - 4 * a * c;

    if (discriminant < 0) {
      // Line doesn't intersect the circle at all
      return false;
    } else {
      // Ray intersects circle, check if intersection lies between pose and target
      discriminant = Math.sqrt(discriminant);

      double t1 = (-b - discriminant) / (2 * a);
      double t2 = (-b + discriminant) / (2 * a);

      // Check if either intersection lies within the segment [0,1]
      // t < 0 is before pose, t > 1 is after target, [0,1] is on the segment
      return (t1 >= 0 && t1 <= 1) || (t2 >= 0 && t2 <= 1);
    }
  }

  /**
   * Determines whether the line segment from the given robot pose to the target position is
   * obstructed by either the blue or red hub.
   *
   * <p>This method checks both alliance hub positions (blue and red) by calculating whether a shot
   * from the robot's current pose to the intended target crosses either hub's circular obstruction
   * zone.
   *
   * @param pose the current robot position on the field
   * @param target the intended target position on the field
   * @return true if the line from pose to target intersects either alliance's hub, false otherwise
   */
  public boolean doesEitherHubObscureShot(Translation2d pose, Translation2d target) {
    // A sketch explains this better, but
    // a circle in which the corners of the HUB and the corners of the NET are the outside perimeter
    // is centered 8 inches past the center of the HUB.
    var blueHubPose =
        FieldConstants.Hub.innerCenterPoint
            .toTranslation2d()
            .plus(new Translation2d(Units.inchesToMeters(8.0), 0));
    var redHubPose = AllianceFlipUtil.rotate(blueHubPose, true);

    var hubRadius = Units.inchesToMeters(45.3); // center to net = 39.3" + ball width
    return doesHubObscureShot(pose, target, blueHubPose, hubRadius)
        || doesHubObscureShot(pose, target, redHubPose, hubRadius);
  }

  /**
   * Determines whether the line segment from the given robot pose to the target position is
   * obstructed by either the blue or red hub.
   *
   * <p>This method checks both alliance hub positions (blue and red) by calculating whether a shot
   * from the robot's current pose to the intended target crosses either hub's circular obstruction
   * zone.
   *
   * @param pose the current robot position on the field
   * @param target the intended target position on the field
   * @return true if the line from pose to target intersects either alliance's hub, false otherwise
   */
  public boolean doesAllianceHubObscureShot(Translation2d pose, Translation2d target) {
    // A sketch explains this better, but
    // a circle in which the corners of the HUB and the corners of the NET are the outside perimeter
    // is centered 8 inches past the center of the HUB.
    var blueHubPose =
        FieldConstants.Hub.innerCenterPoint
            .toTranslation2d()
            .plus(new Translation2d(Units.inchesToMeters(8.0), 0));
    var allianceHubPose = AllianceFlipUtil.rotate(blueHubPose);

    RJLog.log("AllianceHubCenter", new Pose2d(allianceHubPose, Rotation2d.kZero));

    var hubRadius = Units.inchesToMeters(45.3); // center to net = 39.3" + ball width
    return doesHubObscureShot(pose, target, allianceHubPose, hubRadius);
  }
}
