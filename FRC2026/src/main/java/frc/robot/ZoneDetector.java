package frc.robot;

import static edu.wpi.first.units.Units.Inches;
import static frc.robot.constants.FieldConstants.Hub;
import static frc.robot.constants.FieldConstants.LinesVertical;

import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rectangle2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleSubscriber;
import frc.robot.constants.FieldConstants;
import frc.robot.constants.FieldConstants.LinesHorizontal;
import frc.robot.constants.FieldConstants.Tower;
import frc.robot.lib.AllianceFlipUtil;

public final class ZoneDetector {
  private static final DoubleSubscriber trackWidth =
      DogLog.tunable("ZoneDetector/TrackWidth", 22.0, Inches);

  private ZoneDetector() {}

  public enum Zone {
    ALLIANCE,
    NEUTRAL,
    OPPONENT,
    BUMP,
    ALLIANCE_TOWER,
    OPPONENT_TOWER
  }

  public static Zone of(Pose2d pose) {
    return zoneForPose(pose, AllianceFlipUtil.shouldFlip());
  }

  public static Zone of(Pose2d pose, boolean flip) {
    return zoneForPose(pose, flip);
  }

  private static Zone zoneForPose(Pose2d pose, boolean flip) {

    var trackWidthValue = Units.inchesToMeters(trackWidth.get());

    var nearBumpZone =
        new Rectangle2d(
            new Translation2d(
                LinesVertical.hubCenter - Hub.width / 2 - trackWidthValue / 2,
                LinesHorizontal.leftBumpStart),
            new Translation2d(
                LinesVertical.hubCenter + Hub.width / 2 + trackWidthValue / 2,
                LinesHorizontal.rightBumpEnd));
    var farBumpZone =
        new Rectangle2d(
            new Translation2d(
                LinesVertical.oppHubCenter - Hub.width / 2 - trackWidthValue / 2,
                LinesHorizontal.leftBumpStart),
            new Translation2d(
                LinesVertical.oppHubCenter + Hub.width / 2 + trackWidthValue / 2,
                LinesHorizontal.rightBumpEnd));
    // Rotate pose such that we act as if we're on blue (b/c blue origin)
    pose = AllianceFlipUtil.rotate(pose, flip);

    if (nearBumpZone.contains(pose.getTranslation())) {
      return Zone.BUMP;
    }

    if (farBumpZone.contains(pose.getTranslation())) {
      return Zone.BUMP;
    }

    if (pose.getX() < LinesVertical.allianceZone) {
      var towerCenter = FieldConstants.Tower.centerPoint.getY();
      var towerRight = towerCenter - Tower.rungLenth / 2;
      var towerLeft = towerCenter + Tower.rungLenth / 2;
      if (pose.getX() < Tower.frontFaceX && towerRight < pose.getY() && pose.getY() < towerLeft) {
        return Zone.ALLIANCE_TOWER;
      }
      return Zone.ALLIANCE;
    }
    if (pose.getX() > LinesVertical.oppAllianceZone) {
      var towerCenter = FieldConstants.Tower.oppCenterPoint.getY();
      var towerRight = towerCenter - Tower.rungLenth / 2;
      var towerLeft = towerCenter + Tower.rungLenth / 2;
      if (pose.getX() > Tower.oppFrontFaceX
          && towerRight < pose.getY()
          && pose.getY() < towerLeft) {
        return Zone.OPPONENT_TOWER;
      }
      return Zone.OPPONENT;
    }

    return Zone.NEUTRAL;
  }
}
