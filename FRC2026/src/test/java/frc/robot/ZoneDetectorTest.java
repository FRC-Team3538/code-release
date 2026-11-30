package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.constants.FieldConstants;
import frc.robot.constants.FieldConstants.LinesHorizontal;
import frc.robot.constants.FieldConstants.Tower;
import org.junit.jupiter.api.Test;

public class ZoneDetectorTest {

  @Test
  public void testZoneClassificationBlueFrame() {
    double near = FieldConstants.LinesVertical.allianceZone;
    double far = FieldConstants.LinesVertical.oppAllianceZone;

    assertEquals(
        ZoneDetector.Zone.ALLIANCE,
        ZoneDetector.of(new Pose2d(near - 0.01, 0.0, new Rotation2d()), false));

    assertEquals(
        ZoneDetector.Zone.NEUTRAL, ZoneDetector.of(new Pose2d(near, 0.0, new Rotation2d()), false));

    double center = FieldConstants.LinesVertical.center;
    assertEquals(
        ZoneDetector.Zone.NEUTRAL,
        ZoneDetector.of(new Pose2d(center, 0.0, new Rotation2d()), false));

    assertEquals(
        ZoneDetector.Zone.OPPONENT,
        ZoneDetector.of(new Pose2d(far + 0.01, 0.0, new Rotation2d()), false));

    assertEquals(
        ZoneDetector.Zone.ALLIANCE_TOWER,
        ZoneDetector.of(
            new Pose2d(Tower.centerPoint.getX() / 2, Tower.centerPoint.getY(), new Rotation2d()),
            false));

    assertEquals(
        ZoneDetector.Zone.OPPONENT_TOWER,
        ZoneDetector.of(
            new Pose2d(
                Tower.oppCenterPoint.getX() + Tower.frontFaceX / 2,
                Tower.oppCenterPoint.getY(),
                new Rotation2d()),
            false));
  }

  @Test
  public void testZoneClassificationWithFlip() {
    double near = FieldConstants.LinesVertical.allianceZone;
    double far = FieldConstants.LinesVertical.oppAllianceZone;

    // Blue alliance (flip = false)
    // 1. In blue alliance zone
    System.out.println("Testing blue on blue alliance zone");
    assertEquals(
        ZoneDetector.Zone.ALLIANCE,
        ZoneDetector.of(new Pose2d(near - 0.1, 0.0, new Rotation2d()), false));
    // 2. In blue side bump (close to hub center)
    double blueHubCenter = FieldConstants.LinesVertical.hubCenter;
    double bumpY = FieldConstants.LinesHorizontal.center;
    System.out.println("Testing blue on blue side bump");
    assertEquals(
        ZoneDetector.Zone.BUMP,
        ZoneDetector.of(new Pose2d(blueHubCenter, bumpY, new Rotation2d()), false));
    // 3. In neutral zone
    double neutralX = LinesHorizontal.center;
    System.out.println("Testing blue on neutral zone");
    assertEquals(
        ZoneDetector.Zone.NEUTRAL,
        ZoneDetector.of(new Pose2d(neutralX, 0.0, new Rotation2d()), false));
    // 4. In red side bump (far hub center)
    double redHubCenter = FieldConstants.LinesVertical.oppHubCenter;
    System.out.println("Testing blue on red side bump");
    assertEquals(
        ZoneDetector.Zone.BUMP,
        ZoneDetector.of(new Pose2d(redHubCenter, bumpY, new Rotation2d()), false));
    // 5. In red alliance zone
    System.out.println("Testing blue on red alliance zone");
    assertEquals(
        ZoneDetector.Zone.OPPONENT,
        ZoneDetector.of(new Pose2d(far + 0.1, 0.0, new Rotation2d()), false));

    // Red alliance (flip = true)
    // 1. In red alliance zone (should flip with far + 0.1)
    System.out.println("Testing red on red alliance zone");
    assertEquals(
        ZoneDetector.Zone.ALLIANCE,
        ZoneDetector.of(new Pose2d(far + 0.1, 0.0, new Rotation2d()), true));
    // 2. In red side bump (should flip location)
    System.out.println("Testing red on red side bump");
    assertEquals(
        ZoneDetector.Zone.BUMP,
        ZoneDetector.of(new Pose2d(redHubCenter, bumpY, new Rotation2d()), true));
    // 3. In neutral zone (should flip using neutralX)
    System.out.println("Testing red on neutral zone");
    assertEquals(
        ZoneDetector.Zone.NEUTRAL,
        ZoneDetector.of(new Pose2d(neutralX, 0.0, new Rotation2d()), true));
    // 4. In blue side bump (should flip location)
    System.out.println("Testing red on blue side bump");
    assertEquals(
        ZoneDetector.Zone.BUMP,
        ZoneDetector.of(new Pose2d(blueHubCenter, bumpY, new Rotation2d()), true));
    // 5. In blue alliance zone (should flip with near - 0.1)
    System.out.println("Testing red on blue alliance zone");
    assertEquals(
        ZoneDetector.Zone.OPPONENT,
        ZoneDetector.of(new Pose2d(near - 0.1, 0.0, new Rotation2d()), true));
  }
}
