// Copyright 2021-2024 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.subsystems.vision;

import static frc.robot.constants.VisionConstants.blueHubTags;
import static frc.robot.constants.VisionConstants.redHubTags;
import static frc.robot.constants.VisionConstants.trenchTags;

import com.ctre.phoenix6.Utils;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.constants.VisionConstants;
import frc.robot.lib.gtsam.GtsamInterface;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;

/** IO implementation for real PhotonVision hardware. */
public class VisionIOPhotonVision implements VisionIO {
  protected final PhotonCamera camera;
  protected final Transform3d robotToCamera;

  /**
   * Creates a new VisionIOPhotonVision.
   *
   * @param name The configured name of the camera.
   * @param rotationSupplier The 3D position of the camera relative to the robot.
   */
  public VisionIOPhotonVision(String name, Transform3d robotToCamera) {
    camera = new PhotonCamera(name);
    this.robotToCamera = robotToCamera;
    PhotonCamera.setVersionCheckEnabled(false);
  }

  public static boolean sentPrior = false;
  public static boolean gtsamSeeded = false;

  @Override
  public void updateInputs(VisionIOInputs inputs, GtsamInterface gtsam) {
    inputs.connected = camera.isConnected();
    inputs.name = camera.getName();

    // Read new camera observations
    Set<Short> tagIds = new HashSet<>();
    List<PoseObservation> poseObservations = new LinkedList<>();
    for (var result : camera.getAllUnreadResults()) {
      // Update latest target observation
      // if (result.hasTargets()) {
      //   inputs.latestTargetObservation =
      //       new TargetObservation(
      //           Rotation2d.fromDegrees(result.getBestTarget().getYaw()),
      //           Rotation2d.fromDegrees(result.getBestTarget().getPitch()));
      // } else {
      //   inputs.latestTargetObservation = new TargetObservation(new Rotation2d(), new
      // Rotation2d());
      // }

      // Add pose observation
      if (result.multitagResult.isPresent()) {
        var multitagResult = result.multitagResult.get();

        var tagsOnHub = 0;
        var tagsOnTrench = 0;
        for (var tag : multitagResult.fiducialIDsUsed) {
          if (DriverStation.getAlliance().isPresent()
              && DriverStation.getAlliance().get() == DriverStation.Alliance.Red) {
            if (redHubTags.contains(tag)) {
              tagsOnHub++;
            }
          } else if (DriverStation.getAlliance().isPresent()
              && DriverStation.getAlliance().get() == DriverStation.Alliance.Blue) {
            if (blueHubTags.contains(tag)) {
              tagsOnHub++;
            }
          }
          if (trenchTags.contains(tag)) {
            tagsOnTrench++;
          }
        }

        if (tagsOnHub < 2 && DriverStation.getAlliance().isPresent()) {
          continue;
        }

        // Calculate robot pose

        if (!sentPrior) {
          Transform3d fieldToCamera = multitagResult.estimatedPose.best;
          Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
          Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

          gtsam.sendPrior(
              (long) (Utils.fpgaToCurrentTime(result.getTimestampSeconds()) * 1e6),
              robotPose,
              DriverStation.isDisabled());
          sentPrior = true;
          gtsamSeeded = true;

          // Calculate average tag distance
          // double totalTagDistance = 0.0;
          // for (var target : result.targets) {
          //   totalTagDistance += target.bestCameraToTarget.getTranslation().getNorm();
          // }

          // Add tag IDs
          tagIds.addAll(multitagResult.fiducialIDsUsed);

          // Add observation
          poseObservations.add(
              new PoseObservation(
                  result.getTimestampSeconds(), // Timestamp
                  robotPose, // 3D pose estimate
                  multitagResult.estimatedPose.ambiguity, // Ambiguity
                  multitagResult.fiducialIDsUsed.size(), // Tag count
                  0.0, // totalTagDistance / result.targets.size(), // Average tag distance
                  new EstimatedRobotPose(
                      robotPose, result.getTimestampSeconds(), result.getTargets()),
                  PoseObservationType.PHOTONVISION)); // Observation type
        }
      } else if (!result.targets.isEmpty()) { // Single tag result
        var target = result.targets.get(0);

        // Calculate robot pose
        var tagPose = VisionConstants.aprilTagLayout.getTagPose(target.fiducialId);
        if (tagPose.isPresent()) {
          // Transform3d fieldToTarget =
          //     new Transform3d(tagPose.get().getTranslation(), tagPose.get().getRotation());
          // Transform3d cameraToTarget = target.bestCameraToTarget;
          // Transform3d fieldToCamera = fieldToTarget.plus(cameraToTarget.inverse());
          // Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
          // Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(),
          // fieldToRobot.getRotation());

          // Add tag ID
          tagIds.add((short) target.fiducialId);

          // Add observation
          poseObservations.add(
              new PoseObservation(
                  result.getTimestampSeconds(), // Timestamp
                  new Pose3d(), // robotPose, // 3D pose estimate
                  target.poseAmbiguity, // Ambiguity
                  1, // Tag count
                  0.0, // cameraToTarget.getTranslation().getNorm(), // Average tag distance
                  new EstimatedRobotPose(
                      new Pose3d(), // robotPose,
                      result.getTimestampSeconds(),
                      result.getTargets()),
                  PoseObservationType.PHOTONVISION)); // Observation type
        }
      }
    }

    // Save pose observations to inputs object
    inputs.poseObservations = new PoseObservation[poseObservations.size()];
    for (int i = 0; i < poseObservations.size(); i++) {
      inputs.poseObservations[i] = poseObservations.get(i);
    }

    // Save tag IDs to inputs objects
    inputs.tagIds = new int[tagIds.size()];
    int i = 0;
    for (int id : tagIds) {
      inputs.tagIds[i++] = id;
    }
  }

  public String getName() {
    return camera.getName();
  }

  @Override
  public void publishToGtsam(GtsamInterface gtsam) {
    gtsam.sendRobotToCam(getName(), robotToCamera);
    gtsam.setCamIntrinsics(getName(), camera.getCameraMatrix(), camera.getDistCoeffs());
  }
}
