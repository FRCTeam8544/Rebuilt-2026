// Copyright 2021-2025 FRC 6328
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

import static frc.robot.subsystems.vision.VisionConstants.*;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;

import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;

/** IO implementation for real QuestNav hardware. */
public class VisionIOQuestNav implements VisionIO {
  protected final QuestNav questNav;
  protected final Transform3d cameraToRobot;

  /**
   * Creates a new VisionIOQuestNav.
   *
   * @param name The configured name of the camera.
   * @param rotationSupplier The 3D position of the camera relative to the robot.
   */
  public VisionIOQuestNav(String name, Transform3d robotToCamera) {
    questNav = new QuestNav();
    this.cameraToRobot = robotToCamera.inverse();

  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    //inputs.connected = camera.isConnected();

    // Read new camera observations
    Set<Short> tagIds = new HashSet<>();
    List<PoseObservation> poseObservations = new LinkedList<>();
   
    
    Matrix<N3, N1> QUESTNAV_STD_DEVS =
    VecBuilder.fill(
        0.02,        // X position trust (20 mm)
        0.02,        // Y position trust (20 mm)
        0.0872665);  // Rotation trust (5 degrees)

    // Get the latest pose data frames from the Quest
    PoseFrame[] poseFrames = questNav.getAllUnreadPoseFrames();

    // Loop over the pose data frames and send them to the pose estimator
    for (PoseFrame questFrame : poseFrames) {
        // Make sure the Quest was tracking the pose for this frame
        if (questFrame.isTracking()) {
            // Get the pose of the Quest
            Pose3d questPose = questFrame.questPose3d();
            // Get timestamp for when the data was sent
            double timestamp = questFrame.dataTimestamp();

            // Transform by the mount pose to get your robot pose
            Pose3d robotPose = questPose.transformBy(cameraToRobot);

            // You can put some sort of filtering here if you would like!

            // Add the measurement to our estimator
          //  swerveDriveSubsystem.addVisionMeasurement(robotPose.toPose2d(), timestamp, QUESTNAV_STD_DEVS);

           // Add observation
           poseObservations.add(
             new PoseObservation(
                timestamp, // Timestamp
                robotPose, // 3D pose estimate
                0.02, // Ambiguity
                2, //multitagResult.fiducialIDsUsed.size(), // Tag count
                3, // Average tag distance
                PoseObservationType.QUESTNAV)); // Observation type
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
}
