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

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;

import org.photonvision.*;

public class VisionConstants {

  public static final int missedUpdateLimit = 500; // 250 updates per second

  // AprilTag layout
  public static AprilTagFieldLayout aprilTagLayout =
      AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark); // FRC NE
  //     AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

  // TODO Define custom school field tag setup... and a way to switch??

  public static final int INVALID_APRIL_TAG = -1;

  // Camera names, must match names configured on coprocessor
  public static String DriverCam = "DriverCam";
  public static String FrontRightCam = "FrontRightAprilCam";
  public static String RearModuleA = "RearCamModuleA";
  public static String RearModuleB = "RearCamModuleB";
  public static String QuestNav = "QuestNav";

  //  public static String rightChassisApriltag = "rightChassisApriltag";

  // Robot to camera transforms - Need to be configured relative to gyro
  // These values are centered on the "robot center"
  // Gyro will be offset from this.
  public static Transform3d robotToDriverCam = // Top left Seat Camera
      new Transform3d(
          Units.inchesToMeters(1.5),
          Units.inchesToMeters(12.5),
          Units.inchesToMeters(23.75),
          new Rotation3d(0.0, 0, 0));

  public static Transform3d robotToQuestNav = // Top left Seat Camera
      new Transform3d(
          Units.inchesToMeters(1.5),
          Units.inchesToMeters(12.5),
          Units.inchesToMeters(23.75),
          new Rotation3d(0.0, 0, 0));

  public static Transform3d robotToFrontAprilCam = // Top right Seat Camera
      new Transform3d(
          Units.inchesToMeters(0.5),
          Units.inchesToMeters(-12.5),
          Units.inchesToMeters(25.75),
          new Rotation3d(0.0, 0, 0));
  public static Transform3d robotToRearModuleA = // Rear Left
      new Transform3d(
          Units.inchesToMeters(-11.375),
          Units.inchesToMeters(-10.875),
          Units.inchesToMeters(7.5),
          new Rotation3d(0.0, Units.degreesToRadians(15), Units.degreesToRadians(160)));
  public static Transform3d robotToRearModuleB = // Rear Right
    new Transform3d(
        Units.inchesToMeters(-11.375),
        Units.inchesToMeters(10.875),
        Units.inchesToMeters(7.5),
        new Rotation3d(0.0, Units.degreesToRadians(15), Units.degreesToRadians(200)));
        
// 20 toe out
// 15 up
  // Basic filtering thresholds
  public static double maxAmbiguity = 0.2; //was 0.3, PhotonVision suggests 0.2
  public static double maxZError = 0.75;

  // Standard deviation baselines, for 1 meter distance and 1 tag
  // (Adjusted automatically based on distance and # of tags)
  public static double linearStdDevBaseline = 0.02; // Meters
  public static double angularStdDevBaseline = 0.06; // Radians

  // Standard deviation multipliers for each camera
  // (Adjust to trust some cameras more than others)
  public static double[] cameraStdDevFactors =
      new double[] {
        1.0, // leftChassisApriltag
        1.0 // rightChassisApriltag
      };

  // Multipliers to apply for MegaTag 2 observations
  public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
  public static double angularStdDevMegatag2Factor =
      Double.POSITIVE_INFINITY; // No rotation data available
}
