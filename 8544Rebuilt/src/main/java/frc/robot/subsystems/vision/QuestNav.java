import gg.questnav.questnav.QuestNav;

QuestNav questNav = new QuestNav();

@Override
public void periodic() {
   questNav.commandPeriodic();
}



import gg.questnav.questnav.QuestNav;
import gg.questnav.questnav.PoseFrame;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Rotation3d;

QuestNav questNav = new QuestNav();

// Geometrical transform from the robot center to the Quest headset.
// Example: Quest is 0.3m forward, 0.0m left, 0.5m above robot center, with no rotation.
Transform3d ROBOT_TO_QUEST = new Transform3d(0.3, 0.0, 0.5, new Rotation3d());

// Get the latest pose data frames from the Quest
PoseFrame[] poseFrames = questNav.getAllUnreadPoseFrames();

if (poseFrames.length > 0) {
    // Get the most recent Quest pose
    Pose3d questPose = poseFrames[poseFrames.length - 1].questPose3d();

    // Transform by the mount pose to get your robot pose
    Pose3d robotPose = questPose.transformBy(ROBOT_TO_QUEST.inverse());
}