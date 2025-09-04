package frc.robot.util;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.SimulationVisualizer;

public class PoseUtils {
  public static Pose3d rotationToRobotRelative(Pose3d originPose, Rotation3d rotation) {
    return new Pose3d(
        new Translation3d()
            .minus(originPose.getTranslation())
            .rotateBy(rotation)
            .plus(originPose.getTranslation()),
        rotation);
  }

  public static Pose3d robotToFieldPose(Pose3d robotRelativePose) {
    return new Pose3d(SimulationVisualizer.getInstance().getRealPose())
        .plus(new Transform3d(robotRelativePose.getTranslation(), robotRelativePose.getRotation()));
  }
}
