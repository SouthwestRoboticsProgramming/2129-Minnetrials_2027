package com.swrobotics.robot.logging;

import edu.wpi.first.math.geometry.Pose2d;
import org.littletonrobotics.junction.Logger;

/**
 * Publishes robot Pose2d to AdvantageKit for AdvantageScope's 2D/3D Field tabs.
 */
public final class FieldView {
    private FieldView() {}

    /**
     * Records the current robot pose to AdvantageKit.
     *
     * @param robotPose current robot Pose2d
     */
    public static void publishRobotPose(Pose2d robotPose) {
        Logger.recordOutput("Drive/Pose", robotPose);
        Logger.recordOutput("Field/RobotPose", robotPose);
    }
}