package com.swrobotics.robot.commands;

import com.swrobotics.robot.subsystems.drive.DriveSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public final class AutonomousCommands {

    // Flip to -0.4 if the robot drives backward during autonomous
    private static final double kAutoForwardSpeed = 0.4;
    private static final double kAutoDriveDurationSeconds = 2.0;

    private AutonomousCommands() {
    }

    public static Command driveForwardTwoSeconds(DriveSubsystem drive) {
        return drive.driveTimed(kAutoForwardSpeed, 0.0, 2.0)
                .withName("Auto: Drive Forward 2s");
    }
}