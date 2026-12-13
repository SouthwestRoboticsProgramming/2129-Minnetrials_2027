package com.swrobotics.robot.commands;

import com.swrobotics.robot.subsystems.drive.DriveConfig;
import com.swrobotics.robot.subsystems.drive.DriveSubsystem;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

/**
 * Factory methods for autonomous routines.
 */
public final class AutonomousCommands {
    private AutonomousCommands() {}

    public static Command doNothing() {
        return Commands.none().withName("AutoDoNothing");
    }

    public static Command driveTurnDrive(DriveSubsystem drive) {
        return Commands.sequence(
                        drive.zeroGyroCommand(),
                        DriveCommands.driveTimed(
                                drive, DriveConfig.AUTO_DRIVE_TIME_SEC, DriveConfig.AUTO_DRIVE_PERCENT),
                        Commands.waitSeconds(0.15),
                        DriveCommands.turnByAngle(drive, Rotation2d.fromDegrees(90.0)),
                        Commands.waitSeconds(0.15),
                        DriveCommands.driveTimed(
                                drive, DriveConfig.AUTO_DRIVE_TIME_SEC, DriveConfig.AUTO_DRIVE_PERCENT))
                .finallyDo(drive::stop)
                .withName("AutoDriveTurn90Drive");
    }
}