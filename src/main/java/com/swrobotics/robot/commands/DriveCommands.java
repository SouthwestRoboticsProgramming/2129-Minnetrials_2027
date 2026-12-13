package com.swrobotics.robot.commands;

import com.swrobotics.robot.subsystems.drive.DriveSubsystem;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Helper command factories for driving and turning to angles.
 */
public final class DriveCommands {
    private DriveCommands() {}

    public static Command turnToAngle(DriveSubsystem drive, Rotation2d target) {
        return drive.turnToAngle(target);
    }

    public static Command turnToAngle(DriveSubsystem drive, Supplier<Rotation2d> targetSupplier) {
        return drive.turnToAngle(targetSupplier);
    }

    public static Command turnByAngle(DriveSubsystem drive, Rotation2d delta) {
        AtomicReference<Rotation2d> target = new AtomicReference<>(new Rotation2d());
        return Commands.sequence(
                        Commands.runOnce(() -> target.set(drive.getHeading().plus(delta))),
                        drive.turnToAngle(target::get))
                .withName("TurnByAngle_" + Math.round(delta.getDegrees()) + "deg");
    }

    public static Command turnToAngleWhileDriving(
            DriveSubsystem drive,
            DoubleSupplier forwardSupplier,
            Supplier<Rotation2d> targetSupplier) {
        return drive.turnToAngleWhileDriving(forwardSupplier, targetSupplier);
    }

    public static Command driveTimed(DriveSubsystem drive, double seconds, double forwardPercent) {
        return Commands.run(() -> drive.setRawDriveOutputs(forwardPercent, 0.0), drive)
                .withTimeout(seconds)
                .finallyDo(drive::stop)
                .withName("DriveTimed");
    }
}