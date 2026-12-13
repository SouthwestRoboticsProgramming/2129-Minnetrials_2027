package com.swrobotics.robot.control;

import com.swrobotics.robot.RobotContainer;
import com.swrobotics.robot.subsystems.drive.DriveSubsystem;
import com.swrobotics.robot.subsystems.drive.DriveSubsystem.SpeedMode;
import com.swrobotics.robot.subsystems.scoringArm.ScoringArmSubsystem;
import com.swrobotics.robot.subsystems.scoringArm.ScoringArmSubsystem.State;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import org.littletonrobotics.junction.Logger;

/**
 * Maps driver and operator Xbox controllers to subsystem commands.
 *
 * <pre>
 * DRIVER (Port 0):
 *   Left Stick Y  : Forward / Reverse
 *   Right Stick X : Turn (pushed right = CW; negated to CCW-positive internally)
 *   Right Bumper  : Hold for FAST drive mode
 *   X             : Hold to SCORE_COOKIE (drive automatically slows)
 *   Y             : Hold to SCORE_MILK (drive automatically slows)
 *   D-Pad Up      : Turn to 0 deg
 *   D-Pad Right   : Turn to 90 deg
 *   D-Pad Down    : Turn to 180 deg
 *   D-Pad Left    : Turn to 270 deg
 *   Start / Back  : Zero gyro heading (works while disabled)
 *
 * OPERATOR (Port 1):
 *   X             : Hold to SCORE_COOKIE (drive automatically slows)
 *   Y             : Hold to SCORE_MILK (drive automatically slows)
 *   Start         : Home scoring arm
 * </pre>
 */

public class ControlBoard {
    private final CommandXboxController driver = new CommandXboxController(0);
    private final CommandXboxController operator = new CommandXboxController(1);

    private final DriveSubsystem drive;
    private final ScoringArmSubsystem arm;

    private final Trigger inScoringMode;

    public ControlBoard(RobotContainer container) {
        this.drive = container.driveSubsystem;
        this.arm = container.scoringArmSubsystem;

        this.inScoringMode = new Trigger(
                () -> {
                    State state = arm.getState();
                    return state == State.SCORE_COOKIE || state == State.SCORE_MILK;
                });

        configureDriveBindings();
        configureArmBindings();
    }

    private void configureDriveBindings() {
        drive.setDefaultCommand(drive.arcadeDrive(() -> -driver.getLeftY(), () -> -driver.getRightX()));

        // Slow mode automatically while in any scoring mode; re-evaluate mode on exit.
        inScoringMode
                .onTrue(
                        Commands.runOnce(() -> {
                                    if (!driver.getHID().getRightBumperButton()) {
                                        drive.setSpeedMode(SpeedMode.SLOW);
                                    }
                                })
                                .withName("EnterScoringSlowMode"))
                .onFalse(
                        Commands.runOnce(this::syncSpeedMode)
                                .withName("ExitScoringSlowMode"));

        // Fast mode button (Right Bumper): overrides Slow while held; re-evaluates on release.
        driver.rightBumper()
                .whileTrue(
                        Commands.startEnd(
                                        () -> drive.setSpeedMode(SpeedMode.FAST),
                                        this::syncSpeedMode)
                                .ignoringDisable(true)
                                .withName("HoldFastMode"));

        driver.povUp().whileTrue(drive.turnToAngle(Rotation2d.fromDegrees(0.0)));
        driver.povRight().whileTrue(drive.turnToAngle(Rotation2d.fromDegrees(90.0)));
        driver.povDown().whileTrue(drive.turnToAngle(Rotation2d.fromDegrees(180.0)));
        driver.povLeft().whileTrue(drive.turnToAngle(Rotation2d.fromDegrees(270.0)));

        driver.start().or(driver.back()).onTrue(drive.zeroGyroCommand());
    }

    private void configureArmBindings() {
        driver.x().or(operator.x()).whileTrue(arm.commandSetState(State.SCORE_COOKIE));
        driver.y().or(operator.y()).whileTrue(arm.commandSetState(State.SCORE_MILK));
        operator.start().onTrue(arm.commandHome());
    }

    private void syncSpeedMode() {
        if (driver.getHID().getRightBumperButton()) {
            drive.setSpeedMode(SpeedMode.FAST);
        } else if (inScoringMode.getAsBoolean()) {
            drive.setSpeedMode(SpeedMode.SLOW);
        } else {
            drive.setSpeedMode(SpeedMode.NORMAL);
        }
    }

    public void logInputs() {
        Logger.recordOutput("Controls/DriverLeftY", -driver.getLeftY());
        Logger.recordOutput("Controls/DriverRightX", -driver.getRightX());
        Logger.recordOutput("Controls/DriverFastBumper", driver.getHID().getRightBumperButton());
        Logger.recordOutput("Controls/InScoringMode", inScoringMode.getAsBoolean());
        Logger.recordOutput("Controls/DriverPOV", driver.getHID().getPOV());
        Logger.recordOutput("Controls/DriverX", driver.getHID().getXButton());
        Logger.recordOutput("Controls/DriverY", driver.getHID().getYButton());
        Logger.recordOutput("Controls/OperatorX", operator.getHID().getXButton());
        Logger.recordOutput("Controls/OperatorY", operator.getHID().getYButton());
    }
}