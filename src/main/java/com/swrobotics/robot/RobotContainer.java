package com.swrobotics.robot;

import com.swrobotics.robot.commands.AutonomousCommands;
import com.swrobotics.robot.control.ControlBoard;
import com.swrobotics.robot.subsystems.drive.DriveSubsystem;
import com.swrobotics.robot.subsystems.scoringArm.ScoringArmSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * Creates subsystems, binds controls, and provides autonomous selection.
 */
public class RobotContainer {
    public final DriveSubsystem driveSubsystem;
    public final ScoringArmSubsystem scoringArmSubsystem;
    public final ControlBoard controlBoard;

    private final LoggedDashboardChooser<Command> autoChooser;

    public RobotContainer() {
        driveSubsystem = new DriveSubsystem();
        scoringArmSubsystem = new ScoringArmSubsystem();
        controlBoard = new ControlBoard(this);

        autoChooser = new LoggedDashboardChooser<>("Auto Choices");
        autoChooser.addDefaultOption("Do Nothing", AutonomousCommands.doNothing());
        autoChooser.addOption(
                "Drive Forward, Turn 90, Drive Forward",
                AutonomousCommands.driveTurnDrive(driveSubsystem));
    }

    /**
     * Returns the selected autonomous command.
     *
     * @return autonomous command
     */
    public Command getAutonomousCommand() {
        Command selected = autoChooser.get();
        return selected != null ? selected : AutonomousCommands.doNothing();
    }

    public void onDisabledInit() {
        driveSubsystem.resetLimiters();
        driveSubsystem.stop();
    }

    public void onDisabledPeriodic() {
        driveSubsystem.resetLimiters();
    }

    public void onTeleopInit() {
        driveSubsystem.resetLimiters();
    }

    /**
     * Runs once per robot loop to keep scoring slow-drive synced and log controller inputs.
     */
    public void periodic() {
        driveSubsystem.setScoringSlowMode(scoringArmSubsystem.isScoringState());
        controlBoard.logInputs();
    }
}