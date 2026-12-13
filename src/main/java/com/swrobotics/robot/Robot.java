package com.swrobotics.robot;

import com.swrobotics.robot.config.RobotConstants;
import edu.wpi.first.hal.can.CANStatus;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.concurrent.ConcurrentLinkedQueue;
import org.littletonrobotics.junction.LoggedPowerDistribution;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * Main robot lifecycle class using AdvantageKit in logging-only mode.
 */
public class Robot extends LoggedRobot {
    // Required by NTEntry.java to marshal NetworkTables listener callbacks onto the main thread
    private static final ConcurrentLinkedQueue<Runnable> mainThreadQueue = new ConcurrentLinkedQueue<>();

    private final RobotContainer robotContainer;
    private Command autonomousCommand;
    private double lastLoopStartSec;

    /**
     * Queues a task to execute on the main robot thread on the next periodic loop.
     *
     * @param runnable task to run on main thread
     */
    public static void runOnMainThread(Runnable runnable) {
        if (runnable != null) {
            mainThreadQueue.add(runnable);
        }
    }

    public Robot() {
        super(RobotConstants.kLoopPeriodSec);

        Logger.recordMetadata("ProjectName", RobotConstants.kProjectName);
        Logger.recordMetadata("RuntimeType", getRuntimeType().toString());

        if (RobotConstants.kEnableNT4Logging) {
            Logger.addDataReceiver(new NT4Publisher());
        }
        if (RobotConstants.kEnableFileLogging && isReal()) {
            Logger.addDataReceiver(new WPILOGWriter());
        }
        if (RobotConstants.kEnablePDPLogging && isReal()) {
            LoggedPowerDistribution.getInstance(RobotConstants.kPDPId, ModuleType.kCTRE);
        }

        Logger.start();

        robotContainer = new RobotContainer();
        lastLoopStartSec = Timer.getFPGATimestamp();
    }

    @Override
    public void robotPeriodic() {
        double now = Timer.getFPGATimestamp();
        double loopTimeMs = (now - lastLoopStartSec) * 1000.0;
        lastLoopStartSec = now;

        Runnable task;
        while ((task = mainThreadQueue.poll()) != null) {
            task.run();
        }

        CommandScheduler.getInstance().run();
        robotContainer.periodic();

        CANStatus canStatus = RobotController.getCANStatus();
        Logger.recordOutput("Robot/BatteryVoltage", RobotController.getBatteryVoltage());
        Logger.recordOutput("Robot/CANUtilizationPercent", canStatus.percentBusUtilization * 100.0);
        Logger.recordOutput("Robot/LoopTimeMs", loopTimeMs);
    }

    @Override
    public void disabledInit() {
        robotContainer.onDisabledInit();
    }

    @Override
    public void disabledPeriodic() {
        robotContainer.onDisabledPeriodic();
    }

    @Override
    public void autonomousInit() {
        autonomousCommand = robotContainer.getAutonomousCommand();
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void teleopInit() {
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
        robotContainer.onTeleopInit();
    }

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }
}