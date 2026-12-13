package com.swrobotics.robot.config;

import com.ctre.phoenix6.CANBus;

/**
 * Global robot timing, CAN IDs, and logging settings.
 */
public final class RobotConstants {
    private RobotConstants() {}

    public static final String kProjectName = "TankDrive2026";
    public static final double kLoopPeriodSec = 0.02;

    public static final boolean kEnableNT4Logging = true;
    public static final boolean kEnableFileLogging = true;
    public static final boolean kEnablePDPLogging = true;

    public static final CANBus kRioCANBus = CANBus.roboRIO();
    public static final int kScoringArmId = 5;
    public static final int kPDPId = 50;
}