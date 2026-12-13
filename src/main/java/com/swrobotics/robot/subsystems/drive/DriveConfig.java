package com.swrobotics.robot.subsystems.drive;

import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.swrobotics.lib.net.NTDouble;
import com.swrobotics.lib.net.NTEntry;

/**
 * Configuration constants and NetworkTables tunables for the zero-encoder tank drivebase.
 */
public final class DriveConfig {
    private DriveConfig() {}

    // Motor inversion per side (set in SRX config, never in drive math)
    public static final boolean LEFT_INVERTED = false;
    public static final boolean RIGHT_INVERTED = true;

    // SRX electrical & backup ramp settings (supply limit only; SRX has no stator limit)
    public static final int SUPPLY_CURRENT_LIMIT_AMPS = 40;
    public static final int SUPPLY_PEAK_THRESHOLD_AMPS = 55;
    public static final double SUPPLY_PEAK_DURATION_SEC = 0.2;
    public static final NeutralMode NEUTRAL_MODE = NeutralMode.Brake;
    public static final double VOLTAGE_COMP_VOLTS = 12.0;
    public static final double OPEN_LOOP_RAMP_SEC = 0.08;

    // Pigeon 2 mount pose & update rate
    public static final double PIGEON_MOUNT_YAW_DEG = 0.0;
    public static final double PIGEON_MOUNT_PITCH_DEG = 0.0;
    public static final double PIGEON_MOUNT_ROLL_DEG = 0.0;
    public static final double PIGEON_UPDATE_HZ = 50.0;

    // Full output desaturation threshold
    public static final double DESATURATION_THRESHOLD = 1.0;

    // Three drive speed modes: SLOW (also used while scoring), NORMAL (regular), FAST
    public static final double SPEED_MODE_SLOW = 0.40;
    public static final double SPEED_MODE_NORMAL = 0.75;
    public static final double SPEED_MODE_FAST = 1.00;
    public static final double SPEED_MODE_SLEW_RATE = 3.0;

    // Timed open-loop auto defaults (no encoders)
    public static final double AUTO_DRIVE_PERCENT = 0.35;
    public static final double AUTO_DRIVE_TIME_SEC = 1.5;

    // NT tunables (all .setPersistent() calls return NTEntry<Double>)
    public static final NTEntry<Double> FORWARD_SCALE = new NTDouble("Drivebase/ForwardScale", 1.0).setPersistent();
    public static final NTEntry<Double> TURN_SCALE = new NTDouble("Drivebase/TurnScale", 0.75).setPersistent();
    public static final NTEntry<Double> DEADBAND = new NTDouble("Drivebase/Deadband", 0.08).setPersistent();
    public static final NTEntry<Double> INPUT_EXPONENT = new NTDouble("Drivebase/InputExponent", 2.0).setPersistent();

    public static final NTEntry<Double> FORWARD_SLEW_RATE = new NTDouble("Drivebase/ForwardSlewRate", 3.5).setPersistent();
    public static final NTEntry<Double> TURN_SLEW_RATE = new NTDouble("Drivebase/TurnSlewRate", 5.0).setPersistent();

    // Turn-to-angle PID tunables (degrees)
    public static final NTEntry<Double> TURN_KP = new NTDouble("Drivebase/TurnPID/kP", 0.012).setPersistent();
    public static final NTEntry<Double> TURN_KI = new NTDouble("Drivebase/TurnPID/kI", 0.0).setPersistent();
    public static final NTEntry<Double> TURN_KD = new NTDouble("Drivebase/TurnPID/kD", 0.001).setPersistent();
    public static final NTEntry<Double> TURN_KS = new NTDouble("Drivebase/TurnPID/kS", 0.08).setPersistent();
    public static final NTEntry<Double> TURN_TOLERANCE_DEG = new NTDouble("Drivebase/TurnPID/ToleranceDeg", 2.0).setPersistent();
    public static final NTEntry<Double> TURN_VEL_TOLERANCE_DEG_PER_SEC = new NTDouble("Drivebase/TurnPID/VelToleranceDegPerSec", 10.0).setPersistent();
    public static final NTEntry<Double> TURN_SETTLE_LOOPS = new NTDouble("Drivebase/TurnPID/SettleLoops", 5.0).setPersistent();
    public static final NTEntry<Double> TURN_MAX_OUTPUT = new NTDouble("Drivebase/TurnPID/MaxOutput", 0.70).setPersistent();
}