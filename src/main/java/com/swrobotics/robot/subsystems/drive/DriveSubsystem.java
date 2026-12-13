package com.swrobotics.robot.subsystems.drive;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.logging.Logger;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.SupplyCurrentLimitConfiguration;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;

import com.swrobotics.lib.net.NTDouble;
import com.swrobotics.lib.net.NTEntry;
import com.swrobotics.robot.config.IOAllocation;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveSubsystem extends SubsystemBase {

    public enum DriveMode {
        NORMAL,
        FAST,
        SLOW
    }

    private static final double kOpenLoopRampSeconds = 0.15;
    private static final double kForwardSlewRate = 2.5; // percent output per second
    private static final double kTurnSlewRate = 3.5;    // percent output per second

    private final NTEntry<Double> normalForwardScale;
    private final NTEntry<Double> normalTurnScale;
    private final NTEntry<Double> fastForwardScale;
    private final NTEntry<Double> fastTurnScale;
    private final NTEntry<Double> slowForwardScale;
    private final NTEntry<Double> slowTurnScale;

    private final TalonSRX leftMotor1;
    private final TalonSRX leftMotor2;
    private final TalonSRX rightMotor1;
    private final TalonSRX rightMotor2;

    private final SlewRateLimiter forwardLimiter = new SlewRateLimiter(kForwardSlewRate);
    private final SlewRateLimiter turnLimiter = new SlewRateLimiter(kTurnSlewRate);

    private DriveMode currentMode = DriveMode.NORMAL;
    private double lastForwardCmd = 0.0;
    private double lastTurnCmd = 0.0;
    private double lastLeftOutput = 0.0;
    private double lastRightOutput = 0.0;

    public DriveSubsystem() {
        normalForwardScale = new NTDouble("Drivebase/NormalForwardScale", 0.6).setPersistent();
        normalTurnScale = new NTDouble("Drivebase/NormalTurnScale", 0.5).setPersistent();
        fastForwardScale = new NTDouble("Drivebase/FastForwardScale", 0.80).setPersistent();
        fastTurnScale = new NTDouble("Drivebase/FastTurnScale", 0.65).setPersistent();
        slowForwardScale = new NTDouble("Drivebase/SlowForwardScale", 0.3).setPersistent();
        slowTurnScale = new NTDouble("Drivebase/SlowTurnScale", 0.3).setPersistent();

        leftMotor1 = new TalonSRX(IOAllocation.kTLDriveMotor);
        leftMotor2 = new TalonSRX(IOAllocation.kBLDriveMotor);
        rightMotor1 = new TalonSRX(IOAllocation.kTRDriveMotor);
        rightMotor2 = new TalonSRX(IOAllocation.kBRDriveMotor);

        configureMotors();
    }

    private void configureMotors() {
        // TalonSRX supports supply current limits: Enable, Continuous (A), Peak Threshold (A), Peak Duration (s)
        SupplyCurrentLimitConfiguration supplyLimit = new SupplyCurrentLimitConfiguration(true, 40, 60, 0.1);

        TalonSRX[] motors = { leftMotor1, leftMotor2, rightMotor1, rightMotor2 };
        for (TalonSRX motor : motors) {
            motor.configSupplyCurrentLimit(supplyLimit);
            motor.configOpenloopRamp(kOpenLoopRampSeconds);
            motor.setNeutralMode(NeutralMode.Brake);
        }
    }

    public Command arcadeDrive(
            DoubleSupplier forwardSupplier,
            DoubleSupplier turnSupplier,
            BooleanSupplier fastModeSupplier,
            BooleanSupplier slowModeSupplier) {
        return Commands.run(() -> {
            double rawForward = forwardSupplier.getAsDouble();
            double rawTurn = turnSupplier.getAsDouble();

            // Square inputs while keeping sign for finer low-speed control
            double shapedForward = Math.copySign(rawForward * rawForward, rawForward);
            double shapedTurn = Math.copySign(rawTurn * rawTurn, rawTurn);

            double fScale;
            double tScale;

            // Slow mode (while scoring) always takes priority over fast mode
            if (slowModeSupplier.getAsBoolean()) {
                currentMode = DriveMode.SLOW;
                fScale = slowForwardScale.get();
                tScale = slowTurnScale.get();
            } else if (fastModeSupplier.getAsBoolean()) {
                currentMode = DriveMode.FAST;
                fScale = fastForwardScale.get();
                tScale = fastTurnScale.get();
            } else {
                currentMode = DriveMode.NORMAL;
                fScale = normalForwardScale.get();
                tScale = normalTurnScale.get();
            }

            double smoothForward = forwardLimiter.calculate(shapedForward * fScale);
            double smoothTurn = turnLimiter.calculate(shapedTurn * tScale);

            setDriveOutputs(smoothForward, smoothTurn);
        }, this).withName("Arcade Drive");
    }

    // Open-loop timed drive command for autonomous
    public Command driveTimed(double forwardSpeed, double turnSpeed, double durationSeconds) {
        return Commands.run(() -> {
                    currentMode = DriveMode.NORMAL;
                    double smoothForward = forwardLimiter.calculate(forwardSpeed);
                    double smoothTurn = turnLimiter.calculate(turnSpeed);
                    setDriveOutputs(smoothForward, smoothTurn);
                }, this)
                .withTimeout(durationSeconds)
                .finallyDo(interrupted -> stop())
                .withName("Drive Timed");
    }

    public Command stopCommand() {
        return Commands.runOnce(this::stop, this).withName("Drive Stop");
    }

    public void stop() {
        forwardLimiter.reset(0.0);
        turnLimiter.reset(0.0);
        lastForwardCmd = 0.0;
        lastTurnCmd = 0.0;
        lastLeftOutput = 0.0;
        lastRightOutput = 0.0;

        leftMotor1.set(ControlMode.PercentOutput, 0.0);
        leftMotor2.set(ControlMode.PercentOutput, 0.0);
        rightMotor1.set(ControlMode.PercentOutput, 0.0);
        rightMotor2.set(ControlMode.PercentOutput, 0.0);
    }

    private void setDriveOutputs(double forward, double turn) {
        lastForwardCmd = forward;
        lastTurnCmd = turn;

        double leftWheels = forward + turn;
        double rightWheels = -forward + turn;

        // Only scale down if either side exceeds 100% output
        double maxOutput = Math.max(Math.abs(leftWheels), Math.abs(rightWheels));
        if (maxOutput > 1.0) {
            leftWheels /= maxOutput;
            rightWheels /= maxOutput;
        }

        lastLeftOutput = leftWheels;
        lastRightOutput = rightWheels;

        leftMotor1.set(ControlMode.PercentOutput, leftWheels);
        leftMotor2.set(ControlMode.PercentOutput, leftWheels);
        rightMotor1.set(ControlMode.PercentOutput, rightWheels);
        rightMotor2.set(ControlMode.PercentOutput, rightWheels);
    }

    @Override
    public void periodic() {
        double leftCurrent = leftMotor1.getSupplyCurrent() + leftMotor2.getSupplyCurrent();
        double rightCurrent = rightMotor1.getSupplyCurrent() + rightMotor2.getSupplyCurrent();

        SmartDashboard.putString("Drive/Mode", currentMode.name());
        SmartDashboard.putNumber("Drive/ForwardCmd", lastForwardCmd);
        SmartDashboard.putNumber("Drive/TurnCmd", lastTurnCmd);
        SmartDashboard.putNumber("Drive/LeftOutput", lastLeftOutput);
        SmartDashboard.putNumber("Drive/RightOutput", lastRightOutput);
        SmartDashboard.putNumber("Drive/LeftCurrentAmps", leftCurrent);
        SmartDashboard.putNumber("Drive/RightCurrentAmps", rightCurrent);

        Logger.getLogger(DriveSubsystem.class.getName()).fine(String.format(
                "Drive Periodic: Mode=%s, ForwardCmd=%.3f, TurnCmd=%.3f, LeftOutput=%.3f, RightOutput=%.3f, LeftCurrent=%.2fA, RightCurrent=%.2fA",
                currentMode.name(), lastForwardCmd, lastTurnCmd, lastLeftOutput, lastRightOutput, leftCurrent,
                rightCurrent));
    }
}