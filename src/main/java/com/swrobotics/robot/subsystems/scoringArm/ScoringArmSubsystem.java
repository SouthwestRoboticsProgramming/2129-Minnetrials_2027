package com.swrobotics.robot.subsystems.scoringArm;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import com.swrobotics.lib.net.NTDouble;
import com.swrobotics.lib.net.NTEntry;
import com.swrobotics.robot.config.IOAllocation;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import org.littletonrobotics.junction.Logger;

public class ScoringArmSubsystem extends SubsystemBase {

    public enum State {
        SCORE_MILK,
        SCORE_COOKIE_LOW,
        SCORE_COOKIE_HIGH,
        STOWING,
        HOMING
    }

    private static final InvertedValue kMotorInverted = InvertedValue.Clockwise_Positive;
    private static final NeutralModeValue kDisabledNeutralMode = NeutralModeValue.Coast;
    private static final double kGearReduction = 174.0; // Motor rotations per 1 arm rotation

    private static final double kHomingVoltage = -2.5;
    private static final double kHomingStallCurrentAmps = 20.0;
    private static final double kHomingInrushBypassSeconds = 0.35;
    private static final double kHomingTimeoutSeconds = 1.0;

    private final NTEntry<Double> scoreMilkRotations =
            new NTDouble("ScoringArm/ScoreMilkRotations", 20.0).setPersistent();
    private final NTEntry<Double> scoreCookieLowRotations =
            new NTDouble("ScoringArm/ScoreCookieRotations", 15.0).setPersistent();
    private final NTEntry<Double> scoreCookieHighRotations =
            new NTDouble("ScoringArm/ScoreCookieHighRotations", 30.0).setPersistent();
    private final NTEntry<Double> stowRotations =
            new NTDouble("ScoringArm/StowRotations", 0.0).setPersistent();
    private final NTEntry<Double> positionToleranceRotations =
            new NTDouble("ScoringArm/PositionToleranceRotations", 2.0).setPersistent();

    private final TalonFX scoringArmMotor;
    private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0.0);
    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final Timer homingTimer = new Timer();

    private State targetState = State.STOWING;
    private boolean wasEnabled = false;

    public ScoringArmSubsystem() {
        scoringArmMotor = new TalonFX(IOAllocation.kScoringArmMotor);

        TalonFXConfiguration config = new TalonFXConfiguration();

        config.MotorOutput.Inverted = kMotorInverted;
        config.MotorOutput.NeutralMode = kDisabledNeutralMode;

        config.CurrentLimits.SupplyCurrentLimit = 40.0;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = 80.0;
        config.CurrentLimits.StatorCurrentLimitEnable = true;

        // Smooth Motion Magic gains (kI = 0 prevents windup/oscillation)
        config.Slot0.kS = 0.25;
        config.Slot0.kV = 0.12;
        config.Slot0.kP = 1.6;
        config.Slot0.kI = 0.0;
        config.Slot0.kD = 0.15;

        // Gentler S-curve profile in motor rotations/sec
        config.MotionMagic.MotionMagicCruiseVelocity = 35.0;
        config.MotionMagic.MotionMagicAcceleration = 60.0;
        config.MotionMagic.MotionMagicJerk = 200.0;

        // Keep positions in motor rotations so existing setpoints (10, 15) stay valid
        config.Feedback.SensorToMechanismRatio = 1.0;
        config.Feedback.RotorToSensorRatio = kGearReduction;

        scoringArmMotor.getConfigurator().apply(config);
    }

    @Override
    public void periodic() {
        boolean isEnabled = DriverStation.isEnabled();

        if (isEnabled != wasEnabled) {
            wasEnabled = isEnabled;
            scoringArmMotor.setNeutralMode(isEnabled ? NeutralModeValue.Brake : NeutralModeValue.Coast);

            // Start the homing timer only once the robot is actually enabled
            if (isEnabled && targetState == State.HOMING) {
                homingTimer.restart();
            }
        }

        double targetPositionRotations = stowRotations.get();

        switch (targetState) {
            case SCORE_MILK:
                targetPositionRotations = 15;
                scoringArmMotor.setControl(motionMagicRequest.withPosition(targetPositionRotations));
                break;

            case SCORE_COOKIE_LOW:
                targetPositionRotations = 10;
                scoringArmMotor.setControl(motionMagicRequest.withPosition(targetPositionRotations));
                break;

            case SCORE_COOKIE_HIGH:
                targetPositionRotations = 25;
                scoringArmMotor.setControl(motionMagicRequest.withPosition(targetPositionRotations));
                break;

            case STOWING:
                targetPositionRotations = 0;
                scoringArmMotor.setControl(motionMagicRequest.withPosition(targetPositionRotations));
                break;

            case HOMING:
                targetPositionRotations = 0.0;
                if (isEnabled) {
                    scoringArmMotor.setControl(voltageRequest.withOutput(kHomingVoltage));

                    double current = scoringArmMotor.getStatorCurrent().getValueAsDouble();
                    boolean bypassedInrush = homingTimer.hasElapsed(kHomingInrushBypassSeconds);
                    boolean isStalled = current > kHomingStallCurrentAmps;
                    boolean timedOut = homingTimer.hasElapsed(kHomingTimeoutSeconds);

                    if ((bypassedInrush && isStalled) || timedOut) {
                        scoringArmMotor.setPosition(-2.0);
                        targetState = State.STOWING;
                        scoringArmMotor.setControl(motionMagicRequest.withPosition(0.5));
                    }
                }
                break;
        }

        double actualPositionRotations = scoringArmMotor.getPosition().getValueAsDouble();
        double actualVelocityRps = scoringArmMotor.getVelocity().getValueAsDouble();
        double statorCurrentAmps = scoringArmMotor.getStatorCurrent().getValueAsDouble();
        double motorVoltage = scoringArmMotor.getMotorVoltage().getValueAsDouble();
        double tempCelsius = scoringArmMotor.getDeviceTemp().getValueAsDouble();
        boolean atTarget = targetState != State.HOMING
                && Math.abs(targetPositionRotations - actualPositionRotations) <= positionToleranceRotations.get();

        // AdvantageKit logging
        Logger.recordOutput("ScoringArm/State", targetState.name());
        Logger.recordOutput("ScoringArm/TargetPositionRotations", targetPositionRotations);
        Logger.recordOutput("ScoringArm/ActualPositionRotations", actualPositionRotations);
        Logger.recordOutput("ScoringArm/AtTarget", atTarget);
        Logger.recordOutput("ScoringArm/VelocityRPS", actualVelocityRps);
        Logger.recordOutput("ScoringArm/StatorCurrentAmps", statorCurrentAmps);
        Logger.recordOutput("ScoringArm/MotorVoltage", motorVoltage);
        Logger.recordOutput("ScoringArm/TemperatureCelsius", tempCelsius);

        // SmartDashboard logging
        SmartDashboard.putString("Arm/State", targetState.name());
        SmartDashboard.putBoolean("Arm/IsScoring", isScoring());
        SmartDashboard.putNumber("Arm/TargetPositionRot", targetPositionRotations);
        SmartDashboard.putNumber("Arm/ActualPositionRot", actualPositionRotations);
        SmartDashboard.putBoolean("Arm/AtTarget", atTarget);
        SmartDashboard.putNumber("Arm/VelocityRPS", actualVelocityRps);
        SmartDashboard.putNumber("Arm/StatorCurrentAmps", statorCurrentAmps);
        SmartDashboard.putNumber("Arm/MotorVoltage", motorVoltage);
        SmartDashboard.putNumber("Arm/TempCelsius", tempCelsius);
    }

    public boolean isScoring() {
        return targetState == State.SCORE_MILK || targetState == State.SCORE_COOKIE_HIGH || targetState == State.SCORE_COOKIE_LOW;
    }

    public void setTargetState(State state) {
        if (state == State.HOMING) {
            homingTimer.restart();
        }
        targetState = state;
    }

    // Hold-to-run command: returns to STOWING when released
    public Command commandHoldState(State state) {
        return Commands.startEnd(
                () -> setTargetState(state),
                () -> {
                    if (targetState == state) {
                        setTargetState(State.STOWING);
                    }
                },
                this
        ).withName("Arm Hold " + state.name());
    }

    // One-shot command for STOWING or re-triggering HOMING
    public Command commandSetState(State state) {
        return Commands.runOnce(() -> setTargetState(state), this)
                .withName("Arm " + state.name());
    }
}