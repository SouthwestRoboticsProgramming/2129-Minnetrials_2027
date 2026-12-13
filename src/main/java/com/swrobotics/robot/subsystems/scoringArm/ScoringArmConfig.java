package com.swrobotics.robot.subsystems.scoringArm;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.swrobotics.lib.net.NTDouble;
import com.swrobotics.lib.net.NTEntry;

/**
 * Single source of truth for scoring arm geometry, current limits, MotionMagic gains,
 * SCORE_COOKIE / SCORE_MILK profiles, and homing thresholds.
 */
public final class ScoringArmConfig {
    private ScoringArmConfig() {}

    // 174:1 gearbox on internal TalonFX rotor sensor (RotorToSensorRatio stays 1.0)
    public static final double kGearRatio = 174.0;
    public static final double kRotorToSensorRatio = 1.0;

    public static final InvertedValue kInverted = InvertedValue.CounterClockwise_Positive;
    public static final NeutralModeValue kNeutralMode = NeutralModeValue.Brake;

    public static final double kSupplyCurrentLimitAmps = 30.0;
    public static final double kStatorCurrentLimitAmps = 50.0;

    public static final double kForwardSoftLimitRotations = 0.35;
    public static final double kReverseSoftLimitRotations = 0.0;

    // NT tunables (all .setPersistent() calls return NTEntry<Double>)
    public static final NTEntry<Double> kStowPositionRotations = new NTDouble("ScoringArm/StowPositionRotations", 0.02).setPersistent();
    public static final NTEntry<Double> kCookieScorePositionRotations = new NTDouble("ScoringArm/Cookie/PositionRotations", 0.22).setPersistent();
    public static final NTEntry<Double> kMilkScorePositionRotations = new NTDouble("ScoringArm/Milk/PositionRotations", 0.28).setPersistent();

    // SCORE_COOKIE = regular speed; SCORE_MILK = faster tunable speed
    public static final NTEntry<Double> kCookieCruiseVelRps = new NTDouble("ScoringArm/Cookie/CruiseVelRps", 0.45).setPersistent();
    public static final NTEntry<Double> kCookieAccelRps2 = new NTDouble("ScoringArm/Cookie/AccelRps2", 1.25).setPersistent();
    public static final NTEntry<Double> kMilkCruiseVelRps = new NTDouble("ScoringArm/Milk/CruiseVelRps", 1.10).setPersistent();
    public static final NTEntry<Double> kMilkAccelRps2 = new NTDouble("ScoringArm/Milk/AccelRps2", 3.20).setPersistent();

    // Slot 0 & default MotionMagic constants
    public static final double kP = 40.0;
    public static final double kI = 0.0;
    public static final double kD = 0.5;
    public static final double kS = 0.25;
    public static final double kG = 0.0;
    public static final double kV = 20.0;
    public static final double kStowCruiseVelRps = 0.5;
    public static final double kStowAccelRps2 = 1.5;
    public static final double kMotionMagicJerkRps3 = 10.0;

    // Stall-verified homing constants
    public static final double kHomingVoltage = -1.5;
    public static final double kHomingStallCurrentAmps = 18.0;
    public static final double kHomingStallVelocityRps = 0.015;
    public static final double kHomingStallDurationSec = 0.15;
    public static final double kHomingTimeoutSec = 3.0;
    public static final double kSignalUpdateHz = 50.0;

    /**
     * Builds the single TalonFXConfiguration applied to the scoring arm motor.
     *
     * @return populated TalonFXConfiguration
     */
    public static TalonFXConfiguration buildMotorConfig() {
        TalonFXConfiguration cfg = new TalonFXConfiguration();

        cfg.MotorOutput.Inverted = kInverted;
        cfg.MotorOutput.NeutralMode = kNeutralMode;

        cfg.Feedback.SensorToMechanismRatio = kGearRatio;
        cfg.Feedback.RotorToSensorRatio = kRotorToSensorRatio;

        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimit = kSupplyCurrentLimitAmps;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.StatorCurrentLimit = kStatorCurrentLimitAmps;

        cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = kForwardSoftLimitRotations;
        cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = kReverseSoftLimitRotations;

        cfg.Slot0.kP = kP;
        cfg.Slot0.kI = kI;
        cfg.Slot0.kD = kD;
        cfg.Slot0.kS = kS;
        cfg.Slot0.kG = kG;
        cfg.Slot0.kV = kV;
        cfg.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

        cfg.MotionMagic.MotionMagicCruiseVelocity = kStowCruiseVelRps;
        cfg.MotionMagic.MotionMagicAcceleration = kStowAccelRps2;
        cfg.MotionMagic.MotionMagicJerk = kMotionMagicJerkRps3;

        return cfg;
    }
}