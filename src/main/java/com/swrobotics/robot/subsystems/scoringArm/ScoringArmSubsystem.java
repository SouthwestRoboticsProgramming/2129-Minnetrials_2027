package com.swrobotics.robot.subsystems.scoringArm;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.swrobotics.robot.config.IOAllocation;
import com.swrobotics.robot.config.RobotConstants;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

/**
 * Scoring arm subsystem controlled by a Phoenix 6 TalonFX using MotionMagic.
 * States: HOMING, STOWING, SCORE_COOKIE (regular speed), SCORE_MILK (fast tunable speed).
 */
public class ScoringArmSubsystem extends SubsystemBase {
    public enum State {
        HOMING,
        STOWING,
        SCORE_COOKIE,
        SCORE_MILK
    }

    private final TalonFX motor =
            new TalonFX(IOAllocation.kScoringArmMotor, RobotConstants.kRioCANBus);

    private final StatusSignal<Angle> positionSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Voltage> appliedVoltsSignal;
    private final StatusSignal<Current> supplyCurrentSignal;
    private final StatusSignal<Current> statorCurrentSignal;
    private final StatusSignal<Temperature> tempSignal;
    private final StatusSignal<Integer> faultFieldSignal;

    private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0.0);
    private final VoltageOut homingRequest = new VoltageOut(ScoringArmConfig.kHomingVoltage);
    private final NeutralOut neutralRequest = new NeutralOut();

    private final Timer homingTimer = new Timer();
    private final Timer stallTimer = new Timer();

    private State state = State.STOWING;
    private double targetPositionRotations = 0.0;
    private double lastCruiseVelRps = -1.0;
    private double lastAccelRps2 = -1.0;
    private boolean isHomed = false;
    private boolean homingFault = false;

    public ScoringArmSubsystem() {
        motor.getConfigurator().apply(ScoringArmConfig.buildMotorConfig());

        positionSignal = motor.getPosition();
        velocitySignal = motor.getVelocity();
        appliedVoltsSignal = motor.getMotorVoltage();
        supplyCurrentSignal = motor.getSupplyCurrent();
        statorCurrentSignal = motor.getStatorCurrent();
        tempSignal = motor.getDeviceTemp();
        faultFieldSignal = motor.getFaultField();

        BaseStatusSignal.setUpdateFrequencyForAll(
                ScoringArmConfig.kSignalUpdateHz,
                positionSignal,
                velocitySignal,
                appliedVoltsSignal,
                supplyCurrentSignal,
                statorCurrentSignal,
                tempSignal,
                faultFieldSignal);
        motor.optimizeBusUtilization();
    }

    @Override
    public void periodic() {
        BaseStatusSignal.refreshAll(
                positionSignal,
                velocitySignal,
                appliedVoltsSignal,
                supplyCurrentSignal,
                statorCurrentSignal,
                tempSignal,
                faultFieldSignal);

        switch (state) {
            case HOMING -> runHoming();
            case STOWING -> {
                targetPositionRotations = ScoringArmConfig.kStowPositionRotations.get();
                moveToTarget(
                        ScoringArmConfig.kStowCruiseVelRps, ScoringArmConfig.kStowAccelRps2);
            }
            case SCORE_COOKIE -> {
                targetPositionRotations = ScoringArmConfig.kCookieScorePositionRotations.get();
                moveToTarget(
                        ScoringArmConfig.kCookieCruiseVelRps.get(),
                        ScoringArmConfig.kCookieAccelRps2.get());
            }
            case SCORE_MILK -> {
                targetPositionRotations = ScoringArmConfig.kMilkScorePositionRotations.get();
                moveToTarget(
                        ScoringArmConfig.kMilkCruiseVelRps.get(),
                        ScoringArmConfig.kMilkAccelRps2.get());
            }
        }

        logTelemetry();
    }

    private void moveToTarget(double cruiseVelRps, double accelRps2) {
        if (homingFault) {
            motor.setControl(neutralRequest);
            return;
        }

        double vel = Math.max(0.05, cruiseVelRps);
        double accel = Math.max(0.10, accelRps2);
        if (Math.abs(vel - lastCruiseVelRps) > 1e-4 || Math.abs(accel - lastAccelRps2) > 1e-4) {
            MotionMagicConfigs mm = new MotionMagicConfigs();
            mm.MotionMagicCruiseVelocity = vel;
            mm.MotionMagicAcceleration = accel;
            mm.MotionMagicJerk = ScoringArmConfig.kMotionMagicJerkRps3;
            motor.getConfigurator().apply(mm);
            lastCruiseVelRps = vel;
            lastAccelRps2 = accel;
        }

        motor.setControl(motionMagicRequest.withPosition(targetPositionRotations));
    }

    private void runHoming() {
        motor.setControl(homingRequest.withIgnoreSoftwareLimits(true));

        boolean stalledNow =
                Math.abs(statorCurrentSignal.getValueAsDouble())
                                >= ScoringArmConfig.kHomingStallCurrentAmps
                        && Math.abs(velocitySignal.getValueAsDouble())
                                <= ScoringArmConfig.kHomingStallVelocityRps;

        if (stalledNow) {
            if (!stallTimer.isRunning()) {
                stallTimer.restart();
            }
        } else {
            stallTimer.stop();
            stallTimer.reset();
        }

        // Zero encoder ONLY on a sustained stall
        if (stallTimer.hasElapsed(ScoringArmConfig.kHomingStallDurationSec)) {
            motor.setPosition(0.0);
            motor.setControl(neutralRequest);
            isHomed = true;
            homingFault = false;
            homingTimer.stop();
            stallTimer.stop();
            setState(State.STOWING);
            return;
        }

        // Timeout is a fault only; stop motor without zeroing
        if (homingTimer.hasElapsed(ScoringArmConfig.kHomingTimeoutSec)) {
            motor.setControl(neutralRequest);
            homingFault = true;
            homingTimer.stop();
            stallTimer.stop();
            state = State.STOWING;
        }
    }

    private void logTelemetry() {
        Command active = getCurrentCommand();
        Logger.recordOutput("Arm/ActiveCommand", active != null ? active.getName() : "None");
        Logger.recordOutput("Arm/State", state.name());
        Logger.recordOutput("Arm/IsScoring", isScoringState());
        Logger.recordOutput("Arm/IsHomed", isHomed);
        Logger.recordOutput("Arm/HomingFault", homingFault);
        Logger.recordOutput("Arm/TargetPositionRotations", targetPositionRotations);

        Logger.recordOutput("Arm/Motor/PositionRotations", positionSignal.getValueAsDouble());
        Logger.recordOutput("Arm/Motor/VelocityRPS", velocitySignal.getValueAsDouble());
        Logger.recordOutput("Arm/Motor/AppliedVolts", appliedVoltsSignal.getValueAsDouble());
        Logger.recordOutput("Arm/Motor/SupplyCurrentAmps", supplyCurrentSignal.getValueAsDouble());
        Logger.recordOutput("Arm/Motor/StatorCurrentAmps", statorCurrentSignal.getValueAsDouble());
        Logger.recordOutput("Arm/Motor/TempCelsius", tempSignal.getValueAsDouble());
        Logger.recordOutput("Arm/Motor/FaultsBitfield", faultFieldSignal.getValue());
        Logger.recordOutput("Arm/Motor/HasFaults", faultFieldSignal.getValue() != 0);
        Logger.recordOutput("Arm/Motor/Connected", positionSignal.getStatus().isOK());
    }

    public boolean isScoringState() {
        return state == State.SCORE_COOKIE || state == State.SCORE_MILK;
    }

    public void setState(State newState) {
        if (newState == State.HOMING) {
            homingFault = false;
            homingTimer.restart();
            stallTimer.stop();
            stallTimer.reset();
        }
        this.state = newState;
    }

    public State getState() {
        return state;
    }

    public Command commandSetState(State targetState) {
        return Commands.startEnd(
                        () -> setState(targetState),
                        () -> {
                            if (state != State.HOMING) {
                                setState(State.STOWING);
                            }
                        },
                        this)
                .withName("ArmHold_" + targetState.name());
    }

    public Command commandHome() {
        return Commands.runOnce(() -> setState(State.HOMING), this)
                .andThen(Commands.waitUntil(() -> state != State.HOMING))
                .withName("ArmHome");
    }
}