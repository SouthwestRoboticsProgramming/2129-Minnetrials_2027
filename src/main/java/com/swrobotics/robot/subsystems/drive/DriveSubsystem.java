package com.swrobotics.robot.subsystems.drive;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.Faults;
import com.ctre.phoenix.motorcontrol.InvertType;
import com.ctre.phoenix.motorcontrol.SupplyCurrentLimitConfiguration;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.swrobotics.robot.config.IOAllocation;
import com.swrobotics.robot.config.RobotConstants;
import com.swrobotics.robot.logging.FieldView;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Simple tank drivetrain using 4x Phoenix 5 TalonSRX controllers (no encoders)
 * and a Phoenix 6 Pigeon 2 IMU.
 *
 * Sign convention:
 * - Pigeon 2 yaw is CCW positive.
 * - Positive forward drives both sides forward (right inversion handled in SRX config).
 * - Positive turn rotates CCW: left = forward - turn, right = forward + turn.
 */
public class DriveSubsystem extends SubsystemBase {
    public enum SpeedMode {
        SLOW(DriveConfig.SPEED_MODE_SLOW),
        NORMAL(DriveConfig.SPEED_MODE_NORMAL),
        FAST(DriveConfig.SPEED_MODE_FAST);

        public final double multiplier;

        SpeedMode(double multiplier) {
            this.multiplier = multiplier;
        }
    }

    private final TalonSRX leftLeader = new TalonSRX(IOAllocation.kDriveTL);
    private final TalonSRX rightLeader = new TalonSRX(IOAllocation.kDriveTR);
    private final TalonSRX leftFollower = new TalonSRX(IOAllocation.kDriveBL);
    private final TalonSRX rightFollower = new TalonSRX(IOAllocation.kDriveBR);
    private final Faults faultsBuffer = new Faults();

    private final Pigeon2 pigeon = new Pigeon2(IOAllocation.kPigeon2, RobotConstants.kRioCANBus);
    private final StatusSignal<Angle> yawSignal;
    private final StatusSignal<Angle> pitchSignal;
    private final StatusSignal<Angle> rollSignal;
    private final StatusSignal<AngularVelocity> yawRateSignal;

    private Pose2d currentPose = new Pose2d();

    private SlewRateLimiter forwardLimiter =
            new SlewRateLimiter(DriveConfig.FORWARD_SLEW_RATE.get());
    private SlewRateLimiter turnLimiter =
            new SlewRateLimiter(DriveConfig.TURN_SLEW_RATE.get());
    private double lastForwardRate = DriveConfig.FORWARD_SLEW_RATE.get();
    private double lastTurnRate = DriveConfig.TURN_SLEW_RATE.get();

    private final SlewRateLimiter speedMultiplierLimiter =
            new SlewRateLimiter(DriveConfig.SPEED_MODE_SLEW_RATE);
    private SpeedMode preferredSpeedMode = SpeedMode.NORMAL;
    private boolean scoringSlowMode = false;
    private double activeSpeedMultiplier = SpeedMode.NORMAL.multiplier;

    private final PIDController turnController =
            new PIDController(
                    DriveConfig.TURN_KP.get(),
                    DriveConfig.TURN_KI.get(),
                    DriveConfig.TURN_KD.get());

    private double lastLeftOutput = 0.0;
    private double lastRightOutput = 0.0;

    public DriveSubsystem() {
        configureSRX(leftLeader, DriveConfig.LEFT_INVERTED);
        configureSRX(leftFollower, false);
        leftFollower.follow(leftLeader);
        leftFollower.setInverted(InvertType.FollowMaster);

        configureSRX(rightLeader, DriveConfig.RIGHT_INVERTED);
        configureSRX(rightFollower, false);
        rightFollower.follow(rightLeader);
        rightFollower.setInverted(InvertType.FollowMaster);

        Pigeon2Configuration pigeonCfg = new Pigeon2Configuration();
        pigeonCfg.MountPose =
                new MountPoseConfigs()
                        .withMountPoseYaw(DriveConfig.PIGEON_MOUNT_YAW_DEG)
                        .withMountPosePitch(DriveConfig.PIGEON_MOUNT_PITCH_DEG)
                        .withMountPoseRoll(DriveConfig.PIGEON_MOUNT_ROLL_DEG);
        pigeon.getConfigurator().apply(pigeonCfg);

        yawSignal = pigeon.getYaw();
        pitchSignal = pigeon.getPitch();
        rollSignal = pigeon.getRoll();
        yawRateSignal = pigeon.getAngularVelocityZWorld();

        BaseStatusSignal.setUpdateFrequencyForAll(
                DriveConfig.PIGEON_UPDATE_HZ, yawSignal, pitchSignal, rollSignal, yawRateSignal);
        pigeon.optimizeBusUtilization();
        BaseStatusSignal.refreshAll(yawSignal, pitchSignal, rollSignal, yawRateSignal);

        turnController.enableContinuousInput(-180.0, 180.0);
        speedMultiplierLimiter.reset(SpeedMode.NORMAL.multiplier);
    }

    private void configureSRX(TalonSRX motor, boolean inverted) {
        motor.configFactoryDefault(30);
        motor.configSupplyCurrentLimit(
                new SupplyCurrentLimitConfiguration(
                        true,
                        DriveConfig.SUPPLY_CURRENT_LIMIT_AMPS,
                        DriveConfig.SUPPLY_PEAK_THRESHOLD_AMPS,
                        DriveConfig.SUPPLY_PEAK_DURATION_SEC),
                30);
        motor.setNeutralMode(DriveConfig.NEUTRAL_MODE);
        motor.configVoltageCompSaturation(DriveConfig.VOLTAGE_COMP_VOLTS, 30);
        motor.enableVoltageCompensation(true);
        motor.configOpenloopRamp(DriveConfig.OPEN_LOOP_RAMP_SEC, 30);
        motor.setInverted(inverted);
    }

    @Override
    public void periodic() {
        BaseStatusSignal.refreshAll(yawSignal, pitchSignal, rollSignal, yawRateSignal);

        SpeedMode effectiveMode = scoringSlowMode ? SpeedMode.SLOW : preferredSpeedMode;
        activeSpeedMultiplier = speedMultiplierLimiter.calculate(effectiveMode.multiplier);

        Rotation2d heading = getHeading();
        currentPose = new Pose2d(currentPose.getTranslation(), heading);
        FieldView.publishRobotPose(currentPose);
        Logger.recordOutput(
                "Drive/ChassisSpeeds",
                new ChassisSpeeds(0.0, 0.0, Math.toRadians(getAngularVelocityZDegPerSec())));

        logTelemetry(effectiveMode);
    }

    private void logTelemetry(SpeedMode effectiveMode) {
        Command active = getCurrentCommand();
        Logger.recordOutput("Drive/ActiveCommand", active != null ? active.getName() : "None");
        Logger.recordOutput("Drive/SpeedMode", effectiveMode.name());
        Logger.recordOutput("Drive/ScoringSlowMode", scoringSlowMode);
        Logger.recordOutput("Drive/SpeedMultiplier", activeSpeedMultiplier);
        Logger.recordOutput("Drive/Output/LeftPercent", lastLeftOutput);
        Logger.recordOutput("Drive/Output/RightPercent", lastRightOutput);

        logSRX("Drive/Motors/TL", leftLeader);
        logSRX("Drive/Motors/TR", rightLeader);
        logSRX("Drive/Motors/BL", leftFollower);
        logSRX("Drive/Motors/BR", rightFollower);

        Logger.recordOutput("Gyro/YawDeg", yawSignal.getValueAsDouble());
        Logger.recordOutput("Gyro/PitchDeg", pitchSignal.getValueAsDouble());
        Logger.recordOutput("Gyro/RollDeg", rollSignal.getValueAsDouble());
        Logger.recordOutput("Gyro/AngularVelocityZDegPerSec", yawRateSignal.getValueAsDouble());
        Logger.recordOutput("Gyro/Connected", yawSignal.getStatus().isOK());
    }

    private void logSRX(String prefix, TalonSRX motor) {
        motor.getFaults(faultsBuffer);
        Logger.recordOutput(prefix + "/PercentOutput", motor.getMotorOutputPercent());
        Logger.recordOutput(prefix + "/BusVolts", motor.getBusVoltage());
        Logger.recordOutput(prefix + "/MotorOutputVolts", motor.getMotorOutputVoltage());
        Logger.recordOutput(prefix + "/SupplyCurrentAmps", motor.getSupplyCurrent());
        Logger.recordOutput(prefix + "/TempCelsius", motor.getTemperature());
        Logger.recordOutput(prefix + "/FaultsBitfield", faultsBuffer.toBitfield());
        Logger.recordOutput(prefix + "/HasFaults", faultsBuffer.hasAnyFault());
    }

    /**
     * Teleop arcade drive with rescaled deadband, power curve, slew rate limiting, and speed modes.
     *
     * @param forwardSupplier raw forward input (-1..1, positive forward)
     * @param turnSupplier raw turn input (-1..1, positive CCW)
     * @return default drive command
     */
    public Command arcadeDrive(DoubleSupplier forwardSupplier, DoubleSupplier turnSupplier) {
        return Commands.runOnce(this::resetLimiters, this)
                .andThen(
                        Commands.run(
                                () -> {
                                    updateSlewLimitersIfChanged();

                                    double rawFwd = forwardSupplier.getAsDouble();
                                    double rawTurn = turnSupplier.getAsDouble();

                                    double shapedFwd = shapeInput(rawFwd);
                                    double shapedTurn = shapeInput(rawTurn);

                                    double limitedFwd = forwardLimiter.calculate(shapedFwd);
                                    double limitedTurn = turnLimiter.calculate(shapedTurn);

                                    Logger.recordOutput("Drive/Input/RawForward", rawFwd);
                                    Logger.recordOutput("Drive/Input/RawTurn", rawTurn);
                                    Logger.recordOutput("Drive/Input/ShapedForward", shapedFwd);
                                    Logger.recordOutput("Drive/Input/ShapedTurn", shapedTurn);
                                    Logger.recordOutput("Drive/Input/LimitedForward", limitedFwd);
                                    Logger.recordOutput("Drive/Input/LimitedTurn", limitedTurn);

                                    double forward =
                                            limitedFwd
                                                    * DriveConfig.FORWARD_SCALE.get()
                                                    * activeSpeedMultiplier;
                                    double turn =
                                            limitedTurn
                                                    * DriveConfig.TURN_SCALE.get()
                                                    * activeSpeedMultiplier;

                                    setDriveOutputs(forward, turn);
                                },
                                this))
                .finallyDo(this::stop)
                .withName("ArcadeDrive");
    }

    /**
     * Turns in place to a fixed field-absolute angle.
     *
     * @param target target heading (CCW positive)
     * @return turn-to-angle command
     */
    public Command turnToAngle(Rotation2d target) {
        return turnToAngle(() -> target)
                .withName("TurnToAngle_" + Math.round(target.getDegrees()) + "deg");
    }

    /**
     * Turns in place to a supplied field-absolute angle.
     *
     * @param targetSupplier target heading supplier (CCW positive)
     * @return turn-to-angle command
     */
    public Command turnToAngle(Supplier<Rotation2d> targetSupplier) {
        AtomicInteger settledLoops = new AtomicInteger(0);

        return Commands.runOnce(
                        () -> {
                            turnController.reset();
                            settledLoops.set(0);
                        },
                        this)
                .andThen(
                        Commands.run(
                                        () -> {
                                            double turnOut =
                                                    calculateTurnOutput(
                                                            targetSupplier.get(), settledLoops);
                                            setDriveOutputs(0.0, turnOut);
                                        },
                                        this)
                                .until(
                                        () ->
                                                settledLoops.get()
                                                        >= Math.max(
                                                                1,
                                                                (int)
                                                                        Math.round(
                                                                                DriveConfig
                                                                                        .TURN_SETTLE_LOOPS
                                                                                        .get()))))
                .finallyDo(this::stop)
                .withName("TurnToAngle");
    }

    /**
     * Lets the driver control forward speed while PID holds the target heading.
     *
     * @param forwardSupplier raw forward input (-1..1)
     * @param targetSupplier desired heading supplier (CCW positive)
     * @return heading-hold drive command
     */
    public Command turnToAngleWhileDriving(
            DoubleSupplier forwardSupplier, Supplier<Rotation2d> targetSupplier) {
        AtomicInteger settledLoops = new AtomicInteger(0);

        return Commands.runOnce(
                        () -> {
                            resetLimiters();
                            turnController.reset();
                            settledLoops.set(0);
                        },
                        this)
                .andThen(
                        Commands.run(
                                () -> {
                                    updateSlewLimitersIfChanged();
                                    double limitedFwd =
                                            forwardLimiter.calculate(
                                                    shapeInput(forwardSupplier.getAsDouble()));
                                    double forward =
                                            limitedFwd
                                                    * DriveConfig.FORWARD_SCALE.get()
                                                    * activeSpeedMultiplier;
                                    double turnOut =
                                            calculateTurnOutput(targetSupplier.get(), settledLoops);
                                    setDriveOutputs(forward, turnOut);
                                },
                                this))
                .finallyDo(this::stop)
                .withName("TurnToAngleWhileDriving");
    }

    public Command setSpeedModeCommand(SpeedMode mode) {
        return Commands.runOnce(() -> setSpeedMode(mode))
                .ignoringDisable(true)
                .withName("SetSpeedMode_" + mode.name());
    }

    public Command zeroGyroCommand() {
        return Commands.runOnce(this::zeroGyro).ignoringDisable(true).withName("ZeroGyro");
    }

    public void setSpeedMode(SpeedMode mode) {
        this.preferredSpeedMode = mode;
    }

    public void setScoringSlowMode(boolean active) {
        this.scoringSlowMode = active;
    }

    public void zeroGyro() {
        pigeon.setYaw(0.0);
        currentPose = new Pose2d(currentPose.getTranslation(), new Rotation2d());
    }

    public void resetLimiters() {
        forwardLimiter.reset(0.0);
        turnLimiter.reset(0.0);
    }

    public void setRawDriveOutputs(double forward, double turn) {
        setDriveOutputs(forward, turn);
    }

    public void stop() {
        setDriveOutputs(0.0, 0.0);
    }

    public Rotation2d getHeading() {
        return Rotation2d.fromDegrees(yawSignal.getValueAsDouble());
    }

    public double getAngularVelocityZDegPerSec() {
        return yawRateSignal.getValueAsDouble();
    }

    public Pose2d getPose() {
        return currentPose;
    }

    private void setDriveOutputs(double forward, double turn) {
        double left = forward - turn;
        double right = forward + turn;

        double maxMag = Math.max(Math.abs(left), Math.abs(right));
        if (maxMag > DriveConfig.DESATURATION_THRESHOLD) {
            double scale = DriveConfig.DESATURATION_THRESHOLD / maxMag;
            left *= scale;
            right *= scale;
        }

        lastLeftOutput = left;
        lastRightOutput = right;

        leftLeader.set(ControlMode.PercentOutput, left);
        rightLeader.set(ControlMode.PercentOutput, right);
    }

    private double shapeInput(double raw) {
        double deadbanded =
                MathUtil.applyDeadband(raw, MathUtil.clamp(DriveConfig.DEADBAND.get(), 0.0, 0.5));
        double exponent = Math.max(1.0, DriveConfig.INPUT_EXPONENT.get());
        return Math.copySign(Math.pow(Math.abs(deadbanded), exponent), deadbanded);
    }

    private void updateSlewLimitersIfChanged() {
        double fwdRate = Math.max(0.1, DriveConfig.FORWARD_SLEW_RATE.get());
        double turnRate = Math.max(0.1, DriveConfig.TURN_SLEW_RATE.get());
        if (Math.abs(fwdRate - lastForwardRate) > 1e-4) {
            forwardLimiter = new SlewRateLimiter(fwdRate);
            lastForwardRate = fwdRate;
        }
        if (Math.abs(turnRate - lastTurnRate) > 1e-4) {
            turnLimiter = new SlewRateLimiter(turnRate);
            lastTurnRate = turnRate;
        }
    }

    private double calculateTurnOutput(Rotation2d target, AtomicInteger settledLoops) {
        turnController.setPID(
                DriveConfig.TURN_KP.get(), DriveConfig.TURN_KI.get(), DriveConfig.TURN_KD.get());

        double currentDeg = getHeading().getDegrees();
        double targetDeg = MathUtil.inputModulus(target.getDegrees(), -180.0, 180.0);
        double errorDeg = MathUtil.inputModulus(targetDeg - currentDeg, -180.0, 180.0);
        double yawRate = getAngularVelocityZDegPerSec();

        double pidOut = turnController.calculate(currentDeg, targetDeg);
        double tolDeg = DriveConfig.TURN_TOLERANCE_DEG.get();
        double velTol = DriveConfig.TURN_VEL_TOLERANCE_DEG_PER_SEC.get();

        if (Math.abs(errorDeg) <= tolDeg && Math.abs(yawRate) <= velTol) {
            settledLoops.incrementAndGet();
        } else {
            settledLoops.set(0);
        }

        double output = pidOut;
        if (Math.abs(errorDeg) > tolDeg && Math.abs(pidOut) > 1e-4) {
            output += Math.copySign(DriveConfig.TURN_KS.get(), pidOut);
        }

        double maxOut = MathUtil.clamp(DriveConfig.TURN_MAX_OUTPUT.get(), 0.0, 1.0);
        output = MathUtil.clamp(output, -maxOut, maxOut);

        boolean atGoal =
                settledLoops.get()
                        >= Math.max(1, (int) Math.round(DriveConfig.TURN_SETTLE_LOOPS.get()));

        Logger.recordOutput("Drive/TurnToAngle/TargetDeg", targetDeg);
        Logger.recordOutput("Drive/TurnToAngle/CurrentDeg", currentDeg);
        Logger.recordOutput("Drive/TurnToAngle/ErrorDeg", errorDeg);
        Logger.recordOutput("Drive/TurnToAngle/Output", output);
        Logger.recordOutput("Drive/TurnToAngle/AtGoal", atGoal);

        return output;
    }
}