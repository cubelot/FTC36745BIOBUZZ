package org.firstinspires.ftc.teamcode.Auton;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@Configurable
public class Subsystem {

    // Direct DcMotorEx & hardware references (no separate Shooter class)
    public final DcMotorEx shooter;
    private final DcMotor transfer;
    private final DcMotor intake;
    private final VoltageSensor voltage;

    // Your Day 2 tuned PSV values (live-tunable via Panels)
    public static double defaultShootVelocity = 1425.0;
    public static double kP = 0.0080;
    public static double kV = 0.0003660015423;
    public static double kS = 0.089;

    // Smooth, non-stalling settings
    public static double filterAlpha = 0.35;
    public static double readyTolerance = 30.0;
    public static double shotDropThreshold = 45.0;
    public static double minShotGapMs = 110.0;
    public static double transferPower = 0.55;
    public static double nominalVoltage = 12.4;

    public enum ShootState {
        IDLE,
        SPINNING_UP,
        FEEDING,
        DONE
    }

    private ShootState shootState = ShootState.IDLE;
    private final ElapsedTime macroTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();

    private double targetVelocity = 0.0;
    private double filteredVelocity = 0.0;
    private double error = 0.0;
    private double voltageScale = 1.0;
    private boolean inRecovery = false;
    private double shootDurationMs = 1500.0;

    public Subsystem(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(DcMotorEx.class, "Outtake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        voltage = hardwareMap.get(VoltageSensor.class, "Control Hub");

        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }


    /** Set flywheel target velocity directly (e.g., for manual spin-up in TeleOp). */
    public void setTargetVelocity(double ticksPerSecond) {
        this.targetVelocity = Math.max(0.0, ticksPerSecond);
        if (this.targetVelocity == 0.0) {
            inRecovery = false;
        }
    }

    /** Stop the flywheel immediately. */
    public void stopShooter() {
        this.targetVelocity = 0.0;
        this.inRecovery = false;
        shooter.setPower(0.0);
    }

    /** Trigger a timed shooting sequence using defaultShootVelocity (1425 ticks/s). */
    public void startShootMacro(double feedDurationMs) {
        startShootMacro(defaultShootVelocity, feedDurationMs);
    }

    /** Trigger a timed shooting sequence at a custom velocity. */
    public void startShootMacro(double targetVelocity, double feedDurationMs) {
        this.shootDurationMs = feedDurationMs;
        this.inRecovery = false;
        setTargetVelocity(targetVelocity);
        shootState = ShootState.SPINNING_UP;
    }

    /** Cancel any active macro and stop all motors safely. */
    public void cancelAll() {
        shootState = ShootState.IDLE;
        stopShooter();
        transfer.setPower(0.0);
        intake.setPower(0.0);
    }

    /** Call once every loop() in TeleOp or Autonomous. */
    public void update() {
        // 1. Update voltage scale and low-pass velocity filter
        double volts = voltage.getVoltage();
        voltageScale = nominalVoltage / volts;

        double rawVelocity = shooter.getVelocity();
        if (filteredVelocity == 0.0 && targetVelocity > 0.0) {
            filteredVelocity = rawVelocity;
        } else {
            filteredVelocity = (filterAlpha * rawVelocity) + ((1.0 - filterAlpha) * filteredVelocity);
        }

        error = targetVelocity - filteredVelocity;

        // 2. Drive DcMotorEx with voltage-compensated PSV
        if (targetVelocity <= 0.0) {
            shooter.setPower(0.0);
            inRecovery = false;
        } else {
            double rawPower = (kV * targetVelocity) + (kP * error) + kS;
            double power = Range.clip(rawPower * voltageScale, 0.0, 1.0);
            shooter.setPower(power);

            // 3. Shot-recovery detection
            if (!inRecovery && error > shotDropThreshold) {
                inRecovery = true;
                shotTimer.reset();
            }
            if (inRecovery && shotTimer.milliseconds() >= minShotGapMs && Math.abs(error) <= readyTolerance) {
                inRecovery = false;
            }
        }

        // 4. Macro state machine
        switch (shootState) {
            case IDLE:
                break;

            case SPINNING_UP:
                transfer.setPower(0.0);
                if (isSafeToFeed()) {
                    macroTimer.reset();
                    shootState = ShootState.FEEDING;
                }
                break;

            case FEEDING:
                if (isSafeToFeed()) {
                    transfer.setPower(transferPower * voltageScale);
                } else {
                    transfer.setPower(0.0);
                }

                if (macroTimer.milliseconds() >= shootDurationMs) {
                    transfer.setPower(0.0);
                    stopShooter();
                    shootState = ShootState.DONE;
                }
                break;

            case DONE:
                shootState = ShootState.IDLE;
                break;
        }
    }

    /** True when flywheel is up to speed and recovered from the previous shot. */
    public boolean isSafeToFeed() {
        return !inRecovery && (Math.abs(error) <= readyTolerance) && (targetVelocity > 0.0);
    }

    public void resetRecovery() {
        inRecovery = false;
    }

    public double getVoltageScale() {
        return voltageScale;
    }

    public double getFilteredVelocity() {
        return filteredVelocity;
    }

    public double getError() {
        return error;
    }

    public boolean isBusy() {
        return shootState != ShootState.IDLE && shootState != ShootState.DONE;
    }

    public ShootState getShootState() {
        return shootState;
    }
}
