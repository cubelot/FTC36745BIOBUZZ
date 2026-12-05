package org.firstinspires.ftc.teamcode.TeleOp.Useless;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
@TeleOp(name = "Undershooter Tuner (Smooth)", group = "Tuning")
public class bangBangVoltage extends OpMode {
    //MUST TEST
    //USES CURRENT VALUES

    public DcMotorEx shooter;
    public DcMotor transfer;
    public DcMotor intake;
    public VoltageSensor voltage;
    private TelemetryManager panelsTelemetry;

    // Your Day 2 tuned values
    public static double highVelocity = 1425.0;
    public static double lowVelocity = 800.0;
    public static double kP = 0.0080;
    public static double kV = 0.0003660015423;
    public static double kS = 0.089;

    // Smooth, non-stalling settings
    public static double filterAlpha = 0.35;      // Smooths raw encoder noise (0.2 = smoother, 1.0 = raw)
    public static double readyTolerance = 30.0;   // Forgiving ±30 ticks/s window so transfer never stalls
    public static double shotDropThreshold = 45.0;// Triggers brief pause when a ball actually hits the wheel
    public static double minShotGapMs = 110.0;    // Spacing delay between balls

    public static double transferPower = 0.55;
    public static double nominalVoltage = 12.4;

    private boolean isHighTarget = true;
    private double filteredVelocity = 0.0;
    private boolean inRecovery = false;
    private final ElapsedTime shotTimer = new ElapsedTime();

    double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001, 0.0001, 0.00001, 0.000001};
    public static int stepIndex = 4;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        shooter = hardwareMap.get(DcMotorEx.class, "Outtake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        voltage = hardwareMap.get(VoltageSensor.class, "Control Hub");

        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            isHighTarget = !isHighTarget;
        }
        double targetVelocity = isHighTarget ? highVelocity : lowVelocity;

        double volts = voltage.getVoltage();
        double voltageScale = nominalVoltage / volts;

        // 1. Low-pass filter removes single-tick encoder jitter
        double rawVelocity = shooter.getVelocity();
        filteredVelocity = (filterAlpha * rawVelocity) + ((1.0 - filterAlpha) * filteredVelocity);
        double error = targetVelocity - filteredVelocity;

        // 2. Pure Feedforward + P (No bang-bang = no upward overshoot spikes)
        double power;
        if (targetVelocity <= 0) {
            power = 0.0;
        } else {
            double rawPower = (kV * targetVelocity) + (kP * error) + kS;
            power = rawPower * voltageScale;
        }
        power = Math.max(0.0, Math.min(1.0, power));
        shooter.setPower(power);

        // 3. Forgiving shot-spacing logic
        if (!inRecovery && error > shotDropThreshold && targetVelocity > 0) {
            inRecovery = true;
            shotTimer.reset();
        }

        if (inRecovery && shotTimer.milliseconds() >= minShotGapMs && Math.abs(error) <= readyTolerance) {
            inRecovery = false;
        }

        boolean safeToFeed = !inRecovery && (Math.abs(error) <= readyTolerance) && (targetVelocity > 0);

        if (gamepad1.right_bumper) {
            transfer.setPower(safeToFeed ? (transferPower * voltageScale) : 0.0);
        } else {
            transfer.setPower(0.0);
            inRecovery = false;
        }

        intake.setPower(gamepad1.left_bumper ? 1.0 : 0.0);

        // 4. Live Gamepad Tuning
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        double step = stepSizes[stepIndex];

        if (gamepad1.dpadLeftWasPressed())  kS += step;
        if (gamepad1.dpadRightWasPressed()) kS -= step;
        if (gamepad1.dpadUpWasPressed())    kV += step;
        if (gamepad1.dpadDownWasPressed())  kV -= step;
        if (gamepad1.aWasPressed())         kP += step;
        if (gamepad1.xWasPressed())         kP -= step;
        if (gamepad1.rightTriggerWasPressed()) highVelocity += step;
        if (gamepad1.leftTriggerWasPressed())  highVelocity -= step;

        // 5. Panels & Driver Station Telemetry
        panelsTelemetry.debug("Target Velocity", targetVelocity);
        panelsTelemetry.debug("Filtered Velocity", filteredVelocity);
        panelsTelemetry.debug("Raw Velocity", rawVelocity);
        panelsTelemetry.debug("Safe To Feed", safeToFeed ? 1500 : 0);
        panelsTelemetry.update(telemetry);

        telemetry.addData("Target / Filtered", "%.1f / %.1f (Err: %.1f)", targetVelocity, filteredVelocity, error);
        telemetry.addData("SAFE TO FEED", safeToFeed ? "YES" : "RECOVERING...");
        telemetry.addData("kP | kV | kS", "%.5f | %.8f | %.4f", kP, kV, kS);
        telemetry.addData("Step (B)", "%.6f | Volt: %.2fV", step, volts);
        telemetry.update();
    }
}
