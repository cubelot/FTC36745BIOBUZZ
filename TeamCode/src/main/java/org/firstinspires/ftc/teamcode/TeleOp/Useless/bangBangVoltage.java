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
@TeleOp(name = "Undershooter Tuner (Anti-Drop)", group = "Tuning")
public class bangBangVoltage extends OpMode {
    //what ai thinks can help increase accuracy

    public DcMotorEx shooter;
    public DcMotor transfer;
    public DcMotor intake;
    public VoltageSensor voltage;
    private TelemetryManager panelsTelemetry;

    public static double highVelocity = 1425.0;
    public static double lowVelocity = 800.0;
    public static double kP = 0.0084;
    public static double kV = 0.0003660015423;
    public static double kS = 0.089;

    public static double bangBangThreshold = 60.0;  // Aggressive: slam 100% power on any dip > 60 ticks/s
    public static double readyEnterTol = 12.0;      // Must reach within 12 ticks/s to start feeding
    public static double readyExitTol = 35.0;       // Immediately cut transfer if wheel drops > 35 ticks/s
    public static double postShotDelayMs = 140.0;
    public static double transferPower = 0.50;
    public static double nominalVoltage = 12.4;

    private boolean isHighTarget = true;
    private boolean wheelWasReady = false;
    private boolean shotInProgress = false;
    private final ElapsedTime recoveryTimer = new ElapsedTime();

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
        double currentVelocity = shooter.getVelocity();
        double error = targetVelocity - currentVelocity;

        double power;
        if (targetVelocity <= 0) {
            power = 0.0;
        } else if (error > bangBangThreshold) {
            // Ball just hit the wheel -> 100% power immediately
            power = 1.0;
        } else {
            double rawPower = (kV * targetVelocity) + (kP * error) + kS;
            power = rawPower * voltageScale;
        }
        power = Math.max(0.0, Math.min(1.0, power));
        shooter.setPower(power);

        if (Math.abs(error) <= readyEnterTol && targetVelocity > 0) {
            wheelWasReady = true;
        } else if (error > readyExitTol) {
            if (wheelWasReady && !shotInProgress) {
                shotInProgress = true;
                recoveryTimer.reset();
            }
            wheelWasReady = false;
        }

        if (shotInProgress && recoveryTimer.milliseconds() >= postShotDelayMs && Math.abs(error) <= readyEnterTol) {
            shotInProgress = false;
        }

        boolean safeToFeed = wheelWasReady && !shotInProgress && (targetVelocity > 0);

        if (gamepad1.right_bumper) {
            if (safeToFeed) {
                transfer.setPower(transferPower * voltageScale);
            } else {
                transfer.setPower(0.0);
            }
        } else {
            transfer.setPower(0.0);
            shotInProgress = false;
        }

        intake.setPower(gamepad1.left_bumper ? 1.0 : 0.0);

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
        panelsTelemetry.debug("Target Velocity", targetVelocity);
        panelsTelemetry.debug("Current Velocity", currentVelocity);
        panelsTelemetry.debug("Error", error);
        panelsTelemetry.debug("Safe To Feed", safeToFeed ? 1500 : 0); // Easy to see on velocity graph
        panelsTelemetry.update(telemetry);

        telemetry.addData("Target / Current", "%.1f / %.1f (Err: %.1f)", targetVelocity, currentVelocity, error);
        telemetry.addData("SAFE TO FEED", safeToFeed ? "YES" : "RECOVERING...");
        telemetry.addData("kP | kV | kS", "%.5f | %.8f | %.4f", kP, kV, kS);
        telemetry.addData("Step (B)", "%.6f | Volt: %.2fV", step, volts);
        telemetry.update();
    }
}
