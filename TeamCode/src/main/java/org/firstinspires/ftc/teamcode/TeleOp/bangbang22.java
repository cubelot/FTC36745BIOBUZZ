package org.firstinspires.ftc.teamcode.TeleOp;

import com.bylazar.configurables.annotations.Configurable;

import com.bylazar.panels.Panels;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
  /*day 2 testing:
velocity 1425
    kp 0.0084
    ks 0.089
    kv 0.0003660015423
    transfer spede 0.65
    voltagetest 12.4
    */
/**
 * TeleOp OpMode for testing and live-tuning FTC flywheel motor velocity and PIDF coefficients.
 * <p>
 * Gamepad 1 Controls:
 * - Y Button: Toggle target velocity between High (1500) and Low (900) ticks/sec.
 * - B Button: Cycle tuning step size (10.0, 1.0, 0.1, 0.01, 0.001, 0.0001).
 * - D-Pad Left / Right: Increase / Decrease Feedforward gain (F).
 * - D-Pad Up / Down: Increase / Decrease Feedforward gain (F).
 */
@Configurable
@TeleOp
public class bangbang22 extends OpMode {
    /**
     * Motor instance for controlling the flywheel with encoder velocity control.
     */

    public DcMotorEx shooter;
    public DcMotor transfer;
    private TelemetryManager panelsTelemetry;

    public DcMotor intake;
    public VoltageSensor voltage;
    public static double transferPower = 0.60;
    /**
     * Target velocity presets in encoder ticks per second.
     */
    public static double highVelocity = 1440;
    double targetVelocity = highVelocity;

    public static double lowVelocity = 800;
    public static double kP = 0;   // Proportional gain (corrects small drops)
    public static double kV = 0; // Velocity feedforward (1 / max_ticks_per_sec)
    public static double kS = 0;    // Static feedforward (overcomes friction)
    public static double bangBangThreshold = 175.0; // Ticks/sec window to switch to PVS
    public static double voltageTest = 12.35;
    /**
     * Currently active target velocity preset.
     */
//    double curTargetVelocity = targetVelocity;

    /**
     * Feedforward (F) and Proportional (P) PIDF gain coefficients.
     */
//    double F = 0;
//    double P = 0;

    /**
     * Array of step magnitudes used when adjusting tuning values via gamepad controls.
     */
    double[] stepsizes = {100.0, 10.0, 1.0, 0.1, 0.01, 0.001, 0.0001, 0.00001, 0.000001, 0.0000001, 0.00000001, 0.000000001, 0.0000000001, 0.00000000001, 0.000000000001, 0.0000000000001, 0.00000000000001, 0.000000000000001};

    /**
     * Index of the active step size in the stepsizes array.
     */
    public static int stepIndex = 1;

    /**
     * Initializes the flywheel motor hardware, configures encoder mode, sets motor direction,
     * and sets initial PIDF coefficients.
     */
    @Override
    public void init() {
        // Retrieve flywheel motor hardware instance
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        shooter = hardwareMap.get(DcMotorEx.class, "Outtake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        voltage = hardwareMap.get(VoltageSensor.class, "Control Hub");
        // Enable closed-loop velocity mode using built-in motor encoder
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // Set motor direction to reversed
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Configure initial PIDF coefficients on the motor (P, I=0, D=0, F)
//        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
//        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
//        telemetry.addLine("Init complete");
    }

    /**
     * Main loop executed iteratively while the OpMode is running.
     * Handles gamepad inputs for target velocity toggling, step-size selection, live F tuning,
     * motor velocity updating, and real-time telemetry display.
     */
    @Override
    public void loop() {

        if (targetVelocity == 0) {
            shooter.setPower(0);
            return;
        }
        double volts = voltage.getVoltage();
        double currentVelocity = shooter.getVelocity();
        double error = targetVelocity - currentVelocity;

//        if (error > bangBangThreshold) {
//            // 1. BANG-BANG: Too slow, blast full power to spin up fast
//            shooter.setPower(1.0);
//        } else {
            // 2. PVS: Close to target, use smooth feedback + feedforward
            double pTerm = kP * error;
            double ffTerm = (kV * targetVelocity) + kS;

            // Clamp output between 0 and 1 so the motor never actively brakes
            double power = Math.max(0.0, Math.min(1.0, pTerm + ffTerm));
            shooter.setPower(power);
//


            // Y Button: Toggle target velocity between highVelocity (1500) and lowVelocity (900)


            // B Button: Cycle through the step sizes array for tuning adjustments
            if (gamepad1.bWasPressed()) {
                stepIndex = (stepIndex + 1) % stepsizes.length;
            }

            // D-Pad Left: Increase Feedforward gain (F) by the current step size
            if (gamepad1.dpadLeftWasPressed()) {
                kS += stepsizes[stepIndex];
            }

            // D-Pad Right: Decrease Feedforward gain (F) by the current step size
            if (gamepad1.dpadRightWasPressed()) {
                kS -= stepsizes[stepIndex];
            }

            // D-Pad Up: Increase Feedforward gain (F) by the current step size
            if (gamepad1.dpadUpWasPressed()) {
                kV += stepsizes[stepIndex];
            }

            // D-Pad Down: Decrease Feedforward gain (F) by the current step size
            if (gamepad1.dpadDownWasPressed()) {
                kV -= stepsizes[stepIndex];
            }

            if (gamepad1.aWasPressed()) {
                kP += stepsizes[stepIndex];
            }

            if (gamepad1.xWasPressed()) {
                kP -= stepsizes[stepIndex];
            }

            if (gamepad1.rightTriggerWasPressed()) {
                highVelocity += stepsizes[stepIndex];
            }

            if (gamepad1.leftTriggerWasPressed()) {
                highVelocity -= stepsizes[stepIndex];
            }


            if (gamepad1.yWasPressed()) {
                if (targetVelocity == highVelocity) {
                    targetVelocity = lowVelocity;
                } else {
                    targetVelocity = highVelocity;
                }
            }

            if (gamepad1.right_bumper) {
                transfer.setPower(transferPower * (voltageTest / volts));
            } else {
                transfer.setPower(0);
            }
            if (gamepad1.left_bumper) {
                intake.setPower(1);
            } else {
                intake.setPower(0);
            }
            if (gamepad1.rightTriggerWasPressed()) {
                transferPower += 0.01;
            } else if (gamepad1.leftTriggerWasPressed()) {
                transferPower -= 0.01;
            }

            telemetry.addData("Target Velocity", targetVelocity);
            telemetry.addData("Current Velocity", "%.2f", currentVelocity);
            telemetry.addData("Error", "%.2f", error);
            telemetry.addLine("------------------------------------");
            telemetry.addData("Tuning P", "%.15f", kP);
            telemetry.addData("Tuning V", "%.15f", kV);
            telemetry.addData("Tuning S", "%.15f", kS);
            telemetry.addData("bangbang", "%.15f", bangBangThreshold);
            telemetry.addData("Step Size", "%.15f (B Button)", stepsizes[stepIndex]);
            telemetry.addData("Transfer Power", transferPower);
            telemetry.addData("transferpowterting with voltagecompesnation", transferPower * (voltageTest / volts));
            telemetry.addData("power", power * (13.11 / volts));
            telemetry.addData("VoltageThingTest", "%.5f", voltageTest);
        panelsTelemetry.addData("Target Velocity", targetVelocity);
        panelsTelemetry.addData("Current Velocity", currentVelocity);
        panelsTelemetry.addData("Error", error);
        panelsTelemetry.addData("Tuning P",  kP);
        panelsTelemetry.addData("Tuning V",  kV);
        panelsTelemetry.addData("Tuning S",  kS);
        panelsTelemetry.addData("bangbang",  bangBangThreshold);
        panelsTelemetry.addData("Step Size", stepsizes[stepIndex]);
        panelsTelemetry.addData("Transfer Power", transferPower);
        panelsTelemetry.addData("transferpowterting with voltagecompesnation", transferPower * (voltageTest / volts));
        panelsTelemetry.addData("power", power * (13.11 / volts));
        panelsTelemetry.addData("VoltageThingTest",  voltageTest);
        panelsTelemetry.update();
            telemetry.update();

        }
    }
