
package org.firstinspires.ftc.teamcode.TeleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Configurable
@TeleOp(name = "Master Test")
public class Master extends OpMode {

    private Follower follower;

    private DcMotorEx outtake;
    private DcMotor intake;
    private DcMotor transfer;

    private Servo gate;
    private Servo flower1;

    private Servo turret1;
    private Servo turret2;

    private VoltageSensor voltage;

    private TelemetryManager panelsTelemetry;

    public static double mPower = 1.0;
    public static double slowModePower = 0.4;


    public static boolean flywheelEnabled = false;

    public static double targetVelocity = 0.0;

    public static double kP = 0.0;
    public static double kV = 0.0;
    public static double kS = 0.0;

    public static double bangBangThreshold = 0.0;
    public static boolean useBangBang = false;

    // Keep reference voltage as a nonzero reference.
    public static double referenceVoltage = 13.13;


    public static double intakePower = 0.0;
    public static double transferPower = 0.0;

    public static double flowerPosition = 0.90;
    public static double flowerOpen = 0.39;
    public static double flowerClosed = 0.90;

    public static double gatePosition = 0.90;
    public static double gateOpen = 0.50;
    public static double gateClosed = 0.90;


    public static double turret1Position = 0.5;
    public static double turret2Position = 0.5;


    private boolean intakeToggle = false;
    private boolean transferToggle = false;


    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        outtake = hardwareMap.get(DcMotorEx.class, "Outtake");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");

        gate = hardwareMap.get(Servo.class, "gate");
        flower1 = hardwareMap.get(Servo.class, "flower1");

        turret1 = hardwareMap.get(Servo.class, "turret1");
        turret2 = hardwareMap.get(Servo.class, "turret2");

        voltage = hardwareMap.get(VoltageSensor.class, "Control Hub");

        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtake.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);

        flower1.setPosition(flowerPosition);
        gate.setPosition(gatePosition);

        turret1.setPosition(turret1Position);
        turret2.setPosition(turret2Position);

        telemetry.addLine("Master Test Initialized");
        telemetry.update();
    }

    @Override
    public void start() {

        if (OpModeStorage.autonomousEndPose != null) {
            follower.setPose(OpModeStorage.autonomousEndPose);
        }
    }


    @Override
    public void loop() {

        // If right trigger is pressed, use slowModePower.
        // Otherwise, use the regular mPower.
        double driveMultiplier =
                gamepad1.right_trigger > 0.5
                        ? slowModePower
                        : mPower;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * driveMultiplier,
                -gamepad1.left_stick_x * driveMultiplier * 1.1,
                -gamepad1.right_stick_x * driveMultiplier,
                follower.pose().heading()
        );

        ManualDrive.driveOrHold(follower, powers);

        follower.update();


        if (gamepad1.aWasPressed()) {
            flywheelEnabled = !flywheelEnabled;
        }


        if (gamepad1.right_bumper && !intakeToggle) {

            // If intakePower is approximately zero, turn it ON at 1.0.
            // Otherwise, turn it OFF at 0.0.
            intakePower =
                    Math.abs(intakePower) < 0.001
                            ? 1.0
                            : 0.0;
        }

        intakeToggle = gamepad1.right_bumper;


        if (gamepad1.left_bumper && !transferToggle) {

            // If transferPower is approximately zero, turn it ON at 0.57.
            // Otherwise, turn it OFF at 0.0.
            transferPower =
                    Math.abs(transferPower) < 0.001
                            ? 0.57
                            : 0.0;
        }

        transferToggle = gamepad1.left_bumper;


        if (gamepad1.yWasPressed()) {

            // If current position is below 0.6, move to closed.
            // Otherwise, move to open.
            flowerPosition =
                    flowerPosition < 0.6
                            ? flowerClosed
                            : flowerOpen;
        }


        if (gamepad1.bWasPressed()) {

            // If current position is below 0.7, move to closed.
            // Otherwise, move to open.
            gatePosition =
                    gatePosition < 0.7
                            ? gateClosed
                            : gateOpen;
        }

        double volts = voltage.getVoltage();

        // If voltage is valid, calculate the compensation multiplier.
        // Otherwise, use 1.0 (no compensation).
        double voltageMultiplier =
                volts > 0
                        ? referenceVoltage / volts
                        : 1.0;


        double currentVelocity = outtake.getVelocity();
        double error = targetVelocity - currentVelocity;

        double flywheelPower = 0.0;

        if (!flywheelEnabled || targetVelocity <= 0) {

            outtake.setPower(0);

        } else {

            if (useBangBang && error > bangBangThreshold) {

                // Bang-bang control:
                // Apply full power when velocity is below target.
                flywheelPower = 1.0;

            } else {

                // Calculate individual control terms.
                double pTerm = kP * error;
                double vTerm = kV * targetVelocity;
                double sTerm = kS;

                // Prevent negative controller output.
                flywheelPower = Math.max(
                        0,
                        pTerm + vTerm + sTerm
                );
            }

            // Apply voltage compensation to both control modes.
            flywheelPower *= voltageMultiplier;

            outtake.setPower(flywheelPower);
        }


        intake.setPower(intakePower);


        double actualTransferPower =
                transferPower * voltageMultiplier;

        transfer.setPower(actualTransferPower);

        turret1.setPosition(
                Range.clip(turret1Position, 0.0, 1.0)
        );


        turret2.setPosition(
                Range.clip(turret2Position, 0.0, 1.0)
        );


        flower1.setPosition(
                Range.clip(flowerPosition, 0.0, 1.0)
        );


        gate.setPosition(
                Range.clip(gatePosition, 0.0, 1.0)
        );


        Pose robotPose = follower.pose();

        telemetry.addLine("Master Test");

        telemetry.addData("Flywheel Enabled", flywheelEnabled);
        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Current Velocity", currentVelocity);
        telemetry.addData("Velocity Error", error);
        telemetry.addData("Flywheel Power", flywheelPower);
        telemetry.addData("Bang Bang Enabled", useBangBang);

        telemetry.addData("Voltage", volts);
        telemetry.addData("Voltage Multiplier", voltageMultiplier);

        telemetry.addData("Intake Power", intakePower);
        telemetry.addData("Transfer Power", actualTransferPower);

        telemetry.addData("Turret 1 Position", turret1Position);
        telemetry.addData("Turret 2 Position", turret2Position);

        telemetry.addData("Flower Position", flowerPosition);
        telemetry.addData("Gate Position", gatePosition);

        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());

        telemetry.addData(
                "Robot Heading",
                Math.toDegrees(robotPose.heading())
        );


        panelsTelemetry.addData("Flywheel Enabled", flywheelEnabled);
        panelsTelemetry.addData("Target Velocity", targetVelocity);
        panelsTelemetry.addData("Current Velocity", currentVelocity);
        panelsTelemetry.addData("Error", error);
        panelsTelemetry.addData("Flywheel Power", flywheelPower);

        panelsTelemetry.addData("kP", kP);
        panelsTelemetry.addData("kV", kV);
        panelsTelemetry.addData("kS", kS);

        panelsTelemetry.addData("Bang Bang", useBangBang);
        panelsTelemetry.addData("Bang Bang Threshold", bangBangThreshold);

        panelsTelemetry.addData("Battery Voltage", volts);
        panelsTelemetry.addData("Voltage Multiplier", voltageMultiplier);

        panelsTelemetry.addData("Intake Power", intakePower);
        panelsTelemetry.addData("Transfer Power", actualTransferPower);

        panelsTelemetry.addData("Turret 1", turret1Position);
        panelsTelemetry.addData("Turret 2", turret2Position);

        panelsTelemetry.addData("Flower Position", flowerPosition);
        panelsTelemetry.addData("Gate Position", gatePosition);

        panelsTelemetry.addData("Robot X", robotPose.x());
        panelsTelemetry.addData("Robot Y", robotPose.y());

        panelsTelemetry.addData(
                "Robot Heading",
                Math.toDegrees(robotPose.heading())
        );

        panelsTelemetry.update();
        telemetry.update();
    }


    @Override
    public void stop() {

        if (outtake != null) outtake.setPower(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
    }
}