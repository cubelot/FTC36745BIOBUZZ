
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
    private Servo flower2;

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

    public static double referenceVoltage = 13.13;

    public static double intakePower = 0.0;
    public static double transferPower = 0.0;

    private boolean intakeOn = false;
    private boolean transferOn = false;

    private boolean intakeToggle = false;
    private boolean transferToggle = false;

    public static double flowerPosition = 0.90;
    public static double flowerOpen = 0.39;
    public static double flowerClosed = 0.90;

    public static boolean flowerOpenState = false;

    // Gate
    public static double gatePosition = 0.90;
    public static double gateOpen = 0.50;
    public static double gateClosed = 0.90;

    public static boolean gateOpenState = false;

    public static double turret1Position = 0.0;
    public static double turret2Position = 0.0;

    public static boolean turretControlEnabled = false;


    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        gate = hardwareMap.get(Servo.class, "gate");

        flower1 = hardwareMap.get(Servo.class, "flower1");
        flower2 = hardwareMap.get(Servo.class, "flower2");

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


        flowerPosition = flowerClosed;
        gatePosition = gateClosed;

        flower1.setPosition(flowerPosition);
        flower2.setPosition(1.0 - flowerPosition);

        gate.setPosition(gatePosition);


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



        double driveMultiplier;

        if (gamepad1.right_trigger > 0) {
            driveMultiplier = slowModePower;
        } else {
            driveMultiplier = mPower;
        }

//        DrivePowers powers = ManualDrive.fieldCentric(
//                -gamepad1.left_stick_y * driveMultiplier,
//                -gamepad1.left_stick_x * driveMultiplier * 1.1,
//                -gamepad1.right_stick_x * driveMultiplier,
//                follower.pose().heading()
//        );
//
//        ManualDrive.driveOrHold(follower, powers);
//        follower.update();


        ManualDrive.driveOrHold(
                follower,
                -gamepad1.left_stick_y * driveMultiplier,
                gamepad1.left_stick_x * driveMultiplier * 1.1,
                -gamepad1.right_stick_x * driveMultiplier
        );

        follower.update();

        // flower a;

        if (gamepad1.aWasPressed()) {

            if (flywheelEnabled == false) {
                flywheelEnabled = true;
            } else {
                flywheelEnabled = false;
            }
        }

        // Intake - right;

        if (gamepad1.right_bumper && intakeToggle == false) {

            if (intakeOn == false) {
                intakeOn = true;
                intakePower = 1.0;
            } else {
                intakeOn = false;
                intakePower = 0.0;
            }
        }

        intakeToggle = gamepad1.right_bumper;


        // tranfer = left bumper;

        if (gamepad1.left_bumper && transferToggle == false) {

            if (transferOn == false) {
                transferOn = true;
                transferPower = 0.57;
            } else {
                transferOn = false;
                transferPower = 0.0;
            }
        }

        transferToggle = gamepad1.left_bumper;

        // flower - y;

        if (gamepad1.yWasPressed()) {

            if (flowerOpenState == false) {
                flowerOpenState = true;
                flowerPosition = flowerOpen;
            } else {
                flowerOpenState = false;
                flowerPosition = flowerClosed;
            }
        }

        flower1.setPosition(flowerPosition);
        flower2.setPosition(flowerPosition);


        if (gamepad1.bWasPressed()) {

            if (gateOpenState == false) {
                gateOpenState = true;
                gatePosition = gateOpen;
            } else {
                gateOpenState = false;
                gatePosition = gateClosed;
            }
        }

        gate.setPosition(gatePosition);



        double volts = voltage.getVoltage();

        double voltageMultiplier;

        if (volts > 0) {
            voltageMultiplier = referenceVoltage / volts;
        } else {
            voltageMultiplier = 1.0;
        }


        double currentVelocity = outtake.getVelocity();

        double error = targetVelocity - currentVelocity;

        double flywheelPower = 0.0;

        if (flywheelEnabled == false || targetVelocity <= 0) {

            flywheelPower = 0.0;

        } else {

            if (useBangBang == true &&
                    error > bangBangThreshold) {

                flywheelPower = 1.0;

            } else {

                double pTerm = kP * error;
                double vTerm = kV * targetVelocity;
                double sTerm = kS;

                flywheelPower = pTerm + vTerm + sTerm;

                if (flywheelPower < 0) {
                    flywheelPower = 0.0;
                }
            }

            flywheelPower = flywheelPower * voltageMultiplier;
        }

        outtake.setPower(flywheelPower);



        intake.setPower(intakePower);

        double actualTransferPower =
                transferPower * voltageMultiplier;

        transfer.setPower(actualTransferPower);



        if (turretControlEnabled == true) {

            turret1.setPosition(turret1Position);
            turret2.setPosition(turret2Position);

        }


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

        telemetry.addData("Intake On", intakeOn);
        telemetry.addData("Intake Power", intakePower);

        telemetry.addData("Transfer On", transferOn);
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


        // Panels telemetry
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

        if (outtake != null) {
            outtake.setPower(0);
        }

        if (intake != null) {
            intake.setPower(0);
        }

        if (transfer != null) {
            transfer.setPower(0);
        }
    }
}
