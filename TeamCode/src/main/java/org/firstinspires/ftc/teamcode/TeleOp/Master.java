
package org.firstinspires.ftc.teamcode.TeleOp;

import android.graphics.Color;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import org.firstinspires.ftc.teamcode.TeleOp.Macro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Configurable
@TeleOp(name = "Master Test")
public class Master extends OpMode {

    private Follower follower;

    private DcMotorEx outtake;
    private DistanceSensor rangeSensor;
    private DcMotor intake;
    private DcMotor transfer;

    private Servo gate;
    private Servo flower1;
    private Servo flower2;

    private ServoImplEx turret1;
    private ServoImplEx turret2;

    private VoltageSensor voltage;

    private TelemetryManager panelsTelemetry;
    public static double flywheelPower = 0.8;

    public static double mPower = 1.0;
    public static double slowModePower = 0.4;

    public static boolean flywheelEnabled = false;
    public static double targetVelocity = 0.0;

    public static double kP = 0.0;
    public static double kV = 0.0;
    public static double kS = 0.0;

    public static double bangBangThreshold = 0.0;
    public static boolean useBangBang = false;
    public static int numPollen = 0;
    public static boolean curPollen = false;
    public static double referenceVoltage = 13.13;

    public static double intakePower = -0.8;
    public static double transferPower = 0.8;


    public static double flowerPosition = 0.5;
    public static double flowerOpen = 0.5;
    public static double flowerClosed = 0.5;


    public static double gatePosition = 0.55;
    public static double gateOpen = 0.3;
    public static double gateClosed = 0.55;

    public static double turretPosition = 0.5;


    public static double countEnter = 8;
    public static double countExit = 8;


    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        rangeSensor = hardwareMap.get(DistanceSensor.class, "range");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        gate = hardwareMap.get(Servo.class, "gate");

        flower1 = hardwareMap.get(Servo.class, "flower1");
        flower2 = hardwareMap.get(Servo.class, "flower2");

        turret1 = hardwareMap.get(ServoImplEx.class, "turret1");
        turret2 = hardwareMap.get(ServoImplEx.class, "turret2");

        turret1.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turret2.setPwmRange(new PwmControl.PwmRange(500, 2500));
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

        turret1.setPosition(turretPosition);
        turret2.setPosition(turretPosition);


        telemetry.addLine("Master Test Initialized");
        telemetry.update();
    }


    @Override
    public void start() {

        if (OpModeStorage.autonomousEndPose != null) {
            follower.setPose(OpModeStorage.autonomousEndPose);
        }
    }

    double turnVal;
    @Override
    public void loop() {

        //Drive

        double driveMultiplier;

        if (gamepad1.right_trigger > 0) {
            driveMultiplier = slowModePower;
        } else {
            driveMultiplier = mPower;
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * driveMultiplier,
                -gamepad1.left_stick_x * driveMultiplier * 1.1,
                -gamepad1.right_stick_x * driveMultiplier,
                follower.pose().heading()
        );

        ManualDrive.driveOrHold(follower, powers);
        follower.update();


//        ManualDrive.driveOrHold(
//                follower,
//                -gamepad1.left_stick_y * driveMultiplier,
//                -gamepad1.left_stick_x * driveMultiplier * 1.1,
//                -gamepad1.right_stick_x * driveMultiplier
//        );


        follower.update();

        // OUTTAKE \\

        double currentVelocity = outtake.getVelocity();

        double error = targetVelocity - currentVelocity;

//        double flywheelPower = 0.0;
//
//            if (useBangBang == true && error > bangBangThreshold) {
//
//                flywheelPower = 1.0;
//
//            } else {
//
//                double pTerm = kP * error;
//                double vTerm = kV * targetVelocity;
//                double sTerm = kS;
//
//                flywheelPower = pTerm + vTerm + sTerm;
//                if (flywheelPower < 0) {
//                    flywheelPower = 0.0;
//                }
//            }

        turnVal = Macro.turretAim(follower.pose(), turret1, turret2);



        if (gamepad1.left_trigger_pressed) {
            outtake.setPower(flywheelPower);
        } else {
            outtake.setPower(0);
        }



        // VOLTS \\

        double volts = voltage.getVoltage();
        double voltageMultiplier;

        if (volts > 0) {
            voltageMultiplier = referenceVoltage / volts;
        } else {
            voltageMultiplier = 1.0;
        }






        // INTAKE \\

        if (gamepad1.right_bumper) {
            if(numPollen == 3)
                intake.setPower(intakePower*0.8);
            else if(numPollen < 3)
                intake.setPower(intakePower);
            else
                intake.setPower(0);
            if(numPollen <= 1)
                transfer.setPower(transferPower);
            else if(numPollen <= 2)
                transfer.setPower(transferPower*0);
            else
                transfer.setPower(0);
        }

        else if(gamepad1.left_bumper){
            intake.setPower(-0.5);
            transfer.setPower(1);
            numPollen = 0;

        }
        else {
            intake.setPower(0);
            transfer.setPower(0);

        }


        // TRANSFER \\

        double actualTransferPower = transferPower * voltageMultiplier;

//        if (gamepad1.left_bumper) {
//
//
//        }
//        else {
//            transfer.setPower(0);
//        }


        // FLOWER \\

        if (gamepad1.yWasPressed()) {

            if (flowerPosition == flowerClosed) {
                flowerPosition = flowerOpen;
            } else {
                flowerPosition = flowerClosed;
            }
        }

        flower1.setPosition(flowerPosition);
        flower2.setPosition(1.0 - flowerPosition);


        // GATE \\


        if(gamepad1.b){
            gate.setPosition(gateOpen);
        } else
            gate.setPosition(gateClosed);
//        // TURRET \\
//
//        turret1.setPosition(turretPosition);
//        turret2.setPosition(turretPosition);

        // DISTANCE \\

        double distanceCm = rangeSensor.getDistance(DistanceUnit.CM);

        if(distanceCm < countEnter && !curPollen){
            //first time detecting pollen
            numPollen++;
            curPollen = true;
        }
        else if(distanceCm > countExit && curPollen){
            //first time pollen leaves
            curPollen = false;
        }

        // TELEMETRY \\

        Pose robotPose = follower.pose();

        telemetry.addLine("Master Test");

        telemetry.addData("Flywheel Velocity", currentVelocity);
        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Flywheel Error", error);
        telemetry.addData("Flywheel Power", flywheelPower);

        telemetry.addData("Intake Power", intakePower);
        telemetry.addData("Transfer Power", actualTransferPower);

        telemetry.addData("Voltage", volts);
        telemetry.addData("Voltage Multiplier", voltageMultiplier);

        telemetry.addData("Flower Position", flowerPosition);
        telemetry.addData("Gate Position", gatePosition);

        telemetry.addData("Turret Position", turretPosition);

        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());

        telemetry.addData("distance", "%.2f", distanceCm);
        telemetry.addData("curPollen", curPollen);
        telemetry.addData("numPollen", numPollen);
        telemetry.addData(
                "Robot Heading",
                Math.toDegrees(robotPose.heading())
        );
        telemetry.addData("turret target angle:", turnVal);
        telemetry.addData("current turret angle:", turret1.getPosition());


        // PANELS TELEMETRY \\
        panelsTelemetry.addData("Flywheel Velocity", currentVelocity);
        panelsTelemetry.addData("Target Velocity", targetVelocity);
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

        panelsTelemetry.addData("Turret Position", turretPosition);


        panelsTelemetry.addData("Flower Position", flowerPosition);
        panelsTelemetry.addData("Gate Position", gatePosition);

        panelsTelemetry.addData("Robot X", robotPose.x());
        panelsTelemetry.addData("Robot Y", robotPose.y());

        panelsTelemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));

        panelsTelemetry.addData("distance", distanceCm);
        panelsTelemetry.addData("curPollen", curPollen);
        panelsTelemetry.addData("numPollen", numPollen);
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
