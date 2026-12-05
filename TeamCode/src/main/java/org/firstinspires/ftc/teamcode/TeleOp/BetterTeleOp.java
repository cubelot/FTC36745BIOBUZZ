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
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.pedroCommand.TurnCommand;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
@Configurable
@TeleOp(name = "Mecanum TeleOpP2P2")
public class BetterTeleOp extends OpMode {
    private Follower follower;
    DcMotorEx outtake;
    DcMotor intake;
    DcMotor transfer;
    VoltageSensor voltage;
    private TelemetryManager panelsTelemetry;
    Servo gate;
    Servo flower1;
    double mPower = 1;
    int rev = 1;

    boolean flower = false;
    boolean flowerToggle = false;
    boolean gamepadB = false;
//    double kP = 0.0035;   // Proportional gain (corrects small drops)
//    double kV = 0.000327577967476; // Velocity feedforward (1 / max_ticks_per_sec)
//    double kS = 0.087;    // Static feedforward (overcomes friction)
//    double bangBangThreshold = 175.0; // Ticks/sec window to switch to PVS
//double kP = 0.0084;   // Proportional gain (corrects small drops)
//    double kV = 0.0003660015423; // Velocity feedforward (1 / max_ticks_per_sec)
//    double kS = 0.089;    // Static feedforward (overcomes friction)
//    double bangBangThreshold = 250.0; // Ticks/sec window to switch to PVS
//    public static double kP = 0.01;   // Proportional gain (corrects small drops)
//    public static double kV = 0.0003368055158553; // Velocity feedforward (1 / max_ticks_per_sec)
//    public static double kS = 0.087;    // Static feedforward (overcomes friction)
//    public static double bangBangThreshold = 100.0; // Ticks/sec window to switch to PVS
//
////    double transferPower = 0.6;

public static double kP = 0.005;   // Proportional gain (corrects small drops)
    public static double kV = 0.0003286193985; // Velocity feedforward (1 / max_ticks_per_sec)
    public static double kS = 0.066;    // Static feedforward (overcomes friction)
    public static double bangBangThreshold = 100.0; // Ticks/sec window to switch to PVS

    //    double transferPower = 0.6;
    double transferPower = 0.57;
//    int highVelocity = 1440;
public int highVelocity = 1420;
    public int lowVelocity = 0;

    int targetVelocity = highVelocity;


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        outtake = hardwareMap.get(DcMotorEx.class, "Outtake");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        voltage = hardwareMap.get(VoltageSensor.class, "Control Hub");
        gate = hardwareMap.get(Servo.class, "gate");
        flower1 = hardwareMap.get(Servo.class, "flower1");
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void start() {
        follower.setPose(OpModeStorage.autonomousEndPose);
    }

    @Override
    public void loop() {

        //Driving
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * mPower,
                -gamepad1.left_stick_x * mPower * 1.1,
                -gamepad1.right_stick_x * mPower,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);
        follower.update();


        // voltage

            // ---- Outtake / slow mode ----
            if (gamepad1.left_trigger_pressed) {
                targetVelocity = highVelocity;
            } else {
                targetVelocity = lowVelocity;
            }
            if (targetVelocity == 0) {
                outtake.setPower(0);
            }
            double volts = voltage.getVoltage();
            double currentVelocity = outtake.getVelocity();
            double error = targetVelocity - currentVelocity;
            double power = 0;
//            if (error > bangBangThreshold) {
//                // 1. BANG-BANG: Too slow, blast full power to spin up fast
//                power = 1;
//                outtake.setPower(power);
//            } else {
                // 2. PVS: Close to target, use smooth feedback + feedforward

                double pTerm = kP * error;
                double ffTerm = (kV * targetVelocity) + kS;

                // Clamp output between 0 and 1 so the motor never actively brakes
                power = (Math.max(0, (kV * targetVelocity) + (kP * error) + kS)) * (13.13/volts);
                outtake.setPower(power);
//           }
            if (gamepad1.right_trigger_pressed) {
                mPower = 0.4;
            } else {
                mPower = 1;
            }

        /*
            controls:
            A: reverse
            Y: Flower
            Left Trigger: Outtake motor
            Right Trigger: Slow Mode
            Left Bumper: Fire
            Right Bumper: Intake

             */
            rev = gamepad1.a ? -1 : 1;

            if (gamepad1.y && !flower) {
                flowerToggle = !flowerToggle;
            }

            if (flowerToggle) {
//
                flower1.setPosition(0.39);


            } else {
                flower1.setPosition(1);
            }
            flower = gamepad1.y;

            transferPower = 0.57 * (13.13 / volts);

            if (gamepad1.right_bumper) {
                intake.setPower(1 * rev);
                transfer.setPower(0.5 * rev);
                gate.setPosition(0.9);
            } else if (gamepad1.left_bumper) {
                transfer.setPower(transferPower);
                gate.setPosition(0.5);
                intake.setPower(1);
            } else {
                intake.setPower(0);
                transfer.setPower(0);
                gate.setPosition(0.9);
            }

            Pose robotPose = follower.pose(); // returns a Pose object

            if(gamepad1.xWasPressed()) {
                Macro.turnToHive(robotPose, follower);
                //autoAIM works!!!
            }

            if(gamepad1.dpadLeftWasPressed()){
                highVelocity+= 10;
            }
            if(gamepad1.dpadRightWasPressed()){
                    highVelocity-= 10;
            }

            if(gamepad1.dpadUpWasPressed()){
                bangBangThreshold += 10;
            }
                if(gamepad1.dpadDownWasPressed()){
                    bangBangThreshold -= 10;
                }

            double rpm = (outtake.getVelocity() / 28) * 60;



            telemetry.addData("Robot X", robotPose.x());
            telemetry.addData("Robot Y", robotPose.y());
            telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
            telemetry.addData("volts", volts);
            telemetry.addData("velocity", currentVelocity);
            telemetry.addData("target velocity", targetVelocity);
            telemetry.addData("outtake power", power);
            telemetry.addData("transfer power", transferPower);
        panelsTelemetry.addData("Target Velocity", targetVelocity);
        panelsTelemetry.addData("Current Velocity", currentVelocity);
        panelsTelemetry.addData("Error", error);
        panelsTelemetry.addData("Tuning P",  kP);
        panelsTelemetry.addData("Tuning V",  kV);
        panelsTelemetry.addData("Tuning S",  kS);
        panelsTelemetry.addData("bangbang",  bangBangThreshold);

        panelsTelemetry.addData("Transfer Power", transferPower);
        panelsTelemetry.addData("transferpowterting with voltagecompesnation", transferPower * (13.13 / volts));
        panelsTelemetry.addData("power", power );

        panelsTelemetry.update();
            telemetry.update();
        }
    }
