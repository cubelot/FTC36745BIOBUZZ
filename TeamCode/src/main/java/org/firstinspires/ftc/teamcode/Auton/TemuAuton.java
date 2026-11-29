package org.firstinspires.ftc.teamcode.Auton;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Comp2Auton", group = "Autonomous")
public class TemuAuton extends OpMode {
    //hi

    private Follower follower;
    private DcMotorEx outtake;
    private DcMotor intake;
    private DcMotor transfer;



    private Servo flowerServo1;
    private Servo flowerServo2;

    private Servo gate;


    //cute
    private VoltageSensor voltage;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.75, 9, 270);
    private final Pose flower1 = poseFactory.of(23, 47, 180);
    private final Pose retrieveFlower1 = poseFactory.of(13, 47, 180);
    private final Pose shoot2 = poseFactory.of(59.5, 131, 90);
    private final Pose shoot2Control1 = poseFactory.of(20, 110, 0);
    private final Pose shoot2Control2 = poseFactory.of(60, 110, 0);

    private final Pose flower2 = poseFactory.of(46.75, 118, 90);
    private final Pose flower2Control = poseFactory.of(60, 110, 0);
    private final Pose retrieveFlower2 = poseFactory.of(46.75, 127, 90);

    private final Pose park = poseFactory.of(10, 100, 90);
    private final Pose parkControl1 = poseFactory.of(50, 110, 0);
    double kP = 0.0035;   // Proportional gain (corrects small drops)
    double kV = 0.000327577967476; // Velocity feedforward (1 / max_ticks_per_sec)
    double kS = 0.087;    // Static feedforward (overcomes friction)
    double bangBangThreshold = 175.0; // Ticks/sec window to switch to PVS

    int highVelocity = 1450;
    int lowVelocity = 800;

    int targetVelocity = highVelocity;

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(500),
                shoot(),
                follow(follower, shoot1toflower1()),
                lowerFlower(),
                follow(follower, retrieveFlower1()),
                intake(),
                follow(follower, returnFlower1()),
                raiseFlower(),
                follow(follower, shoot2()),
                shoot(),
                follow(follower, flower2()),
                lowerFlower(),
                follow(follower, retrieveFlower2()),
                intake(),
                follow(follower, returnFlower2()),
                raiseFlower(),
                follow(follower, shoot2x2()),
                shoot(),
                follow(follower, park())
        );
    }

    @Override
    public void init(){
        outtake = hardwareMap.get(DcMotorEx.class, "Outtake");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");


        flowerServo1 = hardwareMap.get(Servo.class, "flower1");



        voltage = hardwareMap.get(VoltageSensor.class, "Control Hub");

        gate = hardwareMap.get(Servo.class, "gate");
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

    }

    @Override
    public void start(){
        schedule(autoRoutine());
    }

    @Override
    public void loop(){
        follower.update();
        Scheduler.execute();




        if (targetVelocity == 0) {
            outtake.setPower(0);
            return;
        }
        double volts = voltage.getVoltage();
        double currentVelocity = outtake.getVelocity();
        double error = targetVelocity - currentVelocity;
        double power = 0;
        if (error > bangBangThreshold) {
            // 1. BANG-BANG: Too slow, blast full power to spin up fast
            power = 1;
            outtake.setPower(power);
        } else {
            // 2. PVS: Close to target, use smooth feedback + feedforward
            double pTerm = kP * error;
            double ffTerm = (kV * targetVelocity) + kS;

            // Clamp output between 0 and 1 so the motor never actively brakes
            power = (Math.max(0.0, Math.min(1.0, pTerm + ffTerm))) * (13.11 / volts);
            outtake.setPower(power);
            //       }
        }

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());
        telemetry.addData("target velocity", targetVelocity);
        telemetry.addData("current velocity", currentVelocity);
        telemetry.addData("outtake power", power);
        telemetry.update();
    }

    @Override
    public void stop(){
        Scheduler.reset();


        if (outtake != null) outtake.setPower(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);

        OpModeStorage.autonomousEndPose = follower.pose();
    }


    public Command shoot() {
        return sequential(
                instant(() -> targetVelocity = highVelocity),
                instant(() -> intake.setPower(1)),
                waitMs(2000),
                instant(() -> {
                    transfer.setPower(0.6 * (12.35/voltage.getVoltage()));
                    intake.setPower(0);
                    gate.setPosition(0.5);
                }),
                waitMs(2000),
                instant(() -> targetVelocity = lowVelocity),
                instant(() -> {
                    transfer.setPower(0);
                    gate.setPosition(0.9);
                })

        );


    }



    public Command intake() {
        return sequential(
                instant(() -> intake.setPower(1)),
                instant(() -> transfer.setPower(0.5)),
                waitMs(1250),
                instant(() -> intake.setPower(0)),
                instant(() -> transfer.setPower(0))
        );
    }

    public Command lowerFlower(){
        return sequential(
                instant(() -> flowerServo1.setPosition(0.4)),
                waitMs(750)
        );
    }

    public Command raiseFlower(){
        return sequential(
                instant(() -> flowerServo1.setPosition(1)),
                waitMs(500)
        );
    }

    public Path shoot1toflower1() {
        return Paths.line(start, flower1).linear(start, flower1);
    }

    public Path retrieveFlower1() {
        return Paths.line(flower1, retrieveFlower1).constant(retrieveFlower1);
    }

    public Path returnFlower1() {
        return Paths.line(retrieveFlower1, flower1).constant(flower1);
    }

    public Path shoot2() {
        return Paths.curve(flower1, shoot2Control1, shoot2Control2, shoot2).linear(flower1, shoot2);
    }

    public Path flower2() {
        return Paths.curve(shoot2, flower2Control, flower2).constant(flower2);
    }

    public Path retrieveFlower2() {
        return Paths.line(flower2, retrieveFlower2).constant(retrieveFlower2);
    }

    public Path returnFlower2() {
        return Paths.line(retrieveFlower2, flower2).constant(flower2);
    }

    public Path shoot2x2() {
        return Paths.curve(flower2, flower2Control, shoot2).constant(shoot2);
    }

    public Path park() {
        return Paths.curve(shoot2, parkControl1, park).constant(park);
    }
}
