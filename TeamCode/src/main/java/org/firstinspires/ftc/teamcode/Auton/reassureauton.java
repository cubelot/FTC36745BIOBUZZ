package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "reassurecomp2auton")
public class reassureauton extends OpMode {

    private Follower follower;

    private DcMotorEx outtake;
    private DcMotor intake;
    private DcMotor transfer;

    private Servo gate;

    private VoltageSensor voltage;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.5, 9, 270);

    private final Pose path1 = poseFactory.of(27, 9, 180);
    private final Pose path1Control1 = poseFactory.of(55, 24, 0);

    private final Pose point2 = poseFactory.of(9.25, 9, 180);

    private final Pose point3Start = poseFactory.of(9.25, 9, 180);
    private final Pose point3 = poseFactory.of(58, 10, 270);
    private final Pose point3Control1 = poseFactory.of(33, 21, 0);

    private final Pose point4 = poseFactory.of(16, 95, 270);
    private final Pose point4Control1 = poseFactory.of(16, 52, 0);

    double kP = 0.005;
    double kV = 0.0003286193985;
    double kS = 0.066;
    static double bangBangThreshold = 100.0;

    static double highVelocity = 1420;
    static double transferPower = 0.57;

    private double targetVelocity = 0;

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).constant(point4);
    }

    @Override
    public void init() {

        outtake = hardwareMap.get(DcMotorEx.class, "Outtake");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");

        gate = hardwareMap.get(Servo.class, "gate");

        voltage = hardwareMap.get(VoltageSensor.class, "Control Hub");

        outtake.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        transfer.setDirection(DcMotor.Direction.FORWARD);

        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        Scheduler.reset();
    }

    @Override
    public void start() {

        schedule(
                sequential(
                        shoot(),
                        follow(follower, path1()),

                        intakeOn(),
                        follow(follower, path2()),

                        waitMs(1000),
                        follow(follower, path3()),
                        intakeOff(),
                        shoot(),

                        follow(follower, path4())
                )
        );
    }

    @Override
    public void loop() {
        follower.update();

        double volts = voltage.getVoltage();
        transferPower = 0.57 * (13.13 / volts);
        if (targetVelocity == 0) {
            outtake.setPower(0);
        }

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
        if (targetVelocity == 0) {
            outtake.setPower(0);
        }
        Scheduler.execute();


        telemetry.addData("Voltage", voltage.getVoltage());
        telemetry.addData("Outtake target (ticks/s)", targetVelocity);
        telemetry.addData("Outtake velocity (ticks/s)", outtake.getVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();

        targetVelocity = 0;
        if (outtake != null) outtake.setPower(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);

        OpModeStorage.autonomousEndPose = follower.pose();
    }


    public Command intakeOn() {
        return sequential(
                instant(() -> intake.setPower(1)),
                instant(() -> transfer.setPower(0.5))
        );

    }
    public Command intakeOff() {
        return sequential(
                instant(() -> intake.setPower(0)),
                instant(() -> transfer.setPower(0))
        );

    }

    public Command shoot() {
        return sequential(
                instant(() -> targetVelocity = highVelocity),

                waitMs(5000),

                instant(() -> {
                    transfer.setPower(transferPower);
                    intake.setPower(1);
                    gate.setPosition(0.5);
                }),

                waitMs(3000),

                instant(() -> {
                    targetVelocity = 0;
                    transfer.setPower(0);
                    intake.setPower(0);
                    gate.setPosition(0.9);
                })
        );
    }
}