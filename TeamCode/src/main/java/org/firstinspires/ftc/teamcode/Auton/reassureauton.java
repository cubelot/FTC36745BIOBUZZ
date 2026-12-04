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

    private final Pose start = poseFactory.of(58, 9.1, 270);

    private final Pose path1 = poseFactory.of(26, 9.5, 180);
    private final Pose path1Control1 = poseFactory.of(56, 24, 0);

    private final Pose point2 = poseFactory.of(9.5, 9.5, 180);

    private final Pose point3Start = poseFactory.of(9.5, 9.5, 180);
    private final Pose point3 = poseFactory.of(58, 10, 270);
    private final Pose point3Control1 = poseFactory.of(34, 21, 0);

    private final Pose point4 = poseFactory.of(16, 95, 270);
    private final Pose point4Control1 = poseFactory.of(16, 53, 0);

    double kP = 0.005;
    double kV = 0.0003286193985;
    double kS = 0.066;
    static double bangBangThreshold = 100.0;

    static double OUTTAKE_TARGET_VELOCITY = 1420;

    private double outtakeTargetVelocity = 0;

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

                        follow(follower, path1()),

                        intakeOn(),
                        follow(follower, path2()),
                        intakeOff(),

                        follow(follower, path3()),
                        shoot(),

                        follow(follower, path4())
                )
        );
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        updateOuttake();

        telemetry.addData("Voltage", voltage.getVoltage());
        telemetry.addData("Outtake target (ticks/s)", outtakeTargetVelocity);
        telemetry.addData("Outtake velocity (ticks/s)", outtake.getVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();

        outtakeTargetVelocity = 0;
        if (outtake != null) outtake.setPower(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);

        OpModeStorage.autonomousEndPose = follower.pose();
    }

    private void updateOuttake() {
        if (outtakeTargetVelocity <= 0) {
            outtake.setPower(0);
            return;
        }

        double error = outtakeTargetVelocity - outtake.getVelocity();
        double power;

        if (error > bangBangThreshold) {
            power = 1.0;
        } else if (error < -bangBangThreshold) {
            power = 0.0;
        } else {
            power = kS + kV * outtakeTargetVelocity + kP * error;
        }

        outtake.setPower(Math.max(0, Math.min(1, power)));
    }

    public Command intakeOn() {
        return instant(() -> intake.setPower(1));
    }

    public Command intakeOff() {
        return instant(() -> intake.setPower(0));
    }

    public Command shoot() {
        return sequential(
                instant(() -> outtakeTargetVelocity = OUTTAKE_TARGET_VELOCITY),

                waitMs(5000),

                instant(() -> {
                    transfer.setPower(0.5);
                    intake.setPower(1);
                    gate.setPosition(0.2);
                }),

                waitMs(3000),

                instant(() -> {
                    outtakeTargetVelocity = 0;
                    transfer.setPower(0);
                    intake.setPower(0);
                    gate.setPosition(0.5);
                })
        );
    }
}