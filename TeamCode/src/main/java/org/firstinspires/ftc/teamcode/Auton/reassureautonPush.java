package org.firstinspires.ftc.teamcode.Auton;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "reassurecomp2autonPush")
public class reassureautonPush extends OpMode {

    private Follower follower;

    private DcMotorEx outtake;
    private DcMotor intake;
    private DcMotor transfer;

    private Servo gate;
    private Servo flowerServo1;

    private VoltageSensor voltage;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.5, 9, 270);
    private final Pose toGarden = poseFactory.of(27, 9, 180);
    private final Pose toGardenControl1 = poseFactory.of(55, 24, 0);
    private final Pose collectGarden = poseFactory.of(9.5, 9, 180);
    private final Pose shootGardenStart = poseFactory.of(9.5, 9, 180);
    private final Pose shootGarden = poseFactory.of(58.5, 9.5, 270);
    private final Pose shootGardenControl1 = poseFactory.of(33, 21, 0);
    private final Pose flowerStart = poseFactory.of(58.5, 9.5, 270);
    private final Pose flower = poseFactory.of(24, 47, 180);
    private final Pose collectFlower = poseFactory.of(12.5, 47, 180);
    private final Pose returnFlower = poseFactory.of(24, 47, 180);
    private final Pose shootFlower = poseFactory.of(61, 132.5, 90);
    private final Pose shootFlowerControl1 = poseFactory.of(74, -5, 0);
    private final Pose shootFlowerControl2 = poseFactory.of(60, 72, 0);
    private final Pose back = poseFactory.of(13.5, 60, 90);
    private final Pose backControl1 = poseFactory.of(40, 85, 0);
    private final Pose backControl2 = poseFactory.of(10, 130, 0);
    private final Pose backControl3 = poseFactory.of(55, 60, 0);
    private final Pose push = poseFactory.of(13.5, 95.5, 90);

    double kP = 0.005;
    double kV = 0.0003286193985;
    double kS = 0.066;
    static double bangBangThreshold = 100.0;

    static double highVelocity = 1420;
    static double transferPower = 0.57;

    private double targetVelocity = 0;

    public Path toGarden() {
        return Paths.curve(start, toGardenControl1, toGarden).linear(start, toGarden);
    }

    public Path collectGarden() {
        return Paths.line(toGarden, collectGarden).constant(collectGarden);
    }

    public Path shootGarden() {
        return Paths.curve(shootGardenStart, shootGardenControl1, shootGarden).linear(shootGardenStart, shootGarden);
    }

    public Path flower() {
        return Paths.line(flowerStart, flower).linear(flowerStart, flower);
    }

    public Path collectFlower() {
        return Paths.line(flower, collectFlower).constant(collectFlower);
    }

    public Path returnFlower() {
        return Paths.line(collectFlower, returnFlower).constant(returnFlower);
    }

    public Path shootFlower() {
        return Paths.curve(returnFlower, shootFlowerControl1, shootFlowerControl2, shootFlower).constant(shootFlower);
    }

    public Path back() {
        return Paths.curve(shootFlower, backControl1, backControl2, backControl3, back).constant(back);
    }

    public Path push() {
        return Paths.line(back, push).constant(push);
    }


    @Override
    public void init() {

        outtake = hardwareMap.get(DcMotorEx.class, "Outtake");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        flowerServo1 = hardwareMap.get(Servo.class, "flower1");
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
                        rev(),
                        waitMs(2000),
                        shoot(),
                        follow(follower, toGarden()),
                        intakeOn(),
                        follow(follower, collectGarden()),
                        waitMs(750),
                        rev(),
                        follow(follower, shootGarden()),
                        intakeOff(),
                        waitMs(500),
                        shoot(),
                        intakeReverse(),
                        follow(follower, flower()),
                        lowerFlower(),
                        waitMs(800),
                        intakeOn(),
                        follow(follower, collectFlower()),
                        waitMs(1250),
                        rev(),
                        follow(follower, returnFlower()),
                        raiseFlower(),
                        intakeOff(),
                        follow(follower, shootFlower()),
                        intakeOn(),
                        waitMs(500),
                        intakeOff(),
                        shoot(),
                        intakeReverse(),
                        follow(follower, back()),
                        follow(follower, push())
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
    public Command intakeReverse() {
        return instant(() -> intake.setPower(-1));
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

    public Command rev(){
        return sequential(
                instant(() -> targetVelocity = highVelocity));
    }

    public Command shoot() {
        return sequential(
                instant(() -> {
                    transfer.setPower(transferPower);
                    intake.setPower(1);
                    gate.setPosition(0.5);
                }),

                waitMs(1800),

                instant(() -> {
                    targetVelocity = 0;
                    transfer.setPower(0);
                    intake.setPower(0);
                    gate.setPosition(0.9);
                })
        );
    }
    public Command lowerFlower(){
        return sequential(
                instant(() -> flowerServo1.setPosition(0.39))
        );
    }

    public Command raiseFlower(){
        return sequential(
                instant(() -> flowerServo1.setPosition(0.9))
        );
    }
}