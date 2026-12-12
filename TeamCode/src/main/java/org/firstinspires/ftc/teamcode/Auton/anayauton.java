package org.firstinspires.ftc.teamcode.Auton;
import static com.pedropathing.api.Paths.*;


import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;






@Autonomous(name = "Comp 2 Auton")
//built by anay
public class anayauton extends OpMode {
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final ElapsedTime shootTime = new ElapsedTime();
    private DcMotorEx outtake;
    private DcMotor intake;
    private DcMotor transfer;



    private Servo flowerServo1;
    private Servo flowerServo2;

    private Servo gate;


    //cute
    private VoltageSensor voltage;










    private boolean isShootDone = false;
    private boolean isIntakeDone = false;
    private AutonPaths paths = new AutonPaths();




    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose shoot1 = poseFactory.of(60, 12, 270);
    private final Pose garden = poseFactory.of(9, 10, 180);
    private final Pose shoot2 = poseFactory.of(60.42, 131.9784, 270);
    private final Pose flower = poseFactory.of(47.9982, 126.4339, 270);
    // TODO: measure these on the field. Placeholders only.
    private final Pose otherSide = poseFactory.of(80, 126.4339, 90);   // other side of the field, where the robot tips
    private final Pose flower2   = poseFactory.of(36, 126.4339, 270);  // the flower next to the first one
    private final Pose park   = poseFactory.of(9.9416, 94.8113, 270);
    //
    private final Pose gardenCtrl  = poseFactory.of(32, 24, 0);
    private final Pose shoot2Ctrl1 = poseFactory.of(56.4328, 38.5049, 0);
    private final Pose shoot2Ctrl2 = poseFactory.of(0, 87.8898, 0);
    private final Pose shoot2Ctrl3 = poseFactory.of(25.4666, 110.9095, 0);
    private final Pose shoot2Ctrl4 = poseFactory.of(65.6565, 111.6322, 0);
    private final Pose flowerCtrl  = poseFactory.of(54.4373, 116.1268, 0);
    private final Pose flowerBackCtrl = poseFactory.of(54.6609, 115.7468, 0);
    private final Pose parkCtrl    = poseFactory.of(82.7055, 113.9435, 0);

    public class AutonPaths {
        // shoot1 -> first flower (long trip up the field; add control points if it hits anything)
        public Path shoot1ToFlower() {
            return line(shoot1, flower).linear(shoot1, flower);
        }

        // first flower -> other side (heading rotates 270 -> 90 on the way)
        public Path flowerToOtherSide() {
            return line(flower, otherSide).linear(flower, otherSide);
        }

        // other side -> the flower next to the first one
        public Path otherSideToFlower2() {
            return line(otherSide, flower2).linear(otherSide, flower2);
        }

        // second flower -> shoot2
        public Path flower2ToShoot2() {
            return curve(flower2, flowerBackCtrl, shoot2).linear(flower2, shoot2);
        }

        public Path shoot2park() {
            return curve(shoot2, parkCtrl, park).linear(shoot2, park);
        }
    }





    @Override
    public void init() {




        outtake = hardwareMap.get(DcMotorEx.class, "Outtake");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");


        flowerServo1 = hardwareMap.get(Servo.class, "flower1");
        flowerServo2 = hardwareMap.get(Servo.class, "flower2");


        voltage = hardwareMap.get(VoltageSensor.class, "Control Hub");

        gate = hardwareMap.get(Servo.class, "gate");


        outtake.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        transfer.setDirection(DcMotor.Direction.FORWARD);








        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);




        PIDFCoefficients pidfCoefficients1 =
                new PIDFCoefficients(44.5, 0, 0, 14.9469);


        PIDFCoefficients pidfCoefficients2 =
                new PIDFCoefficients(0, 0, 0, 15.5469);


        PIDFCoefficients pidfCoefficients3 =
                new PIDFCoefficients(25.3, 0, 0, 14.65);


        /*if (voltage.getVoltage() <= 12.25) {
            outtake.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    pidfCoefficients2
            );
        } else if (voltage.getVoltage() >= 13) {
            outtake.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    pidfCoefficients3
            );
        } else {
            outtake.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    pidfCoefficients1
            );
        }*/


        // Initialize scheduler
        Scheduler.reset();


        // Initialize follower
        follower = Constants.create(hardwareMap);
        follower.setPose(shoot1);
    }




    @Override
    public void start() {
        schedule(
                sequential(
                        shoot(),
                        follow(follower, paths.shoot1ToFlower()),
                        flowerIntake(),
                        follow(follower, paths.flowerToOtherSide()),
                        tip(),
                        follow(follower, paths.otherSideToFlower2()),
                        flowerIntake(),
                        follow(follower, paths.flower2ToShoot2()),
                        shoot(),
                        follow(follower, paths.shoot2park())
                )
        );


    }




    @Override
    public void loop() {


        follower.update();


        telemetry.addData("Voltage", voltage.getVoltage());
        telemetry.addData("isShootDone", isShootDone);
        telemetry.addData("velocity", outtake.getVelocity());



        telemetry.update();


        Scheduler.execute();
    }




    @Override
    public void stop() {


        Scheduler.reset();


        if (outtake != null) outtake.setPower(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);


    }



    public Command intakeGarden() {
        return sequential(
                instant(() -> {
                    intake.setPower(1);

                }),
                waitMs(5000),
                instant(() -> {
                    intake.setPower(-1);

                    isIntakeDone = true;
                })
        );
    }


    public Command shoot() {
        return sequential(
                // tuning from Comp2Auton: velocity control, 1425 ticks/s, transfer 0.65
                instant(() -> {
                    outtake.setVelocity(1425);
                    transfer.setPower(0.65);
                }),
                waitMs(2000),
                instant(() -> {
                    intake.setPower(1);
                    gate.setPosition(0.2);
                }),
                waitMs(5000),
                instant(() -> {
                    outtake.setVelocity(0);
                    transfer.setPower(0);
                    intake.setPower(0);
                    gate.setPosition(0.5);
                    isShootDone = true;
                } )
        );


    }


    // TODO: replace with whatever actually tips (servo/motor + positions + timing).
    public Command tip() {
        return sequential(
                instant(() -> gate.setPosition(0.2)),   // placeholder action
                waitMs(1000),
                instant(() -> gate.setPosition(0.5))
        );
    }


    public Command flowerIntake() {
        return sequential(
                instant(() -> flowerServo1.setPosition(0.4)),
                instant(() -> flowerServo2.setPosition(0.6)),
                instant(() -> intake.setPower(1)),
                waitMs(5000),
                instant(() -> flowerServo1.setPosition(1)),
                instant(() -> flowerServo2.setPosition(0))
        );
    }


}





