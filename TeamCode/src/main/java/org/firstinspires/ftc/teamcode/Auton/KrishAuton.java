package org.firstinspires.ftc.teamcode.Auton;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

public class KrishAuton extends OpMode {
    private Follower follower;

    private final PoseFactory p = PoseFactory.degrees();

    private final ElapsedTime shootTime = new ElapsedTime();

    private DcMotorEx outtake;
    private DcMotor intake;
    //
    private DcMotor transfer;

    private VoltageSensor voltage;

    private Servo gate;
    private Servo flowerServo1;
    private Servo flowerServo2;

    //startPose
    private final Pose startPose = new Pose(60, 12, 270);
    //flower1
    private final Pose flower1 = new Pose(48, 130, 90);
    //for startToFlower1
    private final Pose cp1 = new Pose(67, 108);
    //second shoot pose
    private final Pose shoot2 = new Pose(60, 130, 90);
    //for flowerToShoot2
    private final Pose cp2 = new Pose(60, 96);
    //flower2
    private final Pose flower2 = new Pose(15, 48, 180);
    //for shoot2ToFlower2
    private final Pose cp3 = new Pose(12, 78);
    //to pickup from flower2
    private final Pose flower2Pickup = new Pose(12.35, 47, 180);
    //for final shoot path (flower2toShoot3)
    private final Pose cp4 = new Pose(51, 52);
    //for final shoot path (same as above)
    private final Pose cp5 = new Pose(8, 88);
    //for park
    private final Pose park = new Pose(12, 120, 180);
    //for park
    private final Pose cp6 = new Pose(15, 90);

    public final Path shootToFlower() {return curve(startPose, cp1, flower1).linear(startPose.heading(), flower1.heading());}
    public final Path flowerToShoot2() {return curve(flower1, cp2, shoot2).constant(shoot2);}
    public final Path shoot2ToFlower2() {return curve(shoot2, cp3, flower2).linear(shoot2.heading(), flower2.heading());}
    public final Path flowerPickup() {return line(flower2, flower2Pickup).constant(flower2Pickup.heading());}
    public final Path flower2toShoot3() {return curve(flower2Pickup, cp4, cp5, shoot2).linear(flower2Pickup.heading(), shoot2.heading());}
    public final Path park() {return curve(shoot2, cp6, park).linear(shoot2.heading(), park.heading());}



    @Override
    public void init() {


    }

    @Override
    public void start() {

    }
//
    @Override
    public void stop() {

    }

    @Override
    public void loop() {

    }
}
