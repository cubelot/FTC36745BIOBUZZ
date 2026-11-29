package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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

    @Override
    public void init() {


    }

    @Override
    public void start() {

    }

    @Override
    public void stop() {

    }

    @Override
    public void loop() {

    }
}
