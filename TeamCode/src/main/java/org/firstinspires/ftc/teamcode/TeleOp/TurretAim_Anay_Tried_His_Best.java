package org.firstinspires.ftc.teamcode.TeleOp;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;


import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class TurretAim_Anay_Tried_His_Best  {

    public static double turret1Center = 0.5; //i think bruh change if wrong
    public static double turret2Center = 0.5;

    public static double wrapRestriction = 235;

    public static double turretRange = 360;

    public static void turretAim(Pose currentPose, Follower follower, Servo turret1, Servo turret2){
        double hiveX = 58;
        double hiveY = currentPose.y() > 72 ? 86 : 60;

        double targetHeading = 0;

        targetHeading = Math.atan2(86 - currentPose.y(), 58 - currentPose.x());


        double turn = targetHeading - currentPose.heading();
        turn = Math.toDegrees(Math.atan2(Math.sin(turn), Math.cos(turn)));

        if (turn >= wrapRestriction){
            turn = 360 - turn;
        }

        turret1.setPosition(turret1Center + turn / turretRange);
        turret2.setPosition(turret2Center + turn / turretRange);


    }
}
