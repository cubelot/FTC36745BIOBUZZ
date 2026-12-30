package org.firstinspires.ftc.teamcode.TeleOp;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;


import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Macro {


    public static void turnToHive(Pose currentPose, Follower follower) {
        double targetHeading = 0;
        if(currentPose.y() > 72) {
            targetHeading = Math.PI + Math.atan2(86 - currentPose.y(), 58 - currentPose.x());
        } else if (currentPose.y() <  72) {
            targetHeading = Math.PI + Math.atan2(60 - currentPose.y(), 58 - currentPose.x());
        }
        Pose turnPose = new Pose(currentPose.x(), currentPose.y(), targetHeading);
        follower.hold(turnPose);
    }
    public static void turretAim(Pose currentPose, Follower follower, Servo turret1, Servo turret2){
        double turret1Center = 0.5; //i think bruh change if wrong
        double turret2Center = 0.5;

        double wrapRestriction = 235;

        double turretRange = 360;
        double hiveX = 58;
        double hiveY = currentPose.y() > 72 ? 86 : 60;

        double targetHeading = 0;

        targetHeading = Math.atan2(hiveY - currentPose.y(), hiveX - currentPose.x());


        double turn = targetHeading - currentPose.heading();
        //
        //
        if (turn >= wrapRestriction){
            turn = 360 - turn;
        }

        turret1.setPosition(turret1Center + turn / turretRange);
        turret2.setPosition(turret2Center + turn / turretRange);



    }


}