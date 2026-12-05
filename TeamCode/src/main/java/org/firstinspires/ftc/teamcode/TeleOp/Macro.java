package org.firstinspires.ftc.teamcode.TeleOp;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;


import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Macro {
    public static void turnToHive(Pose currentPose, Follower follower) {
        //krish fait cette projet
        double targetHeading = 0;
        if(currentPose.y() > 72) {
            targetHeading = Math.PI + Math.atan2(86 - currentPose.y(), 58 - currentPose.x());
        } else if (currentPose.y() <  72) {
            targetHeading = Math.PI + Math.atan2(60 - currentPose.y(), 58 - currentPose.x());
        }
        Pose turnPose = new Pose(currentPose.x(), currentPose.y(), targetHeading);
        follower.hold(turnPose);
    }


}