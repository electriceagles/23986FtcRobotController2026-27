package org.firstinspires.ftc.teamcode.tea;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
public class Globals {

    public static double kP = 1.6;
    public static double kD = 0.12;
    public static double kF = 0.0;
    public static double turMaxPow = 0.8;
    public static double deadbandDeg = 0.5;

    // Example values only. Replace all four with your measured Pedro coordinates.
    public static double redLowYGoalX = 58;
    public static double redLowYGoalY = 58;
    public static double redHighYGoalX = 58;
    public static double redHighYGoalY = 85;

    public static double blueLowYGoalX = 83;
    public static double blueLowYGoalY = 55;
    public static double blueHighYGoalX = 83;
    public static double blueHighYGoalY = 85;

    // Starting values for a Pedro field with Y running from 0 to 144 inches.
    public static double goalSwitchY = 72.0;
    public static double goalSwitchBufferInches = 6.0;
    public static Pose autonEndPose = null;    //auton stop function js needs to add: Globals.autonEndPose = follower.pose();
    //in teleop, initialize with: follower.setPose(Globals.autonEndPose);  and follower.update();

}
