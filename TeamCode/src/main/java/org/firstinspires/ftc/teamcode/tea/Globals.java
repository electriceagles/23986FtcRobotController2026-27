package org.firstinspires.ftc.teamcode.tea;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

/**
 * The Globals file is only for you guys to store all your variables.
 * Instead of making new tuning variables for anything you can store them here and just import from here.
 * Also makes tuning easier since if you change a variable here it'll change for all other files.
 *
 * Hope this makes your progress smoother and simpler.
*/
@Configurable
public class Globals {

    // Make sure to keep them public static so they can be imported easily
    // with static you don't have to initialize this file in any other file either.
    public static double P = 120.0400;
    public static double F = 14.9600; // These two variables are statically imported in RobotHardware just to let you know.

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

    // Feel free to add more variables here for anything else, I just added these as a starter
}
