package org.firstinspires.ftc.teamcode.auton.blue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.tea.Globals;
import org.firstinspires.ftc.teamcode.tea.RobotHardware;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

@Autonomous
public class oneTipBlue extends OpMode{

    RobotHardware robotHardware = new RobotHardware();

    public static double curTargetVelocity = -1530;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPose = poseFactory.of(85, 134, 270);
    private final Pose score = poseFactory.of(85, 132, 270);
    private final Pose park = poseFactory.of(132, 48, -75.8006);
    private final Pose parkControl1 = poseFactory.of(120, 96, 0);

    public Path score() {
        return line(startPose, score).linear(startPose, score);
    }
    public Path park() {
        return curve(score, parkControl1, park).tangent();
    }
    private Command shoot() {
        return sequential(
                hold(follower, score),
                instant(() -> robotHardware.shooter.setVelocity(curTargetVelocity)),
                waitMs(1600),
                instant(() -> {
                    robotHardware.intake1.setPower(1);
                    robotHardware.intake2.setPower(1);
                }),
                waitMs(2200),
                instant(this::stopShooting)
        );
    }

    private void stopShooting() {
        robotHardware.intake1.setPower(0);
        robotHardware.intake2.setPower(0);
        robotHardware.shooter.setVelocity(0);    }
    private Command autoRoutine(){
        return sequential(
                follow(follower, score()),
                shoot(),
                follow(follower, park())
        );
    }
    @Override
    public void init() {
        robotHardware.initHardware(hardwareMap, telemetry);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }
    @Override
    public void start() {
        schedule(autoRoutine());
    }
    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        stopShooting();
        Globals.autonEndPose = follower.pose();
    }
}