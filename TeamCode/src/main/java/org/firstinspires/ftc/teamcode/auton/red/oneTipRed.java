package org.firstinspires.ftc.teamcode.auton.red;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.tea.Globals;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

@Configurable
@Autonomous
public class oneTipRed extends OpMode {

    private TelemetryManager telemetryM;
    private DcMotor intake1, intake2;
    private DcMotorEx shooter;
    public static double curTargetVelocity = -1530;
    public static double P = 121.25;
    public static double F = 16.5;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPose = poseFactory.of(56, 8, 90);
    private final Pose score = poseFactory.of(56, 10, 90);
    private final Pose park = poseFactory.of(11.5437, 93.7123, 114.4022);
    private final Pose parkControl1 = poseFactory.of(35.4339, 41.0518, 0);
    public Path score() {
            return line(startPose, score).linear(startPose, score);
        }
    public Path park() {
            return curve(score, parkControl1, park).tangent();
        }

    private Command shoot() {
            return sequential(
                    hold(follower, score),
                    instant(() -> shooter.setVelocity(curTargetVelocity)),
                    waitMs(1600),
                    instant(() -> {
                        intake1.setPower(1);
                        intake2.setPower(1);
                    }),
                    waitMs(2200),
                    instant(this::stopShooting)
            );
    }
    private void stopShooting() {
            intake1.setPower(0);
            intake2.setPower(0);
            shooter.setVelocity(0);
    }
    private Command autoRoutine() {
        return sequential(
            follow(follower, score()),
            shoot(),
            follow(follower, park())
        );
    }

    @Override
    public void start(){
        schedule(autoRoutine());
    }
    @Override
    public void loop(){
        follower.update();
        Scheduler.execute();

        telemetryM.addData("Target Velocity", curTargetVelocity);
        telemetryM.addData("Actual Velocity", shooter.getVelocity());
        telemetryM.update(telemetry);
    }
    @Override
    public void stop(){
        Scheduler.reset();
        stopShooting();
        Globals.autonEndPose = follower.pose();
    }
    @Override
    public void init(){

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake1 = hardwareMap.get(DcMotor.class, "intake1");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");

        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        intake2.setDirection(DcMotorSimple.Direction.REVERSE);
        intake1.setDirection(DcMotorSimple.Direction.REVERSE);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));

    }
}