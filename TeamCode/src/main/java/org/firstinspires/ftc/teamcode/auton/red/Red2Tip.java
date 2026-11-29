package org.firstinspires.ftc.teamcode.auton.red;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

@Autonomous
public class Red2Tip extends OpMode {
    private DcMotor intake1, intake2;
    private DcMotorEx shooter;
    private Servo flower;

    public static double curTargetVelocity = -1500;
    public static double P = 120.0400;
    public static double F = 14.9600;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.7387, 9.0366, 90);
    private final Pose start2shoot = poseFactory.of(59.6555, 22.8272, 90);
    private final Pose toFlower = poseFactory.of(12.5366, 46.5442, 180);
    private final Pose hive2Start = poseFactory.of(12.5366, 46.5442, 180);
    private final Pose hive2 = poseFactory.of(47.3828, 118.4219, 290);
    private final Pose hive2Control1 = poseFactory.of(35.0334, 85.6985, 0);
    private final Pose flower2Start = poseFactory.of(47.3828, 118.4219, 270);
    private final Pose flower2 = poseFactory.of(46.3018, 126.9129, 90);
    private final Pose tip2Start = poseFactory.of(46.3018, 126.9129, 90);
    private final Pose tip2 = poseFactory.of(40.7017, 117.5168, 300);
    private final Pose toParkStart = poseFactory.of(40.7017, 117.5168, 180);
    private final Pose toPark = poseFactory.of(9.5334, 114.1308, 180);

    public Path start2shoot() {
        return Paths.line(start, start2shoot).constant(start2shoot);
    }

    public Path toFlower() {
        return Paths.line(start2shoot, toFlower).constant(toFlower);
    }

    public Path hive2() {
        return Paths.curve(hive2Start, hive2Control1, hive2).linear(hive2Start, hive2);
    }

    public Path flower2() {
        return Paths.line(flower2Start, flower2).linear(flower2Start, flower2);
    }

    public Path tip2() {
        return Paths.line(tip2Start, tip2).linear(tip2Start, tip2);
    }

    public Path toPark() {
        return Paths.line(toParkStart, toPark).linear(toParkStart, toPark);
    }

    private Command shoot() {
        return sequential(
                instant(() -> follower.hold(follower.pose())),
                instant(() -> shooter.setVelocity(curTargetVelocity)),
                waitMs(1500),
                instant(this::startIntake),
                waitMs(2500),
                instant(this::stopShooting)
        );
    }
    private void startIntake() {
        intake1.setPower(1);
        intake2.setPower(1);
    }

    private void stopIntake() {
        intake1.setPower(0);
        intake2.setPower(0);
    }

    private void stopShooting() {
        stopIntake();
        shooter.setVelocity(0);
    }

    private Command flowerDown() {
        return sequential(
                waitMs(500),
                instant(() -> {
                    flower.setPosition(0.5);
                    startIntake();
                }),
                waitMs(2500),
                instant(this::stopIntake)
        );
    }
    private Command flowerUp() {
        return sequential(
                waitMs(500),
                instant(() -> flower.setPosition(0))
        );
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, start2shoot()),
                shoot(),
                flowerDown().with(follow(follower, toFlower())),
                follow(follower, hive2()).with(flowerUp()),
                shoot(),
                flowerDown().with(follow(follower, flower2())),
                follow(follower, tip2()).with(flowerUp()),
                shoot(),
                follow(follower, toPark())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake1 = hardwareMap.get(DcMotor.class, "intake1");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");
        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(0);

        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);
        intake1.setDirection(DcMotorSimple.Direction.FORWARD);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));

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
    }
}
