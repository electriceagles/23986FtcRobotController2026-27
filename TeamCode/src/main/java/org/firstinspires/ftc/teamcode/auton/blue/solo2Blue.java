package org.firstinspires.ftc.teamcode.auton.blue;

import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.tea.Globals;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Command;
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

@Autonomous
public class solo2Blue extends OpMode {
    private DcMotor intake1, intake2;
    private DcMotorEx shooter;
    private Servo flower;
    public static double curTargetVelocity = -1530;
    public static double P = 121.25;
    public static double F = 16.5;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(84, 131.0145, 90);
    private final Pose start2shoot = poseFactory.of(84, 132, 270);
    private final Pose toFlowerStart = poseFactory.of(84, 132, 270);
    private final Pose toFlower = poseFactory.of(130, 94.9488, 0);
    private final Pose hive2Start = poseFactory.of(130, 94.9488, 0);
    private final Pose hive2 = poseFactory.of(105.1581, 21.103, 125);
    private final Pose flower2Start = poseFactory.of(105.1581, 21.103, 115);
    private final Pose flower2 = poseFactory.of(92.147, 12.8742, 280);
    private final Pose flower2Control1 = poseFactory.of(101.8621, 12.0928, 0);
    private final Pose flower2Control2 = poseFactory.of(89.3948, 28.6181, 0);
    private final Pose flower2Control3 = poseFactory.of(84.2432, 21.9366, 0);
    private final Pose tip2 = poseFactory.of(64.9706, 19.3818, 53.2484);
    private final Pose tip2Control1 = poseFactory.of(72.3754, 29.2974, 0);
    private final Pose parkStart = poseFactory.of(64.9706, 19.3818, 55);
    private final Pose park = poseFactory.of(127.0525, 24.0843, 0);

    public Path Start() {
        return Paths.line(start, start2shoot).constant(start2shoot);
    }

    public Path toFlower() {
        return Paths.line(toFlowerStart, toFlower).linear(toFlowerStart, toFlower);
    }

    public Path hive2() {
        return Paths.line(hive2Start, hive2).linear(hive2Start, hive2);
    }

    public Path flower2() {
        return Paths.curve(flower2Start, flower2Control1, flower2Control2, flower2Control3, flower2).linear(flower2Start, flower2);
    }

    public Path tip2() {
        return Paths.curve(flower2, tip2Control1, tip2).reverseTangent();
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }


    private Command flowerDown() {
        return sequential(
                instant(() -> flower.setPosition(0.5)),
                instant(this::startIntake),
                waitMs(2000)
        );
    }
    private Command flowerUp() {
        return sequential(
                waitMs(250),
                instant(this::stopShooting),
                instant(() -> flower.setPosition(0.0))
        );
    }

    private Command shoot() {
        return sequential(
                instant(() -> follower.hold(follower.pose())),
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

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, Start()),
                shoot(),
                flowerDown().with(follow(follower, toFlower())),
                flowerUp().with(follow(follower, hive2())),
                shoot(),
                flowerDown().with(follow(follower, flower2())),
                flowerUp().with(follow(follower, tip2())),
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
    }
    @Override
    public void stop(){
        Scheduler.reset();
        stopShooting();
        Globals.autonEndPose = follower.pose();

    }
    @Override
    public void init(){
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake1 = hardwareMap.get(DcMotor.class, "intake1");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");

        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);
        intake1.setDirection(DcMotorSimple.Direction.REVERSE);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));

        flower = hardwareMap.get(Servo.class, "flower");
    }
    public void stopShooting() {
        intake1.setPower(0);
        intake2.setPower(0);
        shooter.setVelocity(0);
    }
    public void startIntake() {
        intake1.setPower(1);
        intake2.setPower(1);
    }
}