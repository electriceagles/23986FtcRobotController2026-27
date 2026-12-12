package org.firstinspires.ftc.teamcode.auton.blue;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.tea.Globals;

@Autonomous
public class Blue1stAnd3rd extends OpMode {
    private DcMotor intake1, intake2;
    private DcMotorEx shooter;
    private Servo flower;
    public static double curTargetVelocity = -1530;
    public static double P = 121.25;
    public static double F = 16.5;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(86.3105, 132.498, 90);
    private final Pose toGarden = poseFactory.of(133.2518, 131.7759, 83.7046);
    private final Pose toGardenControl1 = poseFactory.of(98.2555, 106.5292, 0);
    private final Pose toGardenControl2 = poseFactory.of(131.3537, 114.5709, 0);
    private final Pose shot2 = poseFactory.of(87.0272, 132.5151, -89.4021);
    private final Pose shot2Control1 = poseFactory.of(130.988, 102.2096, 0);
    private final Pose shot2Control2 = poseFactory.of(87.3135, 105.0802, 0);
    private final Pose toFlowerStart = poseFactory.of(87.0272, 132.5151, 270);
    private final Pose toFlower = poseFactory.of(128.699, 95.7022, 0);
    private final Pose tip3Start = poseFactory.of(128.699, 95.7022, 0);
    private final Pose tip3 = poseFactory.of(86.8489, 132.641, 270);
    private final Pose park = poseFactory.of(132.8058, 44.9109, -62.3525);

    public Path toGarden() {
        return Paths.curve(start, toGardenControl1, toGardenControl2, toGarden).tangent();
    }

    public Path shot2() {
        return Paths.curve(toGarden, shot2Control1, shot2Control2, shot2).reverseTangent();
    }

    public Path toFlower() {
        return Paths.line(toFlowerStart, toFlower).linear(toFlowerStart, toFlower);
    }

    public Path tip3() {
        return Paths.line(tip3Start, tip3).linear(tip3Start, tip3);
    }

    public Path park() {
        return Paths.line(tip3, park).tangent();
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
                waitMs(50),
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

    private Command hold() {
        return sequential(
                //ToDo: Ask alliance partner how long their 2nd tip takes. Change waitMs value accordingly. 1000 is a placeholder
                instant(() -> waitMs(1000))
        );
    }
    public Command autoRoutine() {
        return sequential(
                shoot(),
                flowerDown().with(follow(follower, toGarden())),
                follow(follower, shot2()).with(flowerUp()),
                hold(),
                shoot(),
                flowerDown().with(follow(follower, toFlower())),
                follow(follower, tip3()).with(flowerUp()),
                shoot(),
                follow(follower, park())
        );
    }

    @Override
    public void start() {schedule(autoRoutine());}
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
    @Override
    public void init() {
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