package org.firstinspires.ftc.teamcode.auton.blue;

import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.tea.Globals;
import org.firstinspires.ftc.teamcode.tea.RobotHardware;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous
public class solo2Blue extends OpMode {
    RobotHardware robotHardware = new RobotHardware();

    public static double curTargetVelocity = -1530;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(84, 130.9893, 270);
    private final Pose shootToFlower = poseFactory.of(128.8727, 94.2473, 0);
    private final Pose hive2Start = poseFactory.of(128.8727, 94.2473, 0);
    private final Pose hive2 = poseFactory.of(105.1581, 21.103, 125);
    private final Pose flower2Start = poseFactory.of(105.1581, 21.103, 115);
    private final Pose flower2 = poseFactory.of(92.6183, 12.5356, 280);
    private final Pose flower2Control1 = poseFactory.of(98.9901, 10.8261, 0);
    private final Pose flower2Control2 = poseFactory.of(96.8987, 26.8935, 0);
    private final Pose flower2Control3 = poseFactory.of(85.2747, 20.7623, 0);
    private final Pose tip2 = poseFactory.of(64.9706, 19.3818, 53.2484);
    private final Pose tip2Control1 = poseFactory.of(72.3754, 29.2974, 0);
    private final Pose parkStart = poseFactory.of(64.9706, 19.3818, 55);
    private final Pose park = poseFactory.of(127.0525, 24.0843, 0);

    public Path shootToFlower() {
        return Paths.line(start, shootToFlower).linear(start, shootToFlower);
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
                instant(() -> {
                    robotHardware.flower1.setPosition(0.7);
                    robotHardware.flower2.setPosition(0.7);
                }),
                instant(this::startIntake),
                waitMs(2000)
        );
    }
    private Command flowerUp() {
        return sequential(
                waitMs(50),
                instant(this::stopShooting),
                instant(() -> {
                    robotHardware.flower1.setPosition(0.0);
                    robotHardware.flower2.setPosition(0.0);
                })
        );
    }

    private Command shoot() {
        return sequential(
                instant(() -> follower.hold(follower.pose())),
                instant(() -> robotHardware.shooter.setVelocity(curTargetVelocity)),
                waitMs(1600),
                instant(() -> {
                    robotHardware.intake1.setPower(1);
                    robotHardware.intake2.setPower(1);
                }),
                waitMs(2000),
                instant(this::stopShooting)
        );
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shoot(),
                flowerDown().with(follow(follower, shootToFlower())),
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

        robotHardware.initHardware(hardwareMap, telemetry);
    }
    public void stopShooting() {
        robotHardware.intake1.setPower(0);
        robotHardware.intake2.setPower(0);
        robotHardware.shooter.setVelocity(0);
    }
    public void startIntake() {
        robotHardware.intake1.setPower(1);
        robotHardware.intake2.setPower(1);
    }
}