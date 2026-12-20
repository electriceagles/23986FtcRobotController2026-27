package org.firstinspires.ftc.teamcode.auton.red;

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

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.tea.Globals;
import org.firstinspires.ftc.teamcode.tea.RobotHardware;

@Autonomous
public class solo2Red extends OpMode {
    RobotHardware robotHardware = new RobotHardware();

    public static double curTargetVelocity = -1530;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose flower = poseFactory.of(12.4911, 46.7212, 180);
    private final Pose hive2Start = poseFactory.of(12.4911, 46.7212, 180);
    private final Pose hive2 = poseFactory.of(33.553, 120.8758, 305);
    private final Pose flower2Start = poseFactory.of(33.553, 120.8758, 305);
    private final Pose flower2 = poseFactory.of(48.1509, 128.4872, 90);
    private final Pose flower2Control1 = poseFactory.of(48.7846, 120.4325, 0);
    private final Pose tip2 = poseFactory.of(79.4232, 121.7402, -128.4808);
    private final Pose tip2Control1 = poseFactory.of(61.3498, 99.0032, 0);
    private final Pose park = poseFactory.of(12.5155, 114.8738, -174.1406);

    public Path flower() {
        return Paths.line(start, flower).linear(start, flower);
    }

    public Path hive2() {
        return Paths.line(hive2Start, hive2).linear(hive2Start, hive2);
    }

    public Path flower2() {
        return Paths.curve(flower2Start, flower2Control1, flower2).linear(flower2Start, flower2);
    }
    public Path tip2() {
        return Paths.curve(flower2, tip2Control1, tip2).reverseTangent();
    }

    public Path park() {
        return Paths.line(tip2, park).tangent();
    }
    private Command flowerDown() {
        return sequential(
                instant(() -> {
                    robotHardware.flower1.setPosition(0.515);
                    robotHardware.flower2.setPosition(0.515);
                }),
                instant(this::startIntake)
        );
    }
    private Command flowerUp() {
        return sequential(
                waitMs(50),
                instant(this::stopShooting),
                instant(() -> {
                    robotHardware.flower1.setPosition(0.15);
                    robotHardware.flower2.setPosition(0.15);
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
                waitMs(2200),
                instant(this::stopShooting)
        );
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shoot(),
                flowerDown().with(follow(follower, flower())),
                waitMs(2000),
                flowerUp().with(follow(follower, hive2())),
                shoot(),
                flowerDown().with(follow(follower, flower2())),
                waitMs(2000),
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
