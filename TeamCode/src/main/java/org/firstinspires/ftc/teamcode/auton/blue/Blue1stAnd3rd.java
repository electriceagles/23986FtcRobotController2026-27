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

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.tea.Globals;
import org.firstinspires.ftc.teamcode.tea.RobotHardware;

@Autonomous
public class Blue1stAnd3rd extends OpMode {

    RobotHardware robotHardware = new RobotHardware();

    public static double curTargetVelocity = -1530;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(86.3105, 132.498, 90);
    private final Pose toGarden = poseFactory.of(133.1997, 132.3732, 98.918);
    private final Pose toGardenControl1 = poseFactory.of(86.7203, 103.6068, 0);
    private final Pose toGardenControl2 = poseFactory.of(136.5434, 111.0647, 0);
    private final Pose shot2 = poseFactory.of(87.0272, 132.5151, -89.4021);
    private final Pose shot2Control1 = poseFactory.of(130.988, 102.2096, 0);
    private final Pose shot2Control2 = poseFactory.of(87.3135, 105.0802, 0);
    private final Pose toFlowerStart = poseFactory.of(87.0272, 132.5151, 270);
    private final Pose toFlower = poseFactory.of(128.6242, 94.7051, 0);
    private final Pose tip3Start = poseFactory.of(128.6242, 94.7051, 0);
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

    private Command hold() {
        return sequential(
                //ToDo: Ask alliance partner how long their 2nd tip takes. Change waitMs value accordingly. 1000 is a placeholder
                waitMs(1000)
        );
    }
    public Command autoRoutine() {
        return sequential(
                shoot(),
                flowerDown().with(follow(follower, toGarden())),
                waitMs(2000),
                follow(follower, shot2()).with(flowerUp()),
                hold(),
                shoot(),
                flowerDown().with(follow(follower, toFlower())),
                waitMs(2000),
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