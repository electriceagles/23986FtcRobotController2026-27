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
public class Blue2ndTip extends OpMode {

    RobotHardware robotHardware = new RobotHardware();


    public static double curTargetVelocity = -1530;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(79.6601, 7.501, 0);
    private final Pose toFlower = poseFactory.of(83.8988, 7.4493, 0);
    private final Pose tip2 = poseFactory.of(80.0822, 7.4532, -0.0577);
    private final Pose parkStart = poseFactory.of(80.0822, 7.4532, 0);
    private final Pose park = poseFactory.of(128.302, 23.3022, 0);
    private final Pose parkControl1 = poseFactory.of(84.1094, 22.3742, 0);

    public Path toFlower() {
        return Paths.line(start, toFlower).linear(start, toFlower);
    }

    public Path tip2() {
        return Paths.line(toFlower, tip2).reverseTangent();
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }
    private Command flowerDown() {
        return sequential(
                instant(() -> {
                    robotHardware.flower1.setPosition(0.5);
                    robotHardware.flower2.setPosition(0.5);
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
                    robotHardware.flower1.setPosition(0);
                    robotHardware.flower2.setPosition(0);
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
                //ToDo: Ask alliance partner how long their 1st tip takes. Change waitMs value accordingly. 8000 is a placeholder
                instant(() -> waitMs(8000))
        );
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                hold(),
                shoot(),
                flowerDown().with(follow(follower, toFlower())),
                follow(follower, tip2()).with(flowerUp()),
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