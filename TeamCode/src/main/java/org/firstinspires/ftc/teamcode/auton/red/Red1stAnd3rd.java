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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.tea.Globals;

@Autonomous
public class Red1stAnd3rd extends OpMode {
    private DcMotor intake1, intake2;
    private DcMotorEx shooter;
    private Servo flower;
    public static double curTargetVelocity = -1530;
    public static double P = 121.25;
    public static double F = 16.5;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose shootToIntake = poseFactory.of(7.7702, 9.4771, 270);
    private final Pose shootToIntakeControl1 = poseFactory.of(30.1022, 55.5484, 0);
    private final Pose shootToIntakeControl2 = poseFactory.of(4.4532, 12.2752, 0);
    private final Pose intakeToShoot = poseFactory.of(55.911, 8.0474, 178.2989);
    private final Pose shoot2Flower = poseFactory.of(12.9439, 45.7778, 179.3301);
    private final Pose shoot2FlowerControl1 = poseFactory.of(38.4106, 45.48, 0);
    private final Pose flower2Shoot = poseFactory.of(55.9119, 9.0319, 90.2389);
    private final Pose flower2ShootControl1 = poseFactory.of(55.8316, 28.2808, 0);
    private final Pose parkStart = poseFactory.of(55.9119, 9.0319, 90);
    private final Pose park = poseFactory.of(10.6002, 92.378, 90);
    private final Pose parkControl1 = poseFactory.of(41.5698, 18.5279, 0);

    public Path shootToIntake() {
        return Paths.curve(start, shootToIntakeControl1, shootToIntakeControl2, shootToIntake).linear(start, shootToIntake);
    }

    public Path intakeToShoot() {
        return Paths.line(shootToIntake, intakeToShoot).reverseTangent();
    }

    public Path shoot2Flower() {
        return Paths.curve(intakeToShoot, shoot2FlowerControl1, shoot2Flower).tangent();
    }

    public Path flower2Shoot() {
        return Paths.curve(shoot2Flower, flower2ShootControl1, flower2Shoot).reverseTangent();
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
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
                flowerDown().with(follow(follower, shootToIntake())),
                follow(follower, intakeToShoot()).with(flowerUp()),
                hold(),
                shoot(),
                flowerDown().with(follow(follower, shoot2Flower())),
                follow(follower, flower2Shoot()).with(flowerUp()),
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