package org.firstinspires.ftc.teamcode.tele26;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Configurable
@TeleOp(name = "Full Bot pp Odo Tur (Blue)", group = "TeleOp")
public class fullBot2 extends OpMode {

    DcMotorEx lf, lr, rf, rr;
    DcMotorEx turret;
    DcMotorEx shooter;
    DcMotorEx intake1, intake2;

    public static double curTargetVelocity = -1500;
    public static double P = 120.0400;
    public static double F = 14.9600;

    // pose from pedro files
    private Follower follower;

    double powerMult = 0.9;

    // lifted these coords from pp visualizer
    public static double hiveX = 84.6;
    public static double hiveY = 70;

    static final double gearRatio = 140.0 / 32.0;
    // ticks per rev for the turret motor
    public static double motorPPR = 1425.1;

    // Turret angle (deg) when the encoder is reset in init(). 0 = pointing straight forward.
    public static double turStartDeg = 0.0;

    public static double turMinDeg = -90;   // clockwise limit
    public static double turMaxDeg = 190;   // counterclockwise limit

    public static double kP = 1.6;
    public static double kD = 0.12;
    public static double kF = 0.0;
    public static double turMaxPow = 0.8;
    public static double deadbandDeg = 0.5; // like the error bars basically its allowed to be within 0.5 deg

    private boolean aiming = false;
    private boolean lastTriangle = false;
    private boolean needsPidReset = true;
    private double lastError = 0;
    private final ElapsedTime pidTimer = new ElapsedTime();

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        lf = hardwareMap.get(DcMotorEx.class, "lf");
        lr = hardwareMap.get(DcMotorEx.class, "lr");
        rf = hardwareMap.get(DcMotorEx.class, "rf");
        rr = hardwareMap.get(DcMotorEx.class, "rr");

        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        intake1.setDirection(DcMotorSimple.Direction.FORWARD);
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);


        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setDirection(DcMotorEx.Direction.REVERSE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));

        // Start pose= x=56, y=8, head 90 deg. this is like bottom left of fioeld
        follower.setPose(PoseFactory.degrees().of(56, 8, 90));

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        pidTimer.reset();
    }

    @Override
    public void loop() {
        //  pose updates
        follower.update();

        double x = gamepad1.left_stick_x;
        double y = -gamepad1.left_stick_y;
        double rx = -gamepad1.right_stick_x;
        lf.setPower((y + x - rx * 0.8) * powerMult);
        rf.setPower((y - x + rx * 0.8) * powerMult);
        lr.setPower((y - x - rx * 0.8) * powerMult);
        rr.setPower((y + x - rx * 0.8) * powerMult);

        if (gamepad1.left_bumper) {
            intake1.setPower(1);
            intake2.setPower(1);
        } else if (gamepad1.left_trigger > 0.1) {
            intake1.setPower(-1);
            intake2.setPower(-1);
        } else {
            intake1.setPower(0);
            intake2.setPower(0);
        }

        if (gamepad1.right_trigger > 0.1) {
            shooter.setVelocity(curTargetVelocity);
        } else {
            shooter.setVelocity(0);
        }

        boolean triangle = gamepad1.triangle;
        if (triangle && !lastTriangle) {
            aiming = !aiming;
            needsPidReset = true;
        }
        lastTriangle = triangle;

        Pose pose = follower.pose();
        double robotX = pose.x();
        double robotY = pose.y();
        double heading = pose.heading();

        double dx = hiveX - robotX;
        double dy = hiveY - robotY;
        double fieldAngle = Math.atan2(dy, dx);

        double ticksPerRad = (motorPPR * gearRatio) / (2.0 * Math.PI);
        double current = Math.toRadians(turStartDeg) + turret.getCurrentPosition() / ticksPerRad;

        //direction to the hive relative to the robot, wrapped using the wrap func
        double desiredWrapped = wrap(fieldAngle - heading);

        double desired = getSafeTarget(current, desiredWrapped);

        double error = desired - current;

        double power = 0;
        if (aiming) {
            power = pid(error);
        }

        double minRad = Math.toRadians(turMinDeg);
        double maxRad = Math.toRadians(turMaxDeg);
        boolean atMax = current >= maxRad && power > 0;
        boolean atMin = current <= minRad && power < 0;
        if (atMax || atMin) {
            power = 0;
        }
        turret.setPower(power);

        telemetry.addData("Aiming", aiming);
        telemetry.addData("Robot x,y,hdg", "%.1f, %.1f, %.1f", robotX, robotY, Math.toDegrees(heading));
        telemetry.addData("Desired turret deg", "%.1f", Math.toDegrees(desired));
        telemetry.addData("Current turret deg", "%.1f", Math.toDegrees(current));
        telemetry.addData("Error deg", "%.2f", Math.toDegrees(error));
        telemetry.addData("Turret power", "%.2f", power);
        telemetry.addData("At limit", atMax || atMin);
        telemetry.update();
    }

    private double pid(double error) {
        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (dt <= 0 || dt > 0.25) {
            dt = 0.02;
        }

        if (needsPidReset) {
            lastError = error;
            needsPidReset = false;
        }

        if (Math.abs(error) < Math.toRadians(deadbandDeg)) {
            lastError = error;
            return 0;
        }

        double derivative = (error - lastError) / dt;
        lastError = error;

        double out = kP * error + kD * derivative + kF * Math.signum(error);
        return Range.clip(out, -turMaxPow, turMaxPow);
    }

    private static double wrap(double a) {
        while (a > Math.PI) {
            a = a - 2 * Math.PI;
        }
        while (a <= -Math.PI) {
            a = a + 2 * Math.PI;
        }
        return a;
    }

// this thing is super complicated and i pieced tg it w reddit posts
    private static double getSafeTarget(double currentCumulative, double desiredWrapped) {
        double min = Math.toRadians(turMinDeg);
        double max = Math.toRadians(turMaxDeg);

        // shortest to desired tur deg
        double currentWrapped = wrap(currentCumulative);
        double delta = wrap(desiredWrapped - currentWrapped); //i did wrap so it takes shortest path

        // ideal target
        double target = currentCumulative + delta;

        // unwind by one full turn if target goes more than the max lim
        if (target > max) {
            target = target - 2 * Math.PI;
        } else if (target < min) {
            target = target + 2 * Math.PI;
        }

        // still outside the limits? so go to the nearest limit
        if (target > max || target < min) {
            double distToMin = Math.abs(wrap(desiredWrapped - min));
            double distToMax = Math.abs(wrap(desiredWrapped - max));
            if (distToMin <= distToMax) {
                target = min;
            } else {
                target = max;
            }
        }

        return target;
    }
}