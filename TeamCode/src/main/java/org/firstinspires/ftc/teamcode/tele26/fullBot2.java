package org.firstinspires.ftc.teamcode.tele26;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.tea.RobotHardware;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Configurable
@TeleOp(name = "Full Bot Odo Tur", group = "TeleOp")
public class fullBot2 extends OpMode {

    RobotHardware robotHardware = new RobotHardware();

    public static double curTargetVelocity = -1500;

    double powerMult = 0.9;



    // Hive position in the same frame as the Pinpoint pose (inches)
    public static double hiveX = 81.4;
    public static double hiveY = 88.5;

    static final double gearRatio = 74.0 / 55.0;
    // Ticks per motor rev for the turret motor
    public static double motorPPR = 1425.1;

    // Turret angle (deg) when the encoder is reset in init(). 0 = pointing straight forward.
    public static double turStartDeg = 0.0;


    public static double turMinDeg = -35;   // clockwise limit
    public static double turMaxDeg = 23;   // counterclockwise limit


    public static double kP = 0;
    public static double kD = 0;
    public static double kF = 0.0;

    public static double startX = 84.0529;
    public static double startY = 130.9288;
    public static double startHeading = 270;
    public static double turMaxPow = 0.8;
    public static double deadbandDeg = 0.5;

    private boolean aiming = false;
    private boolean lastTriangle = false;
    private boolean needsPidReset = true;
    private double lastError = 0;
    private final ElapsedTime pidTimer = new ElapsedTime();

    @Override
    public void init() {
        robotHardware.initHardware(hardwareMap, telemetry);
        robotHardware.turret.setDirection(DcMotorSimple.Direction.FORWARD);


        robotHardware.turret.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        robotHardware.turret.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        robotHardware.pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, startX, startY, AngleUnit.DEGREES, startHeading));


        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }
    @Override
    public void start() {

        pidTimer.reset();
    }

    @Override
    public void loop() {
        // must be called every loop or the pose never updates
        //pose bc u cant trust tauha

        robotHardware.pinpoint.update();

        robotHardware.driveMecanum(
                -gamepad1.left_stick_y, gamepad1.left_stick_x,
                gamepad1.right_stick_x * 0.8, powerMult);

        if (gamepad1.left_bumper) {
            robotHardware.intake1.setPower(1);
            robotHardware.intake2.setPower(1);
        } else if (gamepad1.left_trigger > 0.1) {
            robotHardware.intake1.setPower(-1);
            robotHardware.intake2.setPower(-1);
        } else {
            robotHardware.intake1.setPower(0);
            robotHardware.intake2.setPower(0);
        }

        if (gamepad1.right_trigger > 0.1) {
            robotHardware.shooter.setVelocity(curTargetVelocity);
        } else {
            robotHardware.shooter.setVelocity(0);
        }

        boolean triangle = gamepad1.triangle;
        if (triangle && !lastTriangle) {
            aiming = !aiming;
            needsPidReset = true;
        }
        lastTriangle = triangle;

        Pose2D pose = robotHardware.pinpoint.getPosition();
        double robotX = pose.getX(DistanceUnit.INCH);
        double robotY = pose.getY(DistanceUnit.INCH);
        double heading = pose.getHeading(AngleUnit.RADIANS);

        double dx = hiveX - robotX;
        double dy = hiveY - robotY;
        double fieldAngle = Math.atan2(dy, dx);

        //direction to the hive relative to the robot, wrapped using the wrap func

        double desiredWrapped = wrap(fieldAngle - heading);

        double ticksPerRad = motorPPR * gearRatio / (2.0 * Math.PI);

        double current = Math.toRadians(turStartDeg) + robotHardware.turret.getCurrentPosition() / ticksPerRad;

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
        robotHardware.turret.setPower(power);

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
        if (dt <= 0 || dt > 0.25) dt = 0.02;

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
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    double getSafeTarget(double currentCumulative, double desiredWrapped) {
        double min = Math.toRadians(turMinDeg);
        double max = Math.toRadians(turMaxDeg);

        // shortest to desired tur deg
        double currentWrapped = wrap(currentCumulative);
        double delta = wrap(desiredWrapped - currentWrapped); //i did wrap so it takes shortest path

        // ideal target
        double target = currentCumulative + delta;

        // unwind by one full turn if target goes more than the max lim
        if (target > max) target -= 2 * Math.PI;
        if (target < min) target += 2 * Math.PI;

        // still outside the limits? so go to the nearest limit
        if (target > max || target < min) {
            double toMin = Math.abs(wrap(desiredWrapped - min));
            double toMax = Math.abs(wrap(desiredWrapped - max));

            target = (toMin < toMax) ? min : max;
        }

        return target;
    }
}