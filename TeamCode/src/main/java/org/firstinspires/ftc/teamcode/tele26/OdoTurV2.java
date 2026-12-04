package org.firstinspires.ftc.teamcode.tele26;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.tea.RobotHardware;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Configurable
@TeleOp(name = "Tauha odor", group = "TeleOp")
public class OdoTurV2 extends OpMode {

    RobotHardware robotHardware = new RobotHardware();

    public static double curTargetVelocity = -1500;

    double powerMult = 0.9;

    // Hive position
    public static double hiveX = 81.4;
    public static double hiveY = 88.5;

    public static double startX = 84.0529;
    public static double startY = 130.9288;
    public static double startHeading = 270;

    // Turret PID
    public static double kP = 0.05;
    public static double kD = 0;

    //  wire limits in motor ticks
    // @TODO: tune using telemetry
    public static int turMinTicks = -186;
    public static int turMaxTicks = 122;

    static final double gearRatio = 74.0 / 55.0;
    // Ticks per motor rev for the turret motor
    public static double motorPPR = 1425.1;

    double currentTurretDeg = 0;

    private boolean aiming = false;
    private boolean lastTriangle = false;

    private final ElapsedTime pidTimer = new ElapsedTime();
    private double lastError = 0;
    private boolean firstRun = true;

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
            firstRun = true;
        }
        lastTriangle = triangle;

        // tauha method
        double currX = robotHardware.pinpoint.getPosX(DistanceUnit.INCH);
        double currY = robotHardware.pinpoint.getPosY(DistanceUnit.INCH);

        // FIX 1: heading is NOT negated (our Pinpoint frame is the same as the field frame)
        double currHeading = robotHardware.pinpoint.getHeading(AngleUnit.DEGREES);

        double dy = hiveY - currY;
        double dx = hiveX - currX;

        double turretDeg = getInDeg(robotHardware.turret.getCurrentPosition());
        currentTurretDeg = turretDeg + currHeading;

        double angle = Math.toDegrees(Math.atan2(dy, dx));
        double error = angle - currentTurretDeg;

        // FIX 2: wrap the error to -180..180 so it never takes the long way around
        while (error > 180) {
            error = error - 360;
        }
        while (error <= -180) {
            error = error + 360;
        }

        double pidVals = 0;
        if (aiming) {
            pidVals = runPid(error);
        }

        // if  angle beyond the turrets limit no power
        int turretTicks = robotHardware.turret.getCurrentPosition();
        boolean atMax = false;
        boolean atMin = false;

        if (turretTicks >= turMaxTicks && pidVals > 0) {
            pidVals = 0;
            atMax = true;
        }
        if (turretTicks <= turMinTicks && pidVals < 0) {
            pidVals = 0;
            atMin = true;
        }

        robotHardware.turret.setPower(pidVals);

        telemetry.addData("Aiming", aiming);
        telemetry.addData("At limit", atMax || atMin);
        telemetry.addData("Pose x (in)", "%.2f", currX);
        telemetry.addData("Pose y (in)", "%.2f", currY);
        telemetry.addData("Pose heading (deg)", "%.2f", currHeading);
        telemetry.addData("Turret angle (deg)", "%.2f", turretDeg);
        telemetry.addData("Turret ticks", turretTicks);
        telemetry.addData("Current angle (deg)", "%.2f", currentTurretDeg);
        telemetry.addData("Desired angle (deg)", "%.2f", angle);
        telemetry.addData("Error (deg)", "%.2f", error);
        telemetry.addData("PID vals", "%.3f", pidVals);
        telemetry.update();
    }

    private double runPid(double error) {
        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (dt <= 0) {
            dt = 0.02;
        }

        if (firstRun) {
            lastError = error;
            firstRun = false;
        }

        double derivative = (error - lastError) / dt;
        lastError = error;

        return kP * error + kD * derivative;
    }

    //  turret motor ticks into turret degrees
    public double getInDeg(int ticks) {
        double degPerTick = 360.0 / (motorPPR * gearRatio);
        return degPerTick * ticks;
    }

    //  target angle (deg) into ticks of the turret motor
    public int getInTicks(double targetAngle) {
        double ticksPerRev = motorPPR * gearRatio;
        return (int) (targetAngle * (ticksPerRev / 360));
    }

    // tauha method (normalize angles)
    public int normalizeAngle(int angle) {
        int normalizedAngle = angle % 360;
        int wrapped = normalizedAngle;
        if (angle > 330) {
            wrapped = normalizedAngle - 360;
        }

        if (wrapped == -360) {
            return 0;
        }

        return wrapped;
    }
}