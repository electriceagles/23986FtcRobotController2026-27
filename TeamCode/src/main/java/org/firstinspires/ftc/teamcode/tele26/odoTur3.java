package org.firstinspires.ftc.teamcode.tele26;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.tea.RobotHardware;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Configurable
@TeleOp(name = "Tauha odor 2", group = "TeleOp")
public class odoTur3 extends OpMode {

    RobotHardware robotHardware = new RobotHardware();

    public static double curTargetVelocity = -1500;

    double powerMult = 0.9;

    // Hive position
    public static double hiveX = 85;
    public static double hiveY = 70;

    public static double startX = 8.5;
    public static double startY = 8.3;
    public static double startHeading = 90;

    // Turret PID
    public static double kP = 0.06;
    public static double kD = 0.0005;

    //  wire limits in motor ticks
    // @TODO: tune using telemetry
    public static int turMinTicks = -186;
    public static int turMaxTicks = 122;

    // Start slowing the turret this many ticks before a limit
    public static int slowZoneTicks = 40;

    static final double gearRatio = 74.0 / 55.0;
    // Ticks per motor rev for the turret motor
    public static double motorPPR = 537.7;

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
        robotHardware.turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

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

        // Only aim while triangle is held down
        boolean triangle = gamepad1.triangle;
        aiming = triangle;
        if (triangle && !lastTriangle) {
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

        int turretTicks = robotHardware.turret.getCurrentPosition();
        double turretDeg = getInDeg(turretTicks);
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

        // ramp power down as the turret nears a limit, and cut it at the limit
        boolean atMax = false;
        boolean atMin = false;

        if (pidVals > 0) {
            int ticksToMax = turMaxTicks - turretTicks;
            if (ticksToMax <= 0) {
                pidVals = 0;
                atMax = true;
            } else if (ticksToMax < slowZoneTicks) {
                double scale = (double) ticksToMax / slowZoneTicks;
                pidVals = pidVals * scale;
            }
        }

        if (pidVals < 0) {
            int ticksToMin = turretTicks - turMinTicks;
            if (ticksToMin <= 0) {
                pidVals = 0;
                atMin = true;
            } else if (ticksToMin < slowZoneTicks) {
                double scale = (double) ticksToMin / slowZoneTicks;
                pidVals = pidVals * scale;
            }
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