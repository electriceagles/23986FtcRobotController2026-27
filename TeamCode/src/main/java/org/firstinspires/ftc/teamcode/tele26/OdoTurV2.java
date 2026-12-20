package org.firstinspires.ftc.teamcode.tele26;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.tea.RobotHardware;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Configurable
@TeleOp(name = "TELEOP BLUE", group = "TeleOp")
public class OdoTurV2 extends OpMode {

    RobotHardware robotHardware = new RobotHardware();
    public static double open = 0.515;
    public static double close = 0.15;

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

    // Turret angle limits (degrees, relative to the robot's front)
    // If the hive needs more than this, the turret goes to the limit and stops
    public static double turMinDeg = -60;
    public static double turMaxDeg = 23;

    // Start slowing the turret this many degrees before a limit
    public static double slowZoneDeg = 7.5;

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
        // Do not inherit an encoder mode from a previous OpMode or coast on release.
        robotHardware.intake1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robotHardware.intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robotHardware.intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robotHardware.intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robotHardware.intake1.setPower(0);
        robotHardware.intake2.setPower(0);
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

        //reset position/relocalize

        if (gamepad1.cross){
            robotHardware.pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 70, 70, AngleUnit.DEGREES, 90));
        }

        // Hold bumper to outtake; hold trigger to intake. Release both to stop.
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

        if (gamepad1.circle) {
            robotHardware.flower1.setPosition(open); // Open
            robotHardware.flower2.setPosition(open);
        } else {
            robotHardware.flower1.setPosition(close); // Close
            robotHardware.flower2.setPosition(close);
        }

        if (gamepad1.square) {
            robotHardware.gate.setPosition(0); // Open
        } else {
            robotHardware.gate.setPosition(0.5); // Close
        }

        // Triangle toggles aiming on and off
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

        int turretTicks = robotHardware.turret.getCurrentPosition();
        double turretDeg = getInDeg(turretTicks);
        currentTurretDeg = turretDeg + currHeading;

        // field angle from the robot to the hive
        double angle = Math.toDegrees(Math.atan2(dy, dx));

        // angle the turret needs, relative to the robot
        double desiredTurretDeg = wrapDeg(angle - currHeading);

        // if the hive is outside the allowed angle range, aim at the nearest limit instead
        double targetTurretDeg = desiredTurretDeg;
        boolean targetClamped = false;

        if (desiredTurretDeg > turMaxDeg || desiredTurretDeg < turMinDeg) {
            targetClamped = true;
            double distToMax = Math.abs(wrapDeg(desiredTurretDeg - turMaxDeg));
            double distToMin = Math.abs(wrapDeg(desiredTurretDeg - turMinDeg));
            if (distToMax <= distToMin) {
                targetTurretDeg = turMaxDeg;
            } else {
                targetTurretDeg = turMinDeg;
            }
        }

        // both values are inside the turret's range, so no wrapping is needed here
        double error = targetTurretDeg - turretDeg;

        double pidVals = 0;
        if (aiming) {
            pidVals = runPid(error);
        }

        // safety: ramp power down as the turret nears a limit, and cut it at the limit
        boolean atMax = false;
        boolean atMin = false;

        if (pidVals > 0) {
            double degToMax = turMaxDeg - turretDeg;
            if (degToMax <= 0) {
                pidVals = 0;
                atMax = true;
            } else if (degToMax < slowZoneDeg) {
                double scale = degToMax / slowZoneDeg;
                pidVals = pidVals * scale;
            }
        }

        if (pidVals < 0) {
            double degToMin = turretDeg - turMinDeg;
            if (degToMin <= 0) {
                pidVals = 0;
                atMin = true;
            } else if (degToMin < slowZoneDeg) {
                double scale = degToMin / slowZoneDeg;
                pidVals = pidVals * scale;
            }
        }

        robotHardware.turret.setPower(pidVals);

        telemetry.addData("Aiming", aiming);
        telemetry.addData("Pose x (in)", "%.2f", currX);
        telemetry.addData("Pose y (in)", "%.2f", currY);
        telemetry.addData("Pose heading (deg)", "%.2f", currHeading);
        telemetry.addData("Turret angle (deg)", "%.2f", turretDeg);
        telemetry.addData("Desired turret (deg)", "%.2f", targetTurretDeg);
        telemetry.addData("Current turret (deg)", "%.2f", currentTurretDeg);
        telemetry.addData("Error (deg)", "%.2f", error);
        telemetry.addData("PID vals", "%.3f", pidVals);
        telemetry.update();
    }

    @Override
    public void stop() {
        robotHardware.intake1.setPower(0);
        robotHardware.intake2.setPower(0);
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

    // wrap an angle into -180..180
    private double wrapDeg(double deg) {
        double wrapped = deg;
        while (wrapped > 180) {
            wrapped = wrapped - 360;
        }
        while (wrapped <= -180) {
            wrapped = wrapped + 360;
        }
        return wrapped;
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
