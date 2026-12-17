package org.firstinspires.ftc.teamcode.tele26;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.tea.RobotHardware;

/**
 * Position-controlled turret experiment based on the geometric approach in
 * Ezzzzzzzzzzra/STINGBOTICS-BIOBUZZ hardware/Turret.java.
 * Uses Electric Eagles Pinpoint pose and mechanical limits.
 */
@Configurable
@TeleOp(name = "Full Bot Sting Turret", group = "TeleOp")
public class StingTurretTeleOp extends OpMode {
    private final RobotHardware robot = new RobotHardware();

    public static double curTargetVelocity = -1500;
    public static double powerMult = 0.9;
    public static double startX = 84.0529, startY = 130.9288, startHeading = 270;
    public static double motorPPR = 1425.1;
    public static double gearRatio = 74.0 / 55.0;
    public static double turStartDeg = 0;
    public static double turMinDeg = -35, turMaxDeg = 23;
    public static double turMaxPow = 0.3;
    public static double hiveX = 81.4, hiveY = 88.5;

    // Optional reference-style near/far target selection. Coordinates must
    // be verified in our Pinpoint field frame before enabling.
    public static boolean useZoneTargets = false;
    public static boolean blueAlliance = true;
    public static double zoneBoundaryY = 70.75;
    public static double blueFarX = 84, blueFarY = 90;
    public static double blueCloseX = 84, blueCloseY = 51;
    public static double redFarX = 58, redFarY = 90;
    public static double redCloseX = 58, redCloseY = 51;

    private boolean aiming, lastTriangle;

    @Override
    public void init() {
        robot.initHardware(hardwareMap, telemetry);
        robot.turret.setPower(0);
        robot.turret.setDirection(DcMotorSimple.Direction.FORWARD);
        // As in fullBot2, the turret must be physically forward at INIT.
        robot.turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.turret.setTargetPosition(0);
        robot.turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, startX, startY,
                AngleUnit.DEGREES, startHeading));
        telemetry.addLine("Turret off by default; verify forward zero and limits.");
        telemetry.update();
    }

    @Override
    public void loop() {
        robot.pinpoint.update();
        robot.driveMecanum(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                gamepad1.right_stick_x * 0.8, powerMult);
        double intake = gamepad1.left_bumper ? 1 : gamepad1.left_trigger > 0.1 ? -1 : 0;
        robot.intake1.setPower(intake);
        robot.intake2.setPower(intake);
        robot.shooter.setVelocity(gamepad1.right_trigger > 0.1 ? curTargetVelocity : 0);

        if (gamepad1.triangle && !lastTriangle) aiming = !aiming;
        lastTriangle = gamepad1.triangle;

        Pose2D pose = robot.pinpoint.getPosition();
        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);
        double heading = pose.getHeading(AngleUnit.RADIANS);
        double gx = hiveX, gy = hiveY;
        if (useZoneTargets) {
            boolean far = y > zoneBoundaryY;
            gx = blueAlliance ? (far ? blueFarX : blueCloseX) : (far ? redFarX : redCloseX);
            gy = blueAlliance ? (far ? blueFarY : blueCloseY) : (far ? redFarY : redCloseY);
        }
        double ticksPerDegree = motorPPR * gearRatio / 360.0;
        double current = turStartDeg + robot.turret.getCurrentPosition() / ticksPerDegree;
        double dx = gx - x, dy = gy - y;
        double desired = Math.toDegrees(Math.atan2(dy, dx) - heading);
        boolean valid = Double.isFinite(desired) && Double.isFinite(ticksPerDegree)
                && ticksPerDegree > 0 && Double.isFinite(turStartDeg)
                && Double.isFinite(turMinDeg) && Double.isFinite(turMaxDeg)
                && turMinDeg >= -35 && turMaxDeg <= 23 && turMinDeg <= turMaxDeg
                && Double.isFinite(turMaxPow) && Math.hypot(dx, dy) > 0.01;
        double target = valid ? safeAngle(desired, current) : current;
        int targetTicks = robot.turret.getCurrentPosition();
        if (valid) {
            int minTicks = (int) Math.ceil((turMinDeg - turStartDeg) * ticksPerDegree);
            int maxTicks = (int) Math.floor((turMaxDeg - turStartDeg) * ticksPerDegree);
            if (minTicks <= maxTicks) {
                targetTicks = Range.clip((int) Math.round((target - turStartDeg) * ticksPerDegree),
                        minTicks, maxTicks);
            } else valid = false;
        }

        if (aiming && valid) {
            robot.turret.setTargetPosition(targetTicks);
            robot.turret.setPower(Range.clip(turMaxPow, 0, 0.8));
        } else {
            robot.turret.setPower(0);
        }

        telemetry.addData("Aiming", aiming);
        telemetry.addData("Valid target", valid);
        telemetry.addData("Pose", "%.1f, %.1f, %.1f", x, y, Math.toDegrees(heading));
        telemetry.addData("Goal", "%.1f, %.1f", gx, gy);
        telemetry.addData("Requested angle", "%.2f", wrap(desired));
        telemetry.addData("Limited target", "%.2f", target);
        telemetry.addData("Current angle", "%.2f", current);
        telemetry.addData("Target ticks", targetTicks);
        telemetry.addData("Current ticks", robot.turret.getCurrentPosition());
        telemetry.update();
    }

    private static double wrap(double angle) {
        return ((angle + 180) % 360 + 360) % 360 - 180;
    }

    private static double safeAngle(double desired, double current) {
        double wrapped = wrap(desired);
        double best = turMinDeg;
        double bestError = Double.POSITIVE_INFINITY;
        double bestTravel = Double.POSITIVE_INFINITY;
        // Evaluate equivalent angles and the nearest reachable mechanical stop.
        for (int turn = -1; turn <= 1; turn++) {
            double candidate = Range.clip(wrapped + 360 * turn, turMinDeg, turMaxDeg);
            double error = Math.abs(wrap(candidate - wrapped));
            double travel = Math.abs(candidate - current);
            if (error < bestError - 1e-9 ||
                    (Math.abs(error - bestError) <= 1e-9 && travel < bestTravel)) {
                best = candidate;
                bestError = error;
                bestTravel = travel;
            }
        }
        return best;
    }

    @Override
    public void stop() {
        robot.turret.setPower(0);
        robot.shooter.setVelocity(0);
        robot.intake1.setPower(0);
        robot.intake2.setPower(0);
        robot.driveMecanum(0, 0, 0, 0);
    }
}
