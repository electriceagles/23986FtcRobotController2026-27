package org.firstinspires.ftc.teamcode.tele26;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Full Bot Odo Tur Field Centric", group = "TeleOp")
public class fullBot2FieldCentric extends fullBot2 {

    private static final double STICK_DEADBAND = 0.05;
    private static final double SETTLED_SPEED = 1.0; // inches per second
    private static final double SETTLED_TURN_RATE = Math.toRadians(5);
    private static final double MAX_HOLD_DISTANCE = 6.0; // inches
    private static final double MAX_HOLD_ANGLE = Math.toRadians(20);
    private static final double MAX_ASSIST_POWER = 0.20;

    private Mecanum drivetrain;
    private Foresight foresight;
    private Pose holdPose;
    private boolean assistArmed;
    private double driverForwardHeading = Double.NaN;
    private boolean lastResetButton;

    @Override
    public void init() {
        super.init();
        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        drivetrain.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        foresight = new Foresight(Constants.foresightConfig);
    }

    @Override
    public void stop() {
        if (drivetrain != null) {
            drivetrain.stop(true);
        }
    }

    @Override
    protected void drive(double heading) {
        GoBildaPinpointDriver pinpoint = robotHardware.pinpoint;
        if (!Double.isFinite(heading)
                || pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            passiveBrake("Pinpoint unavailable");
            return;
        }

        boolean resetButton = gamepad1.right_stick_button;
        if (Double.isNaN(driverForwardHeading) || (resetButton && !lastResetButton)) {
            driverForwardHeading = heading;
        }
        lastResetButton = resetButton;

        double relativeHeading = heading - driverForwardHeading;
        double cos = Math.cos(relativeHeading);
        double sin = Math.sin(relativeHeading);
        double fieldForward = -gamepad1.left_stick_y;
        double fieldRight = gamepad1.left_stick_x;
        double turnRight = gamepad1.right_stick_x;
        telemetry.addData("Drive heading (deg)", "%.1f", Math.toDegrees(Math.atan2(sin, cos)));

        if (Math.hypot(fieldForward, fieldRight) > STICK_DEADBAND
                || Math.abs(turnRight) > STICK_DEADBAND) {
            assistArmed = true;
            holdPose = null;

            double robotForward = fieldForward * cos - fieldRight * sin;
            double robotRight = fieldForward * sin + fieldRight * cos;
            // Pedro uses positive left strafe and counterclockwise turn.
            applyDrive(robotForward, -robotRight, -turnRight * 0.8, powerMult);
            telemetry.addData("Drive assist", "Manual");
            return;
        }

        if (assistArmed) {
            brakeAndHold(pinpoint, heading);
        } else {
            passiveBrake("Motor brake");
        }
    }

    private void brakeAndHold(GoBildaPinpointDriver pinpoint, double heading) {
        // The main loop has already updated Pinpoint. Use the same sample as turret aiming.
        double x = pinpoint.getPosX(DistanceUnit.INCH);
        double y = pinpoint.getPosY(DistanceUnit.INCH);
        double vx = pinpoint.getVelX(DistanceUnit.INCH);
        double vy = pinpoint.getVelY(DistanceUnit.INCH);
        double turnRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(vx)
                || !Double.isFinite(vy) || !Double.isFinite(turnRate)) {
            passiveBrake("Invalid Pinpoint sample");
            return;
        }

        Pose currentPose = new Pose(x, y, heading);
        Velocity velocity = new Velocity(vx, vy, turnRate);
        if (holdPose == null && velocity.linSpeed() <= SETTLED_SPEED
                && Math.abs(turnRate) <= SETTLED_TURN_RATE) {
            holdPose = currentPose;
        }

        if (holdPose != null && (currentPose.distance(holdPose) > MAX_HOLD_DISTANCE
                || Math.abs(Math.atan2(Math.sin(heading - holdPose.heading()),
                        Math.cos(heading - holdPose.heading()))) > MAX_HOLD_ANGLE)) {
            passiveBrake("Hold released after displacement");
            return;
        }

        // While moving, target the current pose so Pedro opposes the predicted
        // stopping displacement. Once settled, keep a fixed pose to resist pushes.
        Pose target = holdPose == null ? currentPose : holdPose;
        DrivePowers correction = foresight.calculateHold(
                drivetrain, target, MotionState.ofVelocity(currentPose, velocity), true, 0.0);
        applyDrive(correction.forward(), correction.strafe(), correction.turn(), MAX_ASSIST_POWER);
        telemetry.addData("Drive assist", holdPose == null ? "Braking" : "Holding");
    }

    private void passiveBrake(String status) {
        assistArmed = false;
        holdPose = null;
        drivetrain.applyDrive(DrivePowers.zero());
        telemetry.addData("Drive assist", status);
    }

    private void applyDrive(double forward, double left, double counterclockwise, double powerLimit) {
        if (!Double.isFinite(forward) || !Double.isFinite(left) || !Double.isFinite(counterclockwise)) {
            passiveBrake("Invalid drive command");
            return;
        }
        // The largest absolute wheel command is the sum of the three axis magnitudes.
        double wheelPeak = Math.abs(forward) + Math.abs(left) + Math.abs(counterclockwise);
        double scale = powerLimit / Math.max(1.0, wheelPeak);
        drivetrain.applyDrive(new DrivePowers(forward * scale, left * scale, counterclockwise * scale));
    }
}
