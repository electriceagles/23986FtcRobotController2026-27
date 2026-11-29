package org.firstinspires.ftc.teamcode.tele26;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Full Bot Odo Tur Field Centric", group = "TeleOp")
public class fullBot2FieldCentric extends fullBot2 {

    private double driverForwardHeading = Double.NaN;
    private boolean lastResetButton;

    @Override
    protected void drive(double heading) {
        if (!Double.isFinite(heading)) {
            robotHardware.driveMecanum(0, 0, 0, powerMult);
            telemetry.addData("Field-centric drive", "Waiting for Pinpoint heading");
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

        // Pinpoint heading increases counterclockwise. Strafe power is positive to the robot's right.
        double robotForward = fieldForward * cos - fieldRight * sin;
        double robotRight = fieldForward * sin + fieldRight * cos;
        robotHardware.driveMecanum(robotForward, robotRight, gamepad1.right_stick_x * 0.8, powerMult);
        telemetry.addData("Drive heading (deg)", "%.1f", Math.toDegrees(Math.atan2(sin, cos)));
    }
}
