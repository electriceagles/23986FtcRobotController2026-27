package org.firstinspires.ftc.teamcode.tele26;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.tea.RobotHardware;

@TeleOp(name = "basic drive", group = "TeleOp")
public class basic extends OpMode {
    RobotHardware robotHardware = new RobotHardware();

    // Power multiplier for drive
    double powerMult = 0.9;

    @Override
    public void init() {
        robotHardware.initHardware(hardwareMap, telemetry);
    }

    @Override
    public void loop() {

        double y = gamepad1.left_stick_y;
        double x = -gamepad1.left_stick_x;
        double rx = -gamepad1.right_stick_x;

        robotHardware.lf.setPower((y + x + rx * 0.8) * powerMult);
        robotHardware.rf.setPower((y - x - rx * 0.8) * powerMult);
        robotHardware.lr.setPower((y - x + rx * 0.8) * powerMult);
        robotHardware.rr.setPower((y + x - rx * 0.8) * powerMult);
    }
}