package org.firstinspires.ftc.teamcode.tele26;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.tea.RobotHardware;

// Drive motors

@Configurable

@TeleOp(name = "Full Bot 1", group = "TeleOp")

public class fullbot1 extends OpMode {

    RobotHardware robotHardware = new RobotHardware();

    // Shooter
    public static double curTargetVelocity = -1500;

    // Power multiplier for drive
    double powerMult = 0.9;

    @Override
    public void init() {
        robotHardware.initHardware(hardwareMap, telemetry);

        telemetry.addLine("Starting Pose: x, y, theta");


        // Initialize your hardware here
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        robotHardware.driveMecanum(
                -gamepad1.left_stick_y, gamepad1.left_stick_x,
                gamepad1.right_stick_x * 0.8, powerMult);

        if (gamepad1.left_bumper) {
            robotHardware.intake1.setPower(1);
            robotHardware.intake2.setPower(1);
        } else if (gamepad1.left_trigger > 0.1) {
            robotHardware.intake1.setPower(-1);
            robotHardware.intake2.setPower(-1);
        }
        else {
            robotHardware.intake1.setPower(0);
            robotHardware.intake2.setPower(0);
        }

        if (gamepad1.right_trigger > 0.1) {
            robotHardware.shooter.setVelocity(curTargetVelocity);
        } else {
            robotHardware.shooter.setVelocity(0);
        }

        double curVelocity1 = robotHardware.shooter.getVelocity();
        double error1 = curVelocity1 - curTargetVelocity;


        // Main loop logic here
        telemetry.addData("Status", "Running");
        telemetry.update();
    }
}
