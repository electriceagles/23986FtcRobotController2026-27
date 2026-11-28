package org.firstinspires.ftc.teamcode.tele26;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.teamcode.tea.RobotHardware;

// Drive motors

@Configurable

@TeleOp(name = "Full Bot LimeLight", group = "TeleOp")
public class fullBotLL extends OpMode {

    DcMotorEx lf, lr, rf, rr;
    DcMotorEx turret;
    DcMotorEx shooter;
    DcMotorEx intake1, intake2;
    Limelight3A limelight;

    public double tx = 0;
    public double ty = 0;
    public double lastError = 0;

    // PD control constants
    public static double kP = 0.02;
    public static double kD = 0.002;



    private ElapsedTime timer = new ElapsedTime();



    // Shooter
    public static double curTargetVelocity = -1500;


    public static double P = 120.0400;
    public static double F = 14.9600;

    // Odometry
    GoBildaPinpointDriver pinpoint;

    // Power multiplier for drive
    double powerMult = 0.9;

    @Override
    public void init() {

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(2);

        RobotHardware robotHardware = new RobotHardware();
        robotHardware.initHardware(hardwareMap, telemetry);
        lf = robotHardware.lf;
        lr = robotHardware.lr;
        rf = robotHardware.rf;
        rr = robotHardware.rr;
        intake1 = robotHardware.intake1;
        intake2 = robotHardware.intake2;
        shooter = robotHardware.shooter;
        turret = robotHardware.turret;
        pinpoint = robotHardware.pinpoint;

        telemetry.addLine("Starting Pose: x, y, theta");


        // Initialize your hardware here
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void loop() {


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
        }
        else {
            intake1.setPower(0);
            intake2.setPower(0);
        }

        if (gamepad1.right_trigger > 0.1) {
            shooter.setVelocity(curTargetVelocity);
        } else {
            shooter.setVelocity(0);
        }

        double curVelocity1 = shooter.getVelocity();
        double error1 = curVelocity1 - curTargetVelocity;


        if (gamepad1.triangle) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                tx = result.getTx();
                ty = result.getTy();

                double errorChange = tx - lastError;
                double derivative = errorChange / Math.max(timer.seconds(), 0.01); // prevent divide by zero
                double motorPower = -((tx * kP) + (derivative * kD));

                // clamp motor power
                motorPower = Math.max(-0.7, Math.min(0.7, motorPower));
                turret.setPower(motorPower);

                lastError = tx;
                timer.reset();
            } else {
                turret.setPower(0);
                lastError = 0;
                timer.reset();
            }
        } else {
            turret.setPower(0);
            lastError = 0;
            timer.reset();
        }


        // Main loop logic here
        telemetry.addData("Status", "Running");
        telemetry.update();
    }
}
