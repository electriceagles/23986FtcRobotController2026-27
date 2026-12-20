package org.firstinspires.ftc.teamcode.tea;


import static org.firstinspires.ftc.teamcode.tea.Globals.F;
import static org.firstinspires.ftc.teamcode.tea.Globals.P;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Configurable
public class RobotHardware {

    public DcMotorEx lf, lr, rf, rr;
    public DcMotorEx turret;
    public DcMotorEx shooter;
    public DcMotorEx intake1, intake2;

    public Servo flower1, flower2, gate;

    public GoBildaPinpointDriver pinpoint;
    public static double P = 132.1200;
    public static double F = 16.2000;

    public void initHardware(HardwareMap hardwareMap, Telemetry telemetry) {
        lf = hardwareMap.get(DcMotorEx.class, "lf");
        lr = hardwareMap.get(DcMotorEx.class, "lr");
        rf = hardwareMap.get(DcMotorEx.class, "rf");
        rr = hardwareMap.get(DcMotorEx.class, "rr");

        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lr.setDirection(DcMotorSimple.Direction.REVERSE);
        rf.setDirection(DcMotorSimple.Direction.FORWARD);
        rr.setDirection(DcMotorSimple.Direction.FORWARD);

        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        intake1.setDirection(DcMotorSimple.Direction.REVERSE);
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);
        // Do not inherit an encoder mode from a previous OpMode or coast on release.
        intake1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake1.setPower(0);
        intake2.setPower(0);

        flower1 = hardwareMap.get(Servo.class, "flower1");
        flower2 = hardwareMap.get(Servo.class, "flower2");
        flower1.setDirection(Servo.Direction.FORWARD);
        flower2.setDirection(Servo.Direction.REVERSE);

        gate = hardwareMap.get(Servo.class, "gate");
        gate.setDirection(Servo.Direction.FORWARD);

        // Turret: encoder reset here, so the turret MUST be pointing straight forward at INIT
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setDirection(DcMotorEx.Direction.REVERSE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F)); // P and F are static imports from the file "Global"

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setOffsets(3.4151146355576403, -0.40707573177307615, DistanceUnit.INCH);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    public void driveMecanum(double forward, double strafe, double turn, double powerMultiplier) {
        double lfPower = forward + strafe + turn;
        double rfPower = forward - strafe - turn;
        double lrPower = forward - strafe + turn;
        double rrPower = forward + strafe - turn;

        double maxPower = Math.max(1.0, Math.max(
                Math.max(Math.abs(lfPower), Math.abs(rfPower)),
                Math.max(Math.abs(lrPower), Math.abs(rrPower))));

        lf.setPower(lfPower / maxPower * powerMultiplier);
        rf.setPower(rfPower / maxPower * powerMultiplier);
        lr.setPower(lrPower / maxPower * powerMultiplier);
        rr.setPower(rrPower / maxPower * powerMultiplier);
    }

    // vertical = -gamepad1.left_stick_y
    // horizontal = gamepad1.left_stick_x
    // pivot = gamepad1.right_stick_x
    public void driveTest(double vertical, double horizontal, double pivot) {
        rf.setPower(((vertical - horizontal) - pivot) * 0.8); // 0.8 is powermultiplier
        rr.setPower(((vertical + horizontal) - pivot) * 0.8);
        lf.setPower((vertical + horizontal + pivot) * 0.8);
        lr.setPower(((vertical - horizontal) + pivot) * 0.8);
    }
}
