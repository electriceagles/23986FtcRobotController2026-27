package org.firstinspires.ftc.teamcode.tea;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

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
        lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lf.setDirection(DcMotorSimple.Direction.REVERSE);

        lr = hardwareMap.get(DcMotorEx.class, "lr");
        lr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lr.setDirection(DcMotorSimple.Direction.REVERSE);

        rf = hardwareMap.get(DcMotorEx.class, "rf");
        rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rf.setDirection(DcMotorSimple.Direction.FORWARD);

        rr = hardwareMap.get(DcMotorEx.class, "rr");
        rr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rr.setDirection(DcMotorSimple.Direction.FORWARD);

        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake1.setDirection(DcMotorSimple.Direction.FORWARD);

        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);

        // Turret: encoder reset here, so the turret MUST be pointing straight forward at INIT
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setDirection(DcMotorEx.Direction.REVERSE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flower1 = hardwareMap.get(Servo.class, "flower1");
        flower2 = hardwareMap.get(Servo.class, "flower2");
        flower1.setDirection(Servo.Direction.FORWARD);
        flower2.setDirection(Servo.Direction.REVERSE);

        gate = hardwareMap.get(Servo.class, "gate");
        gate.setDirection(Servo.Direction.FORWARD);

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

    public void displayTelemetry(Telemetry telemetry) {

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
}
