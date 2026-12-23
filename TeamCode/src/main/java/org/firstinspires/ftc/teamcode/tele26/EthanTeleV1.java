package org.firstinspires.ftc.teamcode.tele26;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.helpers.ShotTable;
import org.firstinspires.ftc.teamcode.helpers.*;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.tea.Globals;
import org.firstinspires.ftc.teamcode.tea.RobotHardware;

@TeleOp(name = "EthanTele", group = "TeleOp")
public class EthanTeleV1 extends OpMode {
    private enum Alliance { RED, BLUE }

    RobotHardware robotHardware = new RobotHardware();
    private final ShotTable redLowYShots = ShotTable.redLowY();
    private final ShotTable redHighYShots = ShotTable.redHighY();
    private final ShotTable blueLowYShots = ShotTable.blueLowY();
    private final ShotTable blueHighYShots = ShotTable.blueHighY();

    private PinpointLocalizer localizer;
    private Alliance alliance = Alliance.BLUE;
    private boolean startingPoseSet;
    private boolean useHighYGoal;

    @Override
    public void init() {
        robotHardware.initHardware(hardwareMap, telemetry);
        robotHardware.gate.setPosition(0.5); // Closed position from OdoTurV2.
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) {
            alliance = Alliance.BLUE;
        } else if (gamepad1.dpad_right) {
            alliance = Alliance.RED;
        }

        telemetry.addData("Alliance", alliance);
        telemetry.addLine("D-pad left: Blue | D-pad right: Red");
        telemetry.update();
    }

    @Override
    public void start() {
        Pose startingPose = Globals.autonEndPose;
        Globals.autonEndPose = null; // Use the saved pose once.

        startingPoseSet = startingPose != null;
        if (startingPoseSet) {
            localizer.setPose(startingPose);
            useHighYGoal = startingPose.y() >= Globals.goalSwitchY;
        }
    }

    @Override
    public void loop() {
        localizer.update();
        robotHardware.driveMecanum(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                gamepad1.right_stick_x * 0.8, 0.9);

        if (!startingPoseSet) {
            telemetry.addLine("Set startX, startY, and startHeadingDeg to test aiming.");
            telemetry.update();
            return;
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

        if (gamepad1.right_trigger > 0.1 && shot != null) {
            robotHardware.shooter.setVelocity(shot.curTargetVelocity);
        } else {
            robotHardware.shooter.setVelocity(0);
        }

        /*if (gamepad2.circle) {
            robotHardware.flower1.setPosition(open); // Open
            robotHardware.flower2.setPosition(open);
        } else {
            robotHardware.flower1.setPosition(close); // Close
            robotHardware.flower2.setPosition(close);
        }
*/
        if (gamepad1.square) {
            robotHardware.gate.setPosition(0); // Open
        } else {
            robotHardware.gate.setPosition(0.5); // Close
        }

        Pose pose = localizer.pose();
        Vector2D velocity = localizer.velocity().toVector2D();

        if (pose.y() > Globals.goalSwitchY + Globals.goalSwitchBufferInches) {
            useHighYGoal = true;
        } else if (pose.y() < Globals.goalSwitchY - Globals.goalSwitchBufferInches) {
            useHighYGoal = false;
        }

        double targetX;
        double targetY;
        ShotTable table;

        if (alliance == Alliance.RED) {
            targetX = useHighYGoal ? Globals.redHighYGoalX : Globals.redLowYGoalX;
            targetY = useHighYGoal ? Globals.redHighYGoalY : Globals.redLowYGoalY;
            table = useHighYGoal ? redHighYShots : redLowYShots;
        } else {
            targetX = useHighYGoal ? Globals.blueHighYGoalX : Globals.blueLowYGoalX;
            targetY = useHighYGoal ? Globals.blueHighYGoalY : Globals.blueLowYGoalY;
            table = useHighYGoal ? blueHighYShots : blueLowYShots;
        }

        SotM.Aim aim = SotM.aimWhileMoving(
                pose, velocity.x(), velocity.y(), targetX, targetY, table);
        ShotTable.Shot shot = aim == null ? null : table.lookup(aim.rangeInches);

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Opening", useHighYGoal ? "High-Y" : "Low-Y");
        telemetry.addData("Pose X/Y", "%.1f, %.1f", pose.x(), pose.y());
        telemetry.addData("Target X/Y", "%.1f, %.1f", targetX, targetY);

        if (aim != null) {
            telemetry.addData("Turret request (deg)", "%.1f", aim.turretAngleDeg);
            telemetry.addData("Adjusted range (in)", "%.1f", aim.rangeInches);
        }
        if (shot != null) {
            telemetry.addData("Flywheel target", "%.0f", shot.curTargetVelocity);
            telemetry.addData("Hood target", "%.3f", shot.hoodPosition);
        } else {
            telemetry.addLine("No calibrated shot for this target and range.");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        robotHardware.intake1.setPower(0);
        robotHardware.intake2.setPower(0);
        robotHardware.shooter.setVelocity(0);
    }
}