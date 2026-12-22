package org.firstinspires.ftc.teamcode.helpers;

import com.pedropathing.math.Pose;

public final class SotM {
    private SotM() {}

    public static final class Aim {
        public final double rangeInches;
        public final double turretAngleDeg;

        private Aim(double rangeInches, double turretAngleDeg) {
            this.rangeInches = rangeInches;
            this.turretAngleDeg = turretAngleDeg;
        }
    }

    public static Aim aimAt(Pose robotPose, double targetX, double targetY) {
        double dx = targetX - robotPose.x();
        double dy = targetY - robotPose.y();
        double rangeInches = Math.hypot(dx, dy);
        double robotHeadingRad = robotPose.heading();

        if (!Double.isFinite(rangeInches) || rangeInches == 0.0
                || !Double.isFinite(robotHeadingRad)) {
            return null;
        }

        double fieldAngleRad = Math.atan2(dy, dx);
        double relativeAngleRad = fieldAngleRad - robotHeadingRad;
        double turretAngleDeg = wrapDegrees(Math.toDegrees(relativeAngleRad));

        return new Aim(rangeInches, turretAngleDeg);
    }

    public static Aim aimWhileMoving(Pose robotPose,
                                     double fieldVx, double fieldVy,
                                     double targetX, double targetY,
                                     ShotTable table) {
        Aim stationaryAim = aimAt(robotPose, targetX, targetY);
        if (stationaryAim == null) {
            return null;
        }

        ShotTable.Shot estimate = table.lookup(stationaryAim.rangeInches);
        if (estimate == null) {
            return null;
        }

        double adjustedX = targetX - fieldVx * estimate.flightSeconds;
        double adjustedY = targetY - fieldVy * estimate.flightSeconds;

        return aimAt(robotPose, adjustedX, adjustedY);
    }

    private static double wrapDegrees(double degrees) {
        return ((degrees + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
}