package org.firstinspires.ftc.teamcode.helpers;

import java.util.Map;
import java.util.NavigableMap;
import java.util.TreeMap;

public final class ShotTable {
    public static final class Shot {
        public final double curTargetVelocity;
        public final double hoodPosition;
        public final double flightSeconds;

        private Shot(double curTargetVelocity, double hoodPosition,
                     double flightSeconds) {
            this.curTargetVelocity = curTargetVelocity;
            this.hoodPosition = hoodPosition;
            this.flightSeconds = flightSeconds;
        }
    }

    private final NavigableMap<Double, Shot> shots = new TreeMap<>();

    //ToDo add data
    public static ShotTable redLowY() {
        ShotTable table = new ShotTable();
        // Add the red opening's measured rows for shots from low Y.
        // Distance in inches, curTargetV in ticks/sec, hood position, flight seconds
        table.add(0, 0, 0, 0);
        return table;
    }

    public static ShotTable redHighY() {
        ShotTable table = new ShotTable();
        // Add the red opening's measured rows for shots from high Y.
        // Distance in inches, curTargetV in ticks/sec, hood position, flight seconds
        table.add(0, 0, 0, 0);
        return table;
    }

    public static ShotTable blueLowY() {
        ShotTable table = new ShotTable();
        // Add the blue opening's measured rows for shots from low Y.
        // Distance in inches, curTargetV in ticks/sec, hood position, flight seconds
        table.add(0, 0, 0, 0);
        return table;
    }

    public static ShotTable blueHighY() {
        ShotTable table = new ShotTable();
        // Add the blue opening's measured rows for shots from high Y.
        // Distance in inches, curTargetV in ticks/sec, hood position, flight seconds
        table.add(0, 0, 0, 0);
        return table;
    }
    public void add(double rangeInches, double flywheelTicksPerSec,
                    double hoodPosition, double flightSeconds) {
        if (!Double.isFinite(rangeInches) || rangeInches <= 0
                || !Double.isFinite(flywheelTicksPerSec)
                || !Double.isFinite(hoodPosition) || hoodPosition < 0 || hoodPosition > 1
                || !Double.isFinite(flightSeconds) || flightSeconds <= 0) {
            throw new IllegalArgumentException("Invalid shot calibration row");
        }

        shots.put(rangeInches, new Shot(flywheelTicksPerSec, hoodPosition, flightSeconds));
    }

    public Shot lookup(double rangeInches) {
        if (!Double.isFinite(rangeInches)) {
            return null;
        }

        Map.Entry<Double, Shot> lower = shots.floorEntry(rangeInches);
        Map.Entry<Double, Shot> upper = shots.ceilingEntry(rangeInches);

        if (lower == null || upper == null) {
            return null; // No calibration covers this distance.
        }
        if (lower.getKey().equals(upper.getKey())) {
            return lower.getValue();
        }

        double fraction = (rangeInches - lower.getKey())
                / (upper.getKey() - lower.getKey());
        Shot a = lower.getValue();
        Shot b = upper.getValue();

        return new Shot(
                lint(a.curTargetVelocity, b.curTargetVelocity, fraction),
                lint(a.hoodPosition, b.hoodPosition, fraction),
                lint(a.flightSeconds, b.flightSeconds, fraction));
    }

    private static double lint(double start, double end, double fraction) {
        return start + (end - start) * fraction;
    }
}