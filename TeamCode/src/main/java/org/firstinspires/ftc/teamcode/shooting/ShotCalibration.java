package org.firstinspires.ftc.teamcode.shooting;

/**
 * Measured shooter settings for each scoring element. Empty until measured on the real robot, so nothing
 * is recommended until real data is entered.
 *
 * To calibrate (see vision/TESTING.md, phase 6): park at a distance, read "Horiz dist" from the
 * "Test: HIVE Targeting" OpMode, find the shooter setting that reliably scores, and add a line, e.g.
 *     POLLEN.add(new ShotSetting(distanceIn, velocity));
 *     NECTAR.add(new ShotSetting(distanceIn, velocity, launchAngleDeg, hoodServoPosition));
 * Measure every ~12 in across the range you shoot from, closer together where results change quickly.
 */
public final class ShotCalibration {

    public static final ShotTable POLLEN = new ShotTable();
    public static final ShotTable NECTAR = new ShotTable();

    static {
        // POLLEN measurements go here.

        // NECTAR measurements go here.
    }

    private ShotCalibration() {}

    public static ShotTable tableFor(GamePiece piece) {
        return piece == GamePiece.NECTAR ? NECTAR : POLLEN;
    }
}
