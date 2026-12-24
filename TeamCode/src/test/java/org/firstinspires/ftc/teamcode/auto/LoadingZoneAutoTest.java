package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.aiming.FieldAim;
import org.firstinspires.ftc.teamcode.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.aiming.Turret;
import org.firstinspires.ftc.teamcode.vision.Cell;
import org.junit.Test;

import java.util.Arrays;
import java.util.Locale;

/**
 * The auto's start and end against the LOADING ZONES of competition manual figures 9-2 / 9-3 (one TILE along the
 * alliance wall, 11 in deep; red's is the 2nd TILE from the far wall, blue's the 2nd from the audience wall).
 */
public class LoadingZoneAutoTest {

    /** {xMin, xMax, yMin, yMax} of each alliance's LOADING ZONE, FieldAim frame (in). */
    private static double[] zone(Cell.Alliance alliance) {
        return alliance == Cell.Alliance.RED ? new double[]{0, 11, 96, 120} : new double[]{133, 144, 24, 48};
    }

    /** {xMin, xMax, yMin, yMax} of the robot's footprint at a pose (heading a multiple of 90°). */
    private static double[] footprint(double[] pose) {
        boolean alongY = Math.abs(Math.sin(Math.toRadians(pose[2]))) > 0.5;
        double hx = (alongY ? FieldPoses.ROBOT_WIDTH_IN : FieldPoses.ROBOT_LENGTH_IN) / 2;
        double hy = (alongY ? FieldPoses.ROBOT_LENGTH_IN : FieldPoses.ROBOT_WIDTH_IN) / 2;
        return new double[]{pose[0] - hx, pose[0] + hx, pose[1] - hy, pose[1] + hy};
    }

    /** How far (in) two boxes overlap in x and y (both > 0 = overlap). */
    private static double[] overlap(double[] a, double[] b) {
        return new double[]{Math.min(a[1], b[1]) - Math.max(a[0], b[0]), Math.min(a[3], b[3]) - Math.max(a[2], b[2])};
    }

    @Test
    public void startsLegally_endsParkedAndOffTheWalls_turretCanAim() {
        for (double driveIn : new double[]{FieldPoses.DRIVE_IN, FieldPoses.DEFENSE_DRIVE_IN})
        for (Cell.Alliance alliance : Cell.Alliance.values()) {
            double[] start = footprint(FieldPoses.autoStart(alliance));
            double[] end = footprint(FieldPoses.autoEnd(alliance, driveIn));
            double[] z = zone(alliance);

            // Start: on the field, touching a wall, not in the LOADING ZONE, own half (red x < 72, blue x > 72).
            assertTrue(start[0] >= 0 && start[1] <= 144 && start[2] >= 0 && start[3] <= 144);
            assertTrue(alliance + " start touches a wall",
                    start[0] == 0 || start[1] == 144 || start[2] == 0 || start[3] == 144);
            double[] o = overlap(start, z);
            assertFalse(alliance + " start in the LOADING ZONE", o[0] > 0 && o[1] >= 0);
            assertTrue(alliance == Cell.Alliance.RED ? start[1] <= 72 : start[0] >= 72);

            // End: at least 3 in into the LOADING ZONE both ways (PARK), touching no wall (LEAVE).
            o = overlap(end, z);
            assertTrue(alliance + " parked " + o[0] + ", " + o[1], o[0] >= 3 && o[1] >= 3);
            assertTrue(alliance + " off the walls", end[0] > 0 && end[1] < 144 && end[2] > 0 && end[3] < 144);

            // TeleOp from the parked spot: the turret can point at the CELL.
            double[] e = FieldPoses.autoEnd(alliance, driveIn);
            FieldAim aim = new FieldAim(alliance);
            aim.setStartPose(e[0], e[1], e[2], 0, 0, 0);
            double t = aim.getTurretDeg();
            System.out.printf(Locale.US, "%.0f in, %s: start %s, end %s, turret %.1f° at %s, %.0f in%n", driveIn, alliance,
                    Arrays.toString(FieldPoses.autoStart(alliance)), Arrays.toString(e), t,
                    aim.getCell(), aim.getDistanceIn());
            assertTrue(alliance + " turret " + t, t >= Turret.MIN_DEG && t <= Turret.MAX_DEG);
        }
    }
}
