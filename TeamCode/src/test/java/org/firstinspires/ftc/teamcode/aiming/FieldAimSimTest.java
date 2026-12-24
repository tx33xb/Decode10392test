package org.firstinspires.ftc.teamcode.aiming;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.vision.CameraMount;
import org.firstinspires.ftc.teamcode.vision.Cell;
import org.firstinspires.ftc.teamcode.vision.HiveTag;
import org.firstinspires.ftc.teamcode.vision.TagObservation;
import org.firstinspires.ftc.teamcode.vision.Vec3;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Desktop simulations of the turret auto-align (FieldAim). A simulated robot drives a field; its odometry can start
 * off; a simulated Limelight on the turret sees the CELL tags with latency, field of view, noise and bad frames; a
 * simulated turret follows the commanded angle at a limited speed. The score is the TRUE aim error: the angle between
 * where the turret really points and where the CELL really is.
 *
 * Run: ./gradlew :TeamCode:testDebugUnitTest
 */
public class FieldAimSimTest {

    // ---------- Simulated world ----------

    private static final double LOOP_S = 0.02;          // control loop
    private static final double FRAME_S = 0.05;         // Limelight pictures, 20 per second
    private static final long LATENCY_MS = 30;          // picture taken this long before it arrives
    private static final double TURRET_DEG_S = 300.0;   // turret's top speed
    private static final double FOV_H_DEG = 54.5, FOV_V_DEG = 42.0, MAX_RANGE_IN = 130.0; // Limelight 3A
    private static final double TAG_DROP_IN = 5.62;     // tags sit this far below the opening
    private static final double[] TAG_LATERAL_IN = {-4.5, -1.5, 1.5, 4.5}; // 4 tags across the CELL

    /** Robot sitting in the AUDIENCE start corner, where a new FieldAim starts. */
    private static Robot startRobot(Cell.Alliance alliance) {
        double[] p = FieldAim.startPose(alliance, Cell.Side.AUDIENCE);
        return new Robot(p[0], p[1], p[2]);
    }

    /** Robot's true field pose and the odometry it reports (odometry zeroed at the start, like the Pinpoint). */
    private static final class Robot {
        double x, y, h;               // true field pose
        final double startX, startY, startH;

        Robot(double x, double y, double hDeg) {
            this.x = startX = x;
            this.y = startY = y;
            this.h = startH = Math.toRadians(hDeg);
        }

        /** Odometry: the true motion since the start, in the robot's start frame. */
        double[] odo() {
            double dx = x - startX, dy = y - startY;
            double c = Math.cos(startH), s = Math.sin(startH);
            return new double[]{dx * c + dy * s, -dx * s + dy * c, wrap(h - startH)};
        }

        void moveField(double vx, double vy, double omegaDeg, double dt) {
            x += vx * dt;
            y += vy * dt;
            h = wrap(h + Math.toRadians(omegaDeg) * dt);
        }
    }

    /** Turret that follows its command at a limited speed and stays inside the limits. */
    private static final class SimTurret {
        double deg = 0.0;

        void follow(double commandDeg, double dt) {
            double target = clampToLimits(commandDeg);
            double step = TURRET_DEG_S * dt;
            deg += Math.max(-step, Math.min(step, target - deg));
        }

        static double clampToLimits(double deg) {
            for (int k = -1; k <= 1; k++) {
                double c = deg + 360 * k;
                if (c >= Turret.MIN_DEG && c <= Turret.MAX_DEG) return c;
            }
            return Math.abs(wrapDeg(deg - Turret.MIN_DEG)) < Math.abs(wrapDeg(deg - Turret.MAX_DEG))
                    ? Turret.MIN_DEG : Turret.MAX_DEG;
        }
    }

    /** One stored moment, so pictures can be taken LATENCY_MS in the past. */
    private static final class Snapshot {
        final long ms;
        final double x, y, h, turretDeg;

        Snapshot(long ms, Robot r, SimTurret t) {
            this.ms = ms;
            x = r.x;
            y = r.y;
            h = r.h;
            turretDeg = t.deg;
        }
    }

    /** Turret pivot on the field for a true pose. */
    private static double[] pivot(double x, double y, double h) {
        return new double[]{
                x + CameraMount.TURRET_PIVOT_FORWARD_IN * Math.cos(h) - CameraMount.TURRET_PIVOT_LEFT_IN * Math.sin(h),
                y + CameraMount.TURRET_PIVOT_FORWARD_IN * Math.sin(h) + CameraMount.TURRET_PIVOT_LEFT_IN * Math.cos(h)};
    }

    /** True aim error (deg): turret direction vs true direction from the pivot to the CELL opening. */
    private static double trueAimError(Robot r, SimTurret t, Vec3 cell) {
        double[] p = pivot(r.x, r.y, r.h);
        double want = Math.atan2(cell.y - p[1], cell.x - p[0]);
        return Math.toDegrees(wrap(r.h + Math.toRadians(t.deg) - want));
    }

    /**
     * What the Limelight reports for the CELL's tags in a picture taken at snapshot s: tx / ty from the true camera
     * position and aim (forward of the pivot, tilted up), only tags inside the field of view and range.
     */
    private static List<TagObservation> picture(Snapshot s, Cell cell, Vec3 opening, long arriveMs,
                                                Random noise, double noiseDeg, double badShiftDeg) {
        List<TagObservation> out = new ArrayList<>();
        double turretH = s.h + Math.toRadians(s.turretDeg);
        double[] pv = pivot(s.x, s.y, s.h);
        double camF = CameraMount.FORWARD_IN - CameraMount.TURRET_PIVOT_FORWARD_IN;
        double camL = CameraMount.LEFT_IN - CameraMount.TURRET_PIVOT_LEFT_IN;
        double camX = pv[0] + camF * Math.cos(turretH) - camL * Math.sin(turretH);
        double camY = pv[1] + camF * Math.sin(turretH) + camL * Math.cos(turretH);
        double yaw = turretH + Math.toRadians(CameraMount.YAW_LEFT_DEG);
        double p = Math.toRadians(CameraMount.PITCH_UP_DEG);

        // Tags spread across the CELL, perpendicular to the line from the HIVE center (so symmetric about the opening).
        double ax = opening.x - 72.0, ay = opening.y - 72.0, an = Math.hypot(ax, ay);
        double px = -ay / an, py = ax / an;
        int i = 0;
        for (HiveTag tag : HiveTag.values()) {
            if (tag.cell != cell) continue;
            double lateral = TAG_LATERAL_IN[i++ % TAG_LATERAL_IN.length];
            double dx = opening.x + px * lateral - camX, dy = opening.y + py * lateral - camY;
            double dz = opening.z - TAG_DROP_IN - CameraMount.HEIGHT_IN;
            double df = dx * Math.cos(yaw) + dy * Math.sin(yaw);   // along the camera's heading
            double dl = -dx * Math.sin(yaw) + dy * Math.cos(yaw);  // to its left
            double xc = -dl;                                       // image right
            double yc = -df * Math.sin(p) + dz * Math.cos(p);      // image up
            double zc = df * Math.cos(p) + dz * Math.sin(p);       // out of the lens
            if (zc <= 0 || Math.hypot(dx, dy) > MAX_RANGE_IN) continue;
            double tx = Math.toDegrees(Math.atan(xc / zc)), ty = Math.toDegrees(Math.atan(yc / zc));
            if (Math.abs(tx) > FOV_H_DEG / 2 || Math.abs(ty) > FOV_V_DEG / 2) continue;
            tx += noise.nextGaussian() * noiseDeg + badShiftDeg;
            ty += noise.nextGaussian() * noiseDeg;
            out.add(new TagObservation(tag.id, tx, ty, 1.0, null, null, arriveMs, s.ms));
        }
        return out;
    }

    /** Runs the loop: robot moves by `drive`, aim updates, turret follows, Limelight pictures feed the correction. */
    private static final class Run {
        final Robot robot;
        final SimTurret turret = new SimTurret();
        final FieldAim aim;
        final List<Snapshot> past = new ArrayList<>();
        final Random noise = new Random(1234);
        long ms = 1_000_000;
        double nextFrameS = 0, t = 0;
        boolean vision = true;
        double noiseDeg = 0.3;
        double badFrameChance = 0.0;
        final List<Double> errors = new ArrayList<>();
        int outOfReach = 0;

        Run(Cell.Alliance alliance, Robot robot) {
            this.robot = robot;
            aim = new FieldAim(alliance);
        }

        interface Drive {
            /** {vx, vy (field in/s), turn deg/s} at time t. */
            double[] at(double t);
        }

        void run(double seconds, Drive drive) {
            for (double end = t + seconds; t < end; t += LOOP_S, ms += (long) (LOOP_S * 1000)) {
                double[] v = drive.at(t);
                robot.moveField(v[0], v[1], v[2], LOOP_S);
                double[] o = robot.odo();
                aim.update(ms, o[0], o[1], o[2], Math.toRadians(turret.deg));
                past.add(new Snapshot(ms, robot, turret));

                if (vision && t >= nextFrameS) {
                    nextFrameS = t + FRAME_S;
                    Snapshot s = at(ms - LATENCY_MS);
                    if (s != null) {
                        double bad = noise.nextDouble() < badFrameChance ? (noise.nextBoolean() ? 50 : -50) : 0;
                        List<TagObservation> tags = picture(s, aim.getCell(), FieldAim.aimPoint(aim.getCell()),
                                ms, noise, noiseDeg, bad);
                        aim.correct(tags);
                    }
                }
                turret.follow(aim.getTurretDeg(), LOOP_S);
                // Only score moments the CELL is within the turret's reach (outside it, it waits at a limit).
                if (SimTurret.clampToLimits(aim.getTurretDeg()) == aim.getTurretDeg()
                        || Math.abs(SimTurret.clampToLimits(aim.getTurretDeg()) - aim.getTurretDeg()) == 360) {
                    errors.add(trueAimError(robot, turret, FieldAim.aimPoint(aim.getCell())));
                } else {
                    outOfReach++;
                }
            }
        }

        Snapshot at(long when) {
            for (int i = past.size() - 1; i >= 0; i--) if (past.get(i).ms <= when) return past.get(i);
            return null;
        }

        double lastError() {
            return errors.get(errors.size() - 1);
        }

        /** Largest |error| over the last `seconds`. */
        double worstLast(double seconds) {
            int n = (int) Math.round(seconds / LOOP_S);
            double w = 0;
            for (int i = Math.max(0, errors.size() - n); i < errors.size(); i++) w = Math.max(w, Math.abs(errors.get(i)));
            return w;
        }
    }

    private static final Run.Drive STILL = t -> new double[]{0, 0, 0};

    /**
     * Weave around the audience half while turning back and forth (heading within ±35° of facing downfield), like a
     * driver lining up shots: up to 30 in/s and about 25°/s of turning.
     */
    private static final Run.Drive WANDER = t -> new double[]{
            30 * Math.cos(t * 0.9), 18 * Math.sin(t * 1.3), 35 * 0.7 * Math.cos(t * 0.7)};

    // ---------- Test 1: the geometry is right ----------

    @Test
    public void test1_turretPointsExactlyAtTheCell_fromAnyPose() {
        Random r = new Random(7);
        int checked = 0;
        for (Cell.Alliance alliance : Cell.Alliance.values()) {
            for (int i = 0; i < 2000; i++) {
                double x = 12 + r.nextDouble() * 120, y = 12 + r.nextDouble() * 120, hDeg = r.nextDouble() * 360 - 180;
                Robot robot = startRobot(alliance);
                FieldAim aim = new FieldAim(alliance);
                // Odometry for a robot that went from START to (x, y, h).
                robot.x = x;
                robot.y = y;
                robot.h = Math.toRadians(hDeg);
                double[] o = robot.odo();
                aim.update(0, o[0], o[1], o[2], 0);
                aim.update(1000, o[0], o[1], o[2], 0); // twice: lets the CELL choice settle near the split

                SimTurret turret = new SimTurret();
                turret.deg = aim.getTurretDeg();
                if (turret.deg < Turret.MIN_DEG || turret.deg > Turret.MAX_DEG) continue; // out of reach: skip
                assertEquals("pose " + x + "," + y + "," + hDeg, 0.0,
                        trueAimError(robot, turret, FieldAim.aimPoint(aim.getCell())), 1e-6);
                assertEquals(alliance, aim.getCell().alliance);
                checked++;
            }
        }
        assertTrue("checked " + checked, checked > 1000);

        // The tilted-camera conversion recovers the true horizontal direction for points above and below center.
        for (double bearing = -25; bearing <= 25; bearing += 5) {
            for (double dz = -30; dz <= 60; dz += 15) {
                double d = 60, p = Math.toRadians(CameraMount.PITCH_UP_DEG), b = Math.toRadians(bearing);
                double df = d * Math.cos(b), dl = d * Math.sin(b);
                double yc = -df * Math.sin(p) + dz * Math.cos(p), zc = df * Math.cos(p) + dz * Math.sin(p);
                double tx = Math.toDegrees(Math.atan(-dl / zc)), ty = Math.toDegrees(Math.atan(yc / zc));
                assertEquals(bearing, Math.toDegrees(FieldAim.bearingFromImage(tx, ty)), 1e-9);
            }
        }
    }

    // ---------- Test 2: odometry tracking keeps it locked while driving ----------

    @Test
    public void test2_staysLockedWhileDrivingAndTurning_odometryOnly() {
        for (Cell.Alliance alliance : Cell.Alliance.values()) {
            Run run = new Run(alliance, startRobot(alliance));
            run.vision = false;
            run.run(1.0, STILL);
            run.run(12.0, WANDER);
            List<Double> e = run.errors.subList(50, run.errors.size());
            double[] abs = e.stream().mapToDouble(Math::abs).sorted().toArray();
            double p95 = abs[(int) (abs.length * 0.95)];
            System.out.printf(Locale.US, "test2 %s: median %.2f°, 95%% %.2f°, worst %.2f° (out of reach %d loops)%n",
                    alliance, abs[abs.length / 2], p95, abs[abs.length - 1], run.outOfReach);
            assertTrue(alliance + " 95% error " + p95, p95 < 1.0);
        }
    }

    // ---------- Test 3: a wrong start is fixed by the Limelight and stays fixed without it ----------

    @Test
    public void test3_limelightFixesAWrongStart_andTheFixHoldsWithoutTags() {
        // The robot really starts 20 in sideways (across the line of sight to the CELL) and 3 in along it from where
        // odometry thinks: about 16° off at the HIVE. (Only a test pose; it may be outside the field.)
        double[] start = FieldAim.startPose(Cell.Alliance.RED, Cell.Side.AUDIENCE);
        Vec3 cellPoint = FieldAim.aimPoint(Cell.RED_AUDIENCE);
        double los = Math.atan2(cellPoint.y - start[1], cellPoint.x - start[0]);
        Robot robot = new Robot(start[0] - 20 * Math.sin(los) + 3 * Math.cos(los),
                start[1] + 20 * Math.cos(los) + 3 * Math.sin(los), start[2]);
        Run run = new Run(Cell.Alliance.RED, robot);
        run.badFrameChance = 0.1; // one picture in ten is badly wrong
        run.vision = false;
        run.run(1.0, STILL);
        double before = run.lastError();
        System.out.printf(Locale.US, "test3 odometry only: %.1f° off%n", before);
        assertTrue("start error should be big, was " + before, Math.abs(before) > 15);

        run.vision = true;
        run.run(2.0, STILL);
        double locked = run.worstLast(0.5);
        System.out.printf(Locale.US, "test3 after 2 s of Limelight: worst %.2f° (used %d, ignored %d), correction %.1f, %.1f in%n",
                locked, run.aim.getAccepted(), run.aim.getRejected(), run.aim.getOffsetX(), run.aim.getOffsetY());
        assertTrue("locked on: " + locked, locked < 1.0);
        assertTrue("bad pictures ignored", run.aim.getRejected() > 0);

        // Tags out of view (e.g. turned away); odometry alone keeps it on the corrected spot while driving.
        run.vision = false;
        run.run(8.0, WANDER);
        double[] abs = run.errors.subList(run.errors.size() - 400, run.errors.size()).stream()
                .mapToDouble(Math::abs).sorted().toArray();
        double p95 = abs[(int) (abs.length * 0.95)];
        System.out.printf(Locale.US, "test3 then 8 s driving without tags: 95%% %.2f°, worst %.2f°%n", p95, abs[abs.length - 1]);
        // From one spot the Limelight sees only the DIRECTION to the CELL, so the part of the start error along the
        // line of sight (3 in here) stays until it's seen from somewhere else: a little error is expected here.
        assertTrue("holds without tags: " + p95, p95 < 2.5);

        // Same with Limelight on while driving: still locked, nothing breaks.
        run.vision = true;
        run.run(8.0, WANDER);
        abs = run.errors.subList(run.errors.size() - 400, run.errors.size()).stream()
                .mapToDouble(Math::abs).sorted().toArray();
        p95 = abs[(int) (abs.length * 0.95)];
        System.out.printf(Locale.US, "test3 8 s driving with Limelight: 95%% %.2f°%n", p95);
        assertTrue("locked while driving with vision: " + p95, p95 < 1.5);
    }

    private static double wrap(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }

    private static double wrapDeg(double deg) {
        return Math.toDegrees(wrap(Math.toRadians(deg)));
    }
}
