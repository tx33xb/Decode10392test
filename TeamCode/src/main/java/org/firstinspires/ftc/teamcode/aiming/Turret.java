package org.firstinspires.ftc.teamcode.aiming;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The turret motor (with its encoder plugged in). Angles in degrees, robot frame: 0 = pointing straight forward,
 * + = counter-clockwise seen from above (turned left), same as the rest of the targeting code.
 *
 * The encoder only counts from where the turret was when the OpMode initialized, so the turret must be at
 * {@link #START_DEG} at INIT (e.g. pushed against a stop or lined up with a mark), unless the OpMode knows where it
 * is some other way and calls {@link #setCurrentAngle} (TeleOp after an auto: the auto's last turret angle).
 *
 * It refuses to move until {@link #TICKS_PER_DEG} and the limits are filled in, so an unmeasured turret can't
 * spin into its wires. Until then it floats and the test OpMode shows the encoder count, so the numbers can be
 * measured by turning the turret by hand.
 */
public class Turret {

    // ---------- MEASURE THESE (turret won't move while they're 0) ----------

    /** Robot config name of the turret motor. */
    public static String NAME = "turret";
    /** Encoder ticks per degree of TURRET rotation (gear ratio included). Turn it one full turn by hand: ticks / 360. */
    public static double TICKS_PER_DEG = 2.2;  // measured 2026-12-03: 198 ticks for 90°
    /** How far the turret may turn each way from forward (deg), e.g. until its wires pull tight. */
    public static double MIN_DEG = -40.0;  // most clockwise (negative, turned right); stop is at -45
    public static double MAX_DEG = 175.0;  // most counter-clockwise (positive, turned left); stop is at 180
    /** Where the turret points at INIT (deg). */
    public static double START_DEG = 0.0;
    /** Set true if turning the turret left (counter-clockwise) makes the encoder count go DOWN. */
    public static boolean REVERSED = false;

    // ---------- Motion ----------

    /** Most power the turret may use when turning to aim. */
    public static double MAX_POWER = 0.7;
    /** Power for holding straight forward ({@link #home}): full, so a hit or hard driving can't push it off. */
    public static double HOLD_POWER = 1.0;
    /** The motor counts as there within this many encoder ticks (2.2 ticks = 1°); the SDK default is 5. */
    public static int TARGET_TOLERANCE_TICKS = 2;
    /** Counts as on target within this (deg). */
    public static double TOLERANCE_DEG = 1.0;

    private final DcMotorEx motor;
    private boolean holding = false;
    private double targetDeg = 0.0;
    private double zeroDeg = START_DEG; // turret angle at encoder count 0
    private boolean targetClipped = false;

    public Turret(HardwareMap hardwareMap) {
        motor = hardwareMap.tryGet(DcMotorEx.class, NAME);
        if (motor == null) {
            throw new IllegalStateException("No turret motor named \"" + NAME + "\" in the robot config");
        }
        motor.setDirection(REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        release();
    }

    /**
     * The turret is at {@code deg} right now (instead of {@link #START_DEG}): e.g. where the auto left it. Call before
     * it moves. Needs {@link #TICKS_PER_DEG}.
     */
    public void setCurrentAngle(double deg) {
        zeroDeg = TICKS_PER_DEG == 0.0 ? START_DEG : deg - motor.getCurrentPosition() / TICKS_PER_DEG;
    }

    /** True once the measurements above are filled in. */
    public static boolean isConfigured() {
        return TICKS_PER_DEG != 0.0 && MAX_DEG > MIN_DEG;
    }

    public int getTicks() {
        return motor.getCurrentPosition();
    }

    /** Current angle (deg); only meaningful once {@link #TICKS_PER_DEG} is set. */
    public double getAngleDeg() {
        return TICKS_PER_DEG == 0.0 ? zeroDeg : zeroDeg + motor.getCurrentPosition() / TICKS_PER_DEG;
    }

    public double getAngleRad() {
        return Math.toRadians(getAngleDeg());
    }

    /**
     * Turns to point at {@code deg} (any angle; the turn that stays inside the limits and is shortest from here is
     * picked). If it can't be reached, goes to the nearest limit and {@link #isTargetClipped()} is true.
     * Does nothing until {@link #isConfigured()}.
     */
    public void aimAt(double deg) {
        if (!isConfigured()) {
            release();
            return;
        }
        double now = getAngleDeg();
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double candidate = deg + 360.0 * k;
            if (candidate < MIN_DEG || candidate > MAX_DEG) continue;
            if (Double.isNaN(best) || Math.abs(candidate - now) < Math.abs(best - now)) best = candidate;
        }
        targetClipped = Double.isNaN(best);
        if (targetClipped) {
            // Out of reach: stop at whichever limit is closer to the wanted direction.
            double toMin = Math.abs(wrapDeg(deg - MIN_DEG)), toMax = Math.abs(wrapDeg(deg - MAX_DEG));
            best = toMin < toMax ? MIN_DEG : MAX_DEG;
        }
        targetDeg = best;
        holdAt(ticksFor(targetDeg), MAX_POWER);
    }

    /**
     * Raw power with no position control, for the calibration motor check only (+ = counter-clockwise once
     * {@link #REVERSED} is right). 0 floats it again. Ignores the limits: keep it slow and short.
     */
    public void drivePower(double power) {
        if (holding) release();
        motor.setPower(power);
    }

    /** Back to {@link #START_DEG} (straight forward). Before measuring: back to encoder count 0. */
    public void home() {
        targetClipped = false;
        targetDeg = START_DEG;
        holdAt(TICKS_PER_DEG == 0.0 ? 0 : ticksFor(START_DEG), HOLD_POWER);
    }

    /** Runs to and holds this encoder count with this much power. */
    private void holdAt(int ticks, double power) {
        motor.setTargetPosition(ticks);
        if (!holding) {
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            holding = true;
        }
        motor.setTargetPositionTolerance(TARGET_TOLERANCE_TICKS);
        motor.setPower(power);
    }

    /** No power, turns freely by hand (for measuring). The encoder keeps counting. */
    public void release() {
        motor.setPower(0.0);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        holding = false;
    }

    public boolean isHolding() {
        return holding;
    }

    public double getTargetDeg() {
        return targetDeg;
    }

    /** The last {@link #aimAt} was outside the limits. */
    public boolean isTargetClipped() {
        return targetClipped;
    }

    public boolean isOnTarget() {
        return holding && Math.abs(getAngleDeg() - targetDeg) <= TOLERANCE_DEG;
    }

    private int ticksFor(double deg) {
        return (int) Math.round((deg - zeroDeg) * TICKS_PER_DEG);
    }

    private static double wrapDeg(double deg) {
        return ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
}
