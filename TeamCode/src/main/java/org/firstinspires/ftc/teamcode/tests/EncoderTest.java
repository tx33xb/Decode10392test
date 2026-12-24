package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aiming.Turret;
import org.firstinspires.ftc.teamcode.shooting.Flywheels;

/**
 * Are the encoders working? Shows every count from the two flywheel motors and the turret motor.
 *
 * By hand (works in INIT too): press ✕ (A) to zero, turn a flywheel exactly 10 turns, read "per turn".
 * A working flywheel encoder (6000 rpm motor) reads about 28 per turn.
 *
 * Powered (after START): hold △ (Y) to spin both flywheels at 30%; each gets a verdict. The turret motor is never
 * powered here (it only has 45° of room to the right): turn it by hand and watch its count change.
 */
@TeleOp(name = "Test: Encoders", group = "Test")
public class EncoderTest extends OpMode {

    private static final double TEST_POWER = 0.3;
    /** Seconds of spinning before judging (the wheels need a moment to get going). */
    private static final double SETTLE_S = 1.0;

    private DcMotorEx fly1, fly2, turret;
    private int zero1, zero2, zeroTurret;
    private int last1, last2;
    private double rate1, rate2; // ticks/s, from counts between loops
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime spinning = new ElapsedTime();
    private boolean wasSpinning = false, lastA = false;

    @Override
    public void init() {
        fly1 = setUp(Flywheels.NAME_1, Flywheels.REVERSED_1);
        fly2 = setUp(Flywheels.NAME_2, Flywheels.REVERSED_2);
        turret = setUp(Turret.NAME, Turret.REVERSED);
        zero();
    }

    private DcMotorEx setUp(String name, boolean reversed) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return m;
    }

    private void zero() {
        zero1 = ticks(fly1);
        zero2 = ticks(fly2);
        zeroTurret = ticks(turret);
    }

    private static int ticks(DcMotorEx m) {
        return m == null ? 0 : m.getCurrentPosition();
    }

    @Override
    public void init_loop() {
        step(false);
    }

    @Override
    public void loop() {
        step(true);
    }

    @Override
    public void stop() {
        if (fly1 != null) fly1.setPower(0.0);
        if (fly2 != null) fly2.setPower(0.0);
    }

    private void step(boolean started) {
        if (gamepad1.a && !lastA) zero();
        lastA = gamepad1.a;

        boolean spin = started && gamepad1.y;
        if (spin && !wasSpinning) spinning.reset();
        wasSpinning = spin;
        if (fly1 != null) fly1.setPower(spin ? TEST_POWER : 0.0);
        if (fly2 != null) fly2.setPower(spin ? TEST_POWER : 0.0);

        // Rate from counts between loops, smoothed: doesn't rely on the hub's own velocity reading.
        int now1 = ticks(fly1), now2 = ticks(fly2);
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt > 0 && dt < 0.5) {
            rate1 += 0.2 * ((now1 - last1) / dt - rate1);
            rate2 += 0.2 * ((now2 - last2) / dt - rate2);
        }
        last1 = now1;
        last2 = now2;

        telemetry.addLine("✕ = zero.  By hand: turn a flywheel 10 turns, read 'per turn' (≈28 = good)");
        telemetry.addLine(started ? "Hold △ = spin both flywheels at 30%" : "START, then hold △ to spin the flywheels");
        telemetry.addLine();
        flywheel("Flywheel 1", Flywheels.NAME_1, fly1, now1 - zero1, rate1, spin);
        flywheel("Flywheel 2", Flywheels.NAME_2, fly2, now2 - zero2, rate2, spin);
        if (spin && fly1 != null && fly2 != null && spinning.seconds() > SETTLE_S) {
            double a = Math.abs(rate1), b = Math.abs(rate2);
            if (a > 50 && b > 50 && Math.abs(a - b) > 0.2 * Math.max(a, b)) {
                telemetry.addLine("!! The two flywheels read more than 20% apart: one encoder is missing counts, "
                        + "or the wheels really spin at different speeds");
            }
        }
        telemetry.addLine();
        if (turret == null) {
            telemetry.addData("Turret (" + Turret.NAME + ")", "not in config");
        } else {
            int t = ticks(turret) - zeroTurret;
            telemetry.addData("Turret (" + Turret.NAME + ")", "%d ticks  (%.1f° at %.1f ticks/°)  turn it by hand",
                    t, t / Turret.TICKS_PER_DEG, Turret.TICKS_PER_DEG);
        }
        telemetry.update();
    }

    private void flywheel(String label, String name, DcMotorEx m, int ticks, double rate, boolean spin) {
        if (m == null) {
            telemetry.addData(label + " (" + name + ")", "not in config");
            return;
        }
        double turns = ticks / Flywheels.TICKS_PER_REV;
        telemetry.addData(label + " (" + name + ")", "%d ticks  (%.1f turns)  per turn if 10: %.1f  |  %.0f RPM",
                ticks, turns, Math.abs(ticks) / 10.0, Math.abs(rate) * 60.0 / Flywheels.TICKS_PER_REV);
        if (!spin) return;
        String verdict;
        if (spinning.seconds() < SETTLE_S) verdict = "spinning up...";
        else if (Math.abs(rate) < 10) verdict = "NOT READING: wheel spins but the count doesn't move. "
                + "Check its encoder cable (Expansion Hub encoder port " + m.getPortNumber() + ")";
        else verdict = String.format("working (%s)", rate > 0 ? "counts up" : "counts DOWN");
        telemetry.addData("  " + label, verdict);
    }
}
