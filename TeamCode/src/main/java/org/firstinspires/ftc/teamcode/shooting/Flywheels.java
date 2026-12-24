package org.firstinspires.ftc.teamcode.shooting;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The two shooter flywheels: speed read from wheel 2's encoder,
 * power = kF x target + kP x (target - speed) + integral, the same power sent to both motors.
 *
 * Voltage compensation: every power is scaled by TUNED_VOLTAGE / battery voltage, so the shooter behaves as if the
 * battery were always at the voltage it was tuned at: a low battery doesn't undershoot, a fresh one doesn't
 * overshoot. The motors take raw power (RUN_WITHOUT_ENCODER) for this to work: in RUN_USING_ENCODER the SDK reads
 * the power as a speed request and already holds it, so scaling it would change the speed instead.
 *
 * Integral: kF x target alone has no allowance for friction, so a low target (or a stuck wheel) can sit below speed
 * forever. The integral adds kI x (target - speed) every second, so the power keeps growing until the wheel is exactly
 * at the target, and holds what it took. It doesn't build up while the wheel is still speeding up toward the target
 * (that would overshoot), only near the target or when the wheel is stuck / not gaining speed.
 */
public class Flywheels {

    /** Robot config names. */
    public static String NAME_1 = "turret1";
    public static String NAME_2 = "turret2";
    /** goBILDA 6000 rpm (1:1) Yellow Jacket: encoder ticks per turn. */
    public static double TICKS_PER_REV = 28.0;
    /** Both FORWARD on this robot (last season's REVERSE spun them backward). */
    public static boolean REVERSED_1 = false;
    public static boolean REVERSED_2 = false;

    // kP and kF are last season's tuning.
    public static double kP = 0.0001;
    public static double kF = 0.00018;
    /** Integral gain: power added per second per RPM below the target. Raise if it gets to speed too slowly. */
    public static double kI = 0.001;
    /** The integral's share of the power stays within +/- this. */
    public static double I_MAX = 0.5;
    /** The integral always builds within this (RPM) of the target... */
    public static double I_BAND_RPM = 250.0;
    /** ...and further away only while the wheel gains less than this (RPM per second): stuck or leveled off. */
    public static double I_RISING_RPM_S = 300.0;
    /**
     * Battery voltage the shooter was tuned at, as the Driver Hub showed it while tuning. Every power is scaled by
     * this / current voltage. 13.2 = last season's; set it to the Driver Hub reading when you tune the RPMs.
     */
    public static double TUNED_VOLTAGE = 13.2;
    /** Battery readings below this are treated as a sensor glitch (a real battery this low browns out the hubs). */
    public static double MIN_REAL_VOLTAGE = 7.0;

    /**
     * Turned off, the motors brake (short their windings), so the wheels stop in a fraction of the time they'd take
     * to coast. While on they coast, so a wheel above its target slows down gently instead of being braked hard.
     */
    public static boolean BRAKE_WHEN_OFF = true;

    public static double START_RPM = 3000.0;
    public static double RPM_STEP = 50.0;
    public static double MIN_RPM = 0.0;
    public static double MAX_RPM = 4500.0;
    /** Within this (RPM) of the target counts as ready to shoot. */
    public static double AT_SPEED_TOL_RPM = 100.0;

    private final DcMotorEx wheel1, wheel2;
    private final VoltageSensor voltageSensor;
    private double targetRpm = START_RPM;
    private double rpm = 0.0;
    private double lastPower = 0.0;
    private boolean on = false;
    private double integral = 0.0;
    private double accelRpmS = 0.0; // smoothed change in speed
    private final ElapsedTime sinceUpdate = new ElapsedTime();

    public Flywheels(HardwareMap hardwareMap) {
        wheel1 = hardwareMap.get(DcMotorEx.class, NAME_1);
        wheel2 = hardwareMap.get(DcMotorEx.class, NAME_2);
        wheel1.setDirection(REVERSED_1 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        wheel2.setDirection(REVERSED_2 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{wheel1, wheel2}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // raw power, so voltage compensation works; encoder still reads
        }
        setBraking(BRAKE_WHEN_OFF);
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    /** True if both flywheel motors are in the robot config. */
    public static boolean isConfigured(HardwareMap hardwareMap) {
        return hardwareMap.tryGet(DcMotorEx.class, NAME_1) != null && hardwareMap.tryGet(DcMotorEx.class, NAME_2) != null;
    }

    /** Call every loop. */
    public void update() {
        // Time since last loop; capped so a long pause (INIT, a slow loop) doesn't make one huge step.
        double dt = Math.min(sinceUpdate.seconds(), 0.1);
        sinceUpdate.reset();
        if (!on) {
            setPower(0.0);
            rpm = 0.0;
            return;
        }
        // abs: reads positive whichever way the encoder counts
        double newRpm = Math.abs(wheel2.getVelocity()) * 60.0 / TICKS_PER_REV;
        if (dt > 0.0) accelRpmS = 0.7 * accelRpmS + 0.3 * (newRpm - rpm) / dt;
        rpm = newRpm;
        if (targetRpm <= 0.0) {
            setPower(0.0);
            return;
        }

        double error = targetRpm - rpm;
        double raw = kF * targetRpm + kP * error + integral;
        // Don't build up while the power is already maxed out (or at 0) in the direction it would build, and not while
        // the wheel is already heading toward the target fast enough on its own (that would overshoot).
        boolean saturated = (raw >= 1.0 && error > 0.0) || (raw <= 0.0 && error < 0.0);
        boolean onItsWay = error > 0.0 ? accelRpmS > I_RISING_RPM_S : accelRpmS < -I_RISING_RPM_S;
        if (!saturated && (Math.abs(error) < I_BAND_RPM || !onItsWay)) {
            integral = Math.max(-I_MAX, Math.min(I_MAX, integral + kI * error * dt));
        }
        // Never reverse: when the wheels are above the target (overshoot, or the target was lowered) they coast down
        // instead of being driven backward.
        setPower(Math.max(0.0, raw) * TUNED_VOLTAGE / compensationVoltage());
    }

    /** Battery voltage for compensation; a reading that can't be real (sensor glitch) means no compensation. */
    private double compensationVoltage() {
        double v = getBatteryVoltage();
        return v < MIN_REAL_VOLTAGE ? TUNED_VOLTAGE : v;
    }

    /** Battery voltage now (what the Driver Hub shows). */
    public double getBatteryVoltage() {
        return voltageSensor.getVoltage();
    }

    private void setPower(double power) {
        power = Math.max(-1.0, Math.min(1.0, power));
        lastPower = power;
        wheel1.setPower(power);
        wheel2.setPower(power);
    }

    public void setOn(boolean on) {
        if (on != this.on) {
            integral = 0.0;
            accelRpmS = 0.0;
            setBraking(!on && BRAKE_WHEN_OFF);
        }
        this.on = on;
    }

    private void setBraking(boolean brake) {
        DcMotor.ZeroPowerBehavior b = brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        wheel1.setZeroPowerBehavior(b);
        wheel2.setZeroPowerBehavior(b);
    }

    /** Integral's share of the power (before voltage compensation), for telemetry. */
    public double getIntegral() {
        return integral;
    }

    public boolean isOn() {
        return on;
    }

    public void setTargetRpm(double rpm) {
        targetRpm = Math.max(MIN_RPM, Math.min(rpm, MAX_RPM));
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /** Speed the control uses (wheel 2). */
    public double getRpm() {
        return rpm;
    }

    public double getRpm1() {
        return Math.abs(wheel1.getVelocity()) * 60.0 / TICKS_PER_REV;
    }

    public double getRpm2() {
        return Math.abs(wheel2.getVelocity()) * 60.0 / TICKS_PER_REV;
    }

    /** Power sent to the motors last loop. */
    public double getPower() {
        return lastPower;
    }

    public boolean isAtSpeed() {
        return on && Math.abs(rpm - targetRpm) < AT_SPEED_TOL_RPM;
    }

    public void stop() {
        on = false;
        integral = 0.0;
        setBraking(BRAKE_WHEN_OFF);
        setPower(0.0);
        rpm = 0.0;
    }
}
