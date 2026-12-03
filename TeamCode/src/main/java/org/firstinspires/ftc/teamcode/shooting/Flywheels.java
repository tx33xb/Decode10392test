package org.firstinspires.ftc.teamcode.shooting;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The two shooter flywheels, last season's control: speed read from wheel 2's encoder,
 * power = kP x (target - speed) + kF x target, the same power sent to both motors.
 *
 * Voltage compensation: every power is scaled by TUNED_VOLTAGE / battery voltage, so the shooter behaves as if the
 * battery were always at the voltage it was tuned at: a low battery doesn't undershoot, a fresh one doesn't
 * overshoot. The motors take raw power (RUN_WITHOUT_ENCODER) for this to work: in RUN_USING_ENCODER the SDK reads
 * the power as a speed request and already holds it, so scaling it would change the speed instead.
 *
 * Added for low speeds: a stopped wheel needs more push to start than to keep turning, so when the wheels are on but
 * haven't moved for {@link #KICK_AFTER_S}, they get {@link #KICK_POWER} until they turn (at most {@link #KICK_MAX_S}),
 * then the normal control takes over.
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

    // Last season's tuning (its I and D were 0).
    public static double kP = 0.0001;
    public static double kF = 0.00018;
    /**
     * Battery voltage the shooter was tuned at, as the Driver Hub showed it while tuning. Every power is scaled by
     * this / current voltage. 13.2 = last season's; set it to the Driver Hub reading when you tune the RPMs.
     */
    public static double TUNED_VOLTAGE = 13.2;

    public static double START_RPM = 50.0;
    public static double RPM_STEP = 1.0;
    public static double MIN_RPM = 0.0;
    public static double MAX_RPM = 4500.0;
    /** Start kick: wheels count as stopped below this (RPM); kick after stopped this long (s). */
    public static double KICK_BELOW_RPM = 5.0;
    public static double KICK_AFTER_S = 0.3;
    /** Kick power, and the longest one kick lasts (s). */
    public static double KICK_POWER = 0.2;
    public static double KICK_MAX_S = 0.25;
    /** Within this (RPM) of the target counts as ready to shoot. */
    public static double AT_SPEED_TOL_RPM = 100.0;

    private final DcMotorEx wheel1, wheel2;
    private final VoltageSensor voltageSensor;
    private double targetRpm = START_RPM;
    private double rpm = 0.0;
    private double lastPower = 0.0;
    private boolean on = false;
    private final ElapsedTime stoppedFor = new ElapsedTime();
    private final ElapsedTime kickFor = new ElapsedTime();
    private boolean kicking = false;

    public Flywheels(HardwareMap hardwareMap) {
        wheel1 = hardwareMap.get(DcMotorEx.class, NAME_1);
        wheel2 = hardwareMap.get(DcMotorEx.class, NAME_2);
        wheel1.setDirection(REVERSED_1 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        wheel2.setDirection(REVERSED_2 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{wheel1, wheel2}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // raw power, so voltage compensation works; encoder still reads
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    /** True if both flywheel motors are in the robot config. */
    public static boolean isConfigured(HardwareMap hardwareMap) {
        return hardwareMap.tryGet(DcMotorEx.class, NAME_1) != null && hardwareMap.tryGet(DcMotorEx.class, NAME_2) != null;
    }

    /** Call every loop. */
    public void update() {
        if (!on) {
            setPower(0.0);
            rpm = 0.0;
            return;
        }
        // abs: reads positive whichever way the encoder counts
        rpm = Math.abs(wheel2.getVelocity()) * 60.0 / TICKS_PER_REV;

        boolean stopped = Math.max(rpm, getRpm1()) < KICK_BELOW_RPM;
        if (!stopped || targetRpm <= 0.0) stoppedFor.reset();
        if (kicking && (!stopped || kickFor.seconds() > KICK_MAX_S)) {
            kicking = false;
            stoppedFor.reset(); // give the normal control a chance before kicking again
        } else if (!kicking && stoppedFor.seconds() > KICK_AFTER_S) {
            kicking = true;
            kickFor.reset();
        }
        double power = kicking ? KICK_POWER : kP * (targetRpm - rpm) + kF * targetRpm;
        setPower(power * TUNED_VOLTAGE / getBatteryVoltage());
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
        if (on && !this.on) stoppedFor.reset();
        this.on = on;
        kicking = false;
    }

    /** True while giving a stopped wheel its start kick. */
    public boolean isKicking() {
        return kicking;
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
        kicking = false;
        setPower(0.0);
        rpm = 0.0;
    }
}
