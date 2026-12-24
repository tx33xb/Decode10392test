package org.firstinspires.ftc.teamcode.shooting;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The ramp's two servos (normal position servos, not continuous rotation), one on each side, always sent the same
 * position. They're usually mounted mirror-image, so one turns the opposite way: {@link #REVERSED_2}.
 *
 * While the up button is held the ramp moves up, while the down button is held it moves down, at
 * {@link #SPEED_PER_S}; it stays where it is when both are released.
 *
 * It doesn't move at INIT: the first command comes on the first button press, starting from {@link #START_POS}.
 * Watch the "Ramp" telemetry while moving it to find the real top and bottom, then set {@link #MIN_POS} /
 * {@link #MAX_POS} so it can't push past them.
 */
public class Ramp {

    /** Robot config names. */
    public static String NAME_1 = "ramp1";
    public static String NAME_2 = "ramp2";
    /** Set REVERSED_1 true if "up" moves the ramp down. REVERSED_2: true when servo 2 is mounted mirror-image. */
    public static boolean REVERSED_1 = false;
    public static boolean REVERSED_2 = true;
    /** Servo position limits (0..1). Narrow these to the ramp's real bottom and top once seen on telemetry. */
    public static double MIN_POS = 0.0, MAX_POS = 1.0;
    /** Position the first press starts from (the servo's position isn't known before it's commanded). */
    public static double START_POS = 0.5;
    /** How fast it moves while a button is held (servo position per second; 0.5 = full range in 2 s). */
    public static double SPEED_PER_S = 0.5;

    private final Servo servo1, servo2;
    private double position = START_POS;
    private boolean commanded = false;

    public Ramp(HardwareMap hardwareMap) {
        servo1 = hardwareMap.get(Servo.class, NAME_1);
        servo2 = hardwareMap.get(Servo.class, NAME_2);
        servo1.setDirection(REVERSED_1 ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        servo2.setDirection(REVERSED_2 ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    /** True if both ramp servos are in the robot config. */
    public static boolean isConfigured(HardwareMap hardwareMap) {
        return hardwareMap.tryGet(Servo.class, NAME_1) != null && hardwareMap.tryGet(Servo.class, NAME_2) != null;
    }

    /** Call every loop with the buttons and the loop time (s). */
    public void update(boolean up, boolean down, double dt) {
        if (up == down) return; // neither, or both: stay
        position += (up ? 1 : -1) * SPEED_PER_S * dt;
        position = Math.max(MIN_POS, Math.min(MAX_POS, position));
        servo1.setPosition(position);
        servo2.setPosition(position);
        commanded = true;
    }

    /** Servo position last sent (0..1). */
    public double getPosition() {
        return position;
    }

    /** False until the first button press: until then the servo hasn't been told anything. */
    public boolean isCommanded() {
        return commanded;
    }
}
