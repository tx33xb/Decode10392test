package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.shooting.Ramp;

import java.util.Locale;

/**
 * Moves the ramp servo "ramp1" ({@link Ramp#NAME_1}) with gamepad 1's left stick: push up and it turns one way,
 * push down and it turns back; the further the push, the faster. Let go and it stays. It doesn't move until the stick
 * is first pushed, starting from the middle (0.5). Unplug ramp2 first if the two are linked, so they can't fight.
 */
@TeleOp(name = "Test: Servo ramp1", group = "Test")
public class ServoTest extends OpMode {

    /** Servo position per second at full stick (0.5 = whole range in 2 s). */
    private static final double SPEED_PER_S = 0.5;
    private static final double DEADZONE = 0.05;

    private Servo servo;
    private double position = 0.5;
    private boolean commanded = false;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        servo = hardwareMap.tryGet(Servo.class, Ramp.NAME_1);
        if (servo != null) servo.setDirection(Ramp.REVERSED_1 ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    @Override
    public void start() {
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        if (servo == null) {
            telemetry.addData("Servo", "no servo \"%s\" in the config (type: Servo)", Ramp.NAME_1);
            telemetry.update();
            return;
        }

        double stick = -gamepad1.left_stick_y; // up = +
        if (Math.abs(stick) > DEADZONE) {
            position = Math.max(0.0, Math.min(1.0, position + stick * SPEED_PER_S * dt));
            servo.setPosition(position);
            commanded = true;
        }

        telemetry.addLine("Left stick up / down moves \"" + Ramp.NAME_1 + "\"");
        telemetry.addData("Position", commanded ? String.format(Locale.US, "%.2f", position) : "not moved yet");
        telemetry.update();
    }
}
