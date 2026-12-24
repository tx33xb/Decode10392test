package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;

import org.firstinspires.ftc.teamcode.aiming.Turret;

/**
 * Measures Turret.TICKS_PER_DEG and Turret.REVERSED by hand, without counting gear teeth. The turret never powers:
 * it floats the whole time.
 *
 * 1. Turret pointing straight forward, press A.
 * 2. Turn it by hand counter-clockwise (to the robot's left, seen from above) until it points straight out the left
 *    side, exactly 90° (square to the frame), and press B.
 * 3. Copy the numbers shown into Turret.java. Repeat a couple of times; they should agree within about 1%.
 *
 * X starts over.
 *
 * Motor check (after START): hold D-pad LEFT / RIGHT to drive the turret slowly left / right with the motor. If it
 * turns, the motor and gears are connected; the ticks then show what the encoder counts for a powered turn.
 * D-pad UP / DOWN raises / lowers that power (10% to 40%).
 */
@TeleOp(name = "Test: Turret Calibration", group = "Test")
public class TurretCalibration extends OpMode {

    /** goBILDA 5203 312 rpm (19.2:1), the turret motor: encoder ticks per turn of its output shaft. */
    private static final double MOTOR_TICKS_PER_REV = 537.7;
    /** How far step 2 turns the turret (deg). */
    private static final double TURN_DEG = 90.0;
    /** Power for the D-pad motor check; starts low, since the turret can only go 45° to the right. */
    private double checkPower = 0.1;
    private boolean lastUp = false, lastDown = false;

    private Turret turret;
    private DcMotorController hub;     // the hub the turret motor is on, to show every encoder port on it
    private int turretPort;
    private Integer forwardTicks = null, turnedTicks = null;
    private boolean lastA = false, lastB = false, lastX = false;

    @Override
    public void init() {
        turret = new Turret(hardwareMap); // resets the encoder and floats
        DcMotor motor = hardwareMap.get(DcMotor.class, Turret.NAME);
        hub = motor.getController();
        turretPort = motor.getPortNumber();
    }

    @Override
    public void init_loop() {
        step();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_up && !lastUp) checkPower = Math.min(checkPower + 0.05, 0.4);
        if (gamepad1.dpad_down && !lastDown) checkPower = Math.max(checkPower - 0.05, 0.1);
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        double power = gamepad1.dpad_left ? checkPower : gamepad1.dpad_right ? -checkPower : 0.0;
        turret.drivePower(power);
        telemetry.addData("Motor check (D-pad L/R)", "%s  at %.0f%% (D-pad up/down)",
                power == 0.0 ? "off" : power > 0 ? "driving LEFT" : "driving RIGHT", checkPower * 100);
        step();
    }

    @Override
    public void stop() {
        turret.release();
    }

    private void step() {
        int ticks = turret.getTicks();
        if (gamepad1.a && !lastA) {
            forwardTicks = ticks;
            turnedTicks = null;
        }
        if (gamepad1.b && !lastB && forwardTicks != null) turnedTicks = ticks;
        if (gamepad1.x && !lastX) forwardTicks = turnedTicks = null;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;

        telemetry.addData("Turret ticks", "%d  (config: motor port %d)", ticks, turretPort);
        // Every encoder on this hub: the port whose count changes while turning the turret is where its cable is.
        telemetry.addData("Encoders 0 / 1 / 2 / 3", "%d / %d / %d / %d",
                hub.getMotorCurrentPosition(0), hub.getMotorCurrentPosition(1),
                hub.getMotorCurrentPosition(2), hub.getMotorCurrentPosition(3));
        if (forwardTicks == null) {
            telemetry.addLine("1. Point the turret straight FORWARD, press A");
        } else if (turnedTicks == null) {
            telemetry.addData("Forward at", forwardTicks);
            telemetry.addData("Turned so far", ticks - forwardTicks);
            telemetry.addLine("2. Turn it by hand to the LEFT (counter-clockwise) until it points straight");
            telemetry.addLine("   out the LEFT side (90°, square to the frame), press B");
        } else {
            int delta = turnedTicks - forwardTicks;
            if (Math.abs(delta) < 20) {
                telemetry.addLine("Barely moved: is the encoder cable in Expansion Hub encoder port 3? X = start over");
            } else {
                double ticksPerDeg = Math.abs(delta) / TURN_DEG;
                // Counter-clockwise must count up. The current REVERSED setting already flips the count it reads.
                boolean reversed = (delta < 0) != Turret.REVERSED;
                double ratio = ticksPerDeg * 360.0 / MOTOR_TICKS_PER_REV;
                telemetry.addLine("Put these in aiming/Turret.java:");
                telemetry.addData("  TICKS_PER_DEG", "%.3f", ticksPerDeg);
                telemetry.addData("  REVERSED", reversed);
                telemetry.addLine();
                telemetry.addData("Gear ratio motor → turret", "%.2f : 1", ratio);
                telemetry.addLine("X = measure again (should agree within about 1%)");
            }
        }
        telemetry.update();
    }
}
