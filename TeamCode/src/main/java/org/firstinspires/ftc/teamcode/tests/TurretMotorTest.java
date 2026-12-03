package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.aiming.Turret;

/**
 * Does the turret motor turn? Plain power, no encoder at all.
 *
 * After START: left stick up = forward, down = backward; how far you push = how fast (up to 50%).
 * On the turret there's only 45° of room to the right: keep turns short.
 */
@TeleOp(name = "Test: Turret Motor", group = "Test")
public class TurretMotorTest extends OpMode {

    /** Most power the stick gives. */
    private static final double MAX_POWER = 0.5;

    private DcMotor motor;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotor.class, Turret.NAME);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void loop() {
        double power = -gamepad1.left_stick_y * MAX_POWER; // stick up reads negative
        motor.setPower(power);

        telemetry.addData("Motor", "\"%s\" on %s, port %d", Turret.NAME, motor.getConnectionInfo(),
                motor.getPortNumber());
        telemetry.addData("Power", "%.0f%%  (left stick up / down)", power * 100);
        telemetry.update();
    }

    @Override
    public void stop() {
        motor.setPower(0.0);
    }
}
