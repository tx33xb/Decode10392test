package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.shooting.Flywheels;

/**
 * Raw-power flywheel check: no speed control, just a fixed power to both wheels, and what each encoder reads.
 * Shows whether both encoders work, whether Flywheels.TICKS_PER_REV is right, and the number for kF.
 *
 * After START: Y (△) = on / off. D-pad up / down = power +/- 5%.
 *
 * - kF: at a steady speed, the "kF here" line (power per RPM, corrected to 13.2 V).
 * - Both wheels should show about the same RPM; one stuck near 0 while spinning = that encoder isn't reading.
 */
@TeleOp(name = "Test: Flywheels Raw Power", group = "Test")
public class FlywheelTest extends OpMode {

    private DcMotorEx wheel1, wheel2;
    private VoltageSensor battery;
    private double power = 0.1;
    private boolean on = false;
    private boolean lastY = false, lastUp = false, lastDown = false;

    @Override
    public void init() {
        wheel1 = hardwareMap.get(DcMotorEx.class, Flywheels.NAME_1);
        wheel2 = hardwareMap.get(DcMotorEx.class, Flywheels.NAME_2);
        wheel1.setDirection(Flywheels.REVERSED_1 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        wheel2.setDirection(Flywheels.REVERSED_2 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{wheel1, wheel2}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        battery = hardwareMap.voltageSensor.iterator().next();
    }

    @Override
    public void loop() {
        if (gamepad1.y && !lastY) on = !on;
        if (gamepad1.dpad_up && !lastUp) power = Math.min(power + 0.05, 1.0);
        if (gamepad1.dpad_down && !lastDown) power = Math.max(power - 0.05, 0.0);
        lastY = gamepad1.y;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        double p = on ? power : 0.0;
        wheel1.setPower(p);
        wheel2.setPower(p);

        double volts = battery.getVoltage();
        double rpm1 = wheel1.getVelocity() * 60.0 / Flywheels.TICKS_PER_REV;
        double rpm2 = wheel2.getVelocity() * 60.0 / Flywheels.TICKS_PER_REV;

        telemetry.addData("Power", "%.0f%%  %s  (Y on/off, D-pad up/down)", power * 100, on ? "ON" : "off");
        telemetry.addData("Wheel 1 (" + Flywheels.NAME_1 + ")", "%.0f RPM  (%d ticks)", rpm1, wheel1.getCurrentPosition());
        telemetry.addData("Wheel 2 (" + Flywheels.NAME_2 + ")", "%.0f RPM  (%d ticks)", rpm2, wheel2.getCurrentPosition());
        telemetry.addData("Battery", "%.2f V", volts);
        double rpm = Math.max(Math.abs(rpm1), Math.abs(rpm2));
        if (on && rpm > 50) {
            telemetry.addData("kF here", "%.6f  (power per RPM at 13.2 V; current kF %.6f)",
                    p * volts / Flywheels.TUNED_VOLTAGE / rpm, Flywheels.kF);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        wheel1.setPower(0.0);
        wheel2.setPower(0.0);
    }
}
