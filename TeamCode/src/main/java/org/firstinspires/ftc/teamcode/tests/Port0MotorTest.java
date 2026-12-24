package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.hardware.DcMotorImpl;

/**
 * Runs whatever motor is plugged into motor port 0 of the Control Hub at full power (1.0) from START until STOP.
 * Goes by port number, not by config name, so it works no matter what the motor is called in the config.
 */
@TeleOp(name = "Test: Motor port 0", group = "Test")
public class Port0MotorTest extends OpMode {

    private static final int PORT = 0;
    private static final double POWER = 1.0;

    private DcMotor motor;
    private String hubName = "none";

    @Override
    public void init() {
        DcMotorController controller = null;
        for (DcMotorController c : hardwareMap.getAll(DcMotorController.class)) {
            String name = hardwareMap.getNamesOf(c).isEmpty() ? "" : hardwareMap.getNamesOf(c).iterator().next();
            if (controller == null || name.contains("Control Hub")) {
                controller = c;
                hubName = name;
            }
        }
        if (controller != null) {
            motor = new DcMotorImpl(controller, PORT);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    @Override
    public void loop() {
        if (motor == null) {
            telemetry.addData("Motor", "no motor controller found");
            telemetry.update();
            return;
        }
        motor.setPower(POWER);
        telemetry.addData("Hub", hubName);
        telemetry.addData("Port", PORT);
        telemetry.addData("Power", "%.2f", POWER);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (motor != null) motor.setPower(0);
    }
}
