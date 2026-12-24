package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Intake + transfer test.
 * Left stick:  up = intake forward at full power, down = reverse at full power.
 * Right stick: up = transfer forward at 50% power, down = reverse at 50% power.
 * Centered sticks stop the motors.
 *
 * Configure port 0 as "intake" and port 1 as "transfer".
 */
@TeleOp(name = "Intake Test", group = "Test")
public class IntakeTest extends LinearOpMode {
    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_POWER = 0.5;
    private static final double DEADZONE = 0.2;

    @Override
    public void runOpMode() {
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor transfer = hardwareMap.get(DcMotor.class, "transfer");

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.addLine("Ready. Left stick = intake, right stick = transfer.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Gamepad Y axis is negative when pushed up
            double intakePower = stickToPower(-gamepad1.left_stick_y, INTAKE_POWER);
            double transferPower = stickToPower(-gamepad1.right_stick_y, TRANSFER_POWER);

            intake.setPower(intakePower);
            transfer.setPower(transferPower);

            telemetry.addData("Intake power", "%.2f", intakePower);
            telemetry.addData("Transfer power", "%.2f", transferPower);
            telemetry.update();
        }
    }

    private static double stickToPower(double stick, double power) {
        if (stick > DEADZONE) return power;
        if (stick < -DEADZONE) return -power;
        return 0;
    }
}
