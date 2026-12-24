package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vision.Cell;

/** {@link ShootAndParkAuto} for the BLUE alliance. */
@Autonomous(name = "Blue: Shoot + Park", group = "Competition", preselectTeleOp = "Drive TeleOp Blue")
public class BlueShootAndParkAuto extends ShootAndParkAuto {

    @Override
    protected Cell.Alliance alliance() {
        return Cell.Alliance.BLUE;
    }
}
