package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vision.Cell;

/** {@link ShootAndParkAuto} for the RED alliance. */
@Autonomous(name = "Red: Shoot + Park", group = "Competition", preselectTeleOp = "Drive TeleOp Red")
public class RedShootAndParkAuto extends ShootAndParkAuto {

    @Override
    protected Cell.Alliance alliance() {
        return Cell.Alliance.RED;
    }
}
