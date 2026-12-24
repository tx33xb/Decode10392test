package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vision.Cell;

/** {@link LoadingZoneAuto} for the RED alliance. */
@Autonomous(name = "Red", group = "Competition", preselectTeleOp = "Drive TeleOp Red")
public class RedLoadingZoneAuto extends LoadingZoneAuto {

    @Override
    protected Cell.Alliance alliance() {
        return Cell.Alliance.RED;
    }
}
