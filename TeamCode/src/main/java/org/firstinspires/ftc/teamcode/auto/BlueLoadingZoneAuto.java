package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vision.Cell;

/** {@link LoadingZoneAuto} for the BLUE alliance. */
@Autonomous(name = "Blue", group = "Competition", preselectTeleOp = "Drive TeleOp Blue")
public class BlueLoadingZoneAuto extends LoadingZoneAuto {

    @Override
    protected Cell.Alliance alliance() {
        return Cell.Alliance.BLUE;
    }
}
