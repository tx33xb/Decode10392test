package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.vision.Cell;

/** {@link LoadingZoneAuto} for the RED alliance, driving further (FieldPoses.DEFENSE_DRIVE_IN). */
@Autonomous(name = "Red Defense", group = "Competition", preselectTeleOp = "Red Defense Tele")
public class RedDefenseAuto extends LoadingZoneAuto {

    @Override
    protected Cell.Alliance alliance() {
        return Cell.Alliance.RED;
    }

    @Override
    protected double driveIn() {
        return FieldPoses.DEFENSE_DRIVE_IN;
    }
}
