package org.firstinspires.ftc.teamcode.aiming;

import org.firstinspires.ftc.teamcode.vision.Cell;

/**
 * Where the robot starts the auto and where it parks in the LOADING ZONE, in the {@link FieldAim} frame (in, deg).
 * Used by the autos (start and drive) and by the TeleOp (start spot when it runs without the auto first).
 *
 * Field (competition manual figures 9-2 and 9-3): each LOADING ZONE is one TILE long (23 in) by 11 in deep, against
 * its own alliance wall, one TILE away from a corner. Red's is the 2nd TILE from the FAR wall, blue's the 2nd TILE
 * from the AUDIENCE wall, so the field is turned 180°, not mirrored: blue poses are red's turned around the center.
 *
 * RED start: in the TILE between the far corner and the LOADING ZONE, back against the FAR wall, facing the audience
 * (along the red wall toward the LOADING ZONE), right side {@link #WALL_GAP_IN} off the red wall. BLUE: the same in
 * the audience corner, back against the AUDIENCE wall, facing the far side, left side WALL_GAP_IN off the blue wall.
 */
public final class FieldPoses {

    /** Robot length / width (in): its center sits half of this from the wall it's backed against. */
    public static double ROBOT_LENGTH_IN = 18.0, ROBOT_WIDTH_IN = 18.0;
    /**
     * Gap (in) between the robot's side and the alliance wall at the start. Not 0: a robot still touching the wall
     * at the end gets no LEAVE points. Must stay under 11 in so the robot ends partly in the LOADING ZONE.
     */
    public static double WALL_GAP_IN = 2.0;
    /**
     * How far the auto drives forward (in). The LOADING ZONE starts 6 in in front of the robot (one TILE from the
     * wall it starts against, minus the robot's 18 in), so 12 puts the front 6 in into it.
     */
    public static double DRIVE_IN = 12.0;
    /**
     * How far the defense autos drive (in): 36. The LOADING ZONE is 24 in long and starts 6 in ahead of the robot
     * (18 in long), so the front ends 6 in past the zone's far end with 12 in of the robot still in it: a PARK as long
     * as any of it is in, up to 48.
     */
    public static double DEFENSE_DRIVE_IN = 36.0;

    private FieldPoses() {}

    /** Auto start {x, y, heading deg}. */
    public static double[] autoStart(Cell.Alliance alliance) {
        return forAlliance(alliance, new double[]{
                WALL_GAP_IN + ROBOT_WIDTH_IN / 2.0, 144.0 - ROBOT_LENGTH_IN / 2.0, -90.0});
    }

    /**
     * Where an auto that drives {@code driveIn} forward from the start parks, partly in the LOADING ZONE
     * {x, y, heading deg}: also the TeleOp start without an auto.
     */
    public static double[] autoEnd(Cell.Alliance alliance, double driveIn) {
        return forAlliance(alliance, new double[]{
                WALL_GAP_IN + ROBOT_WIDTH_IN / 2.0, 144.0 - ROBOT_LENGTH_IN / 2.0 - driveIn, -90.0});
    }

    /** A RED pose as is, or turned 180° around the field center for BLUE. */
    private static double[] forAlliance(Cell.Alliance alliance, double[] red) {
        if (alliance == Cell.Alliance.RED) return red;
        return new double[]{144.0 - red[0], 144.0 - red[1], red[2] + 180.0};
    }
}
