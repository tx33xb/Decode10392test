package org.firstinspires.ftc.teamcode.vision;

/**
 * The four BIOBUZZ scoring CELLS. Each HIVE (one per alliance) has two CELLS, one at each end; the HIVE pivots
 * so only one of its two CELLS faces up at a time (competition manual 9.6.2).
 */
public enum Cell {
    RED_FAR(Alliance.RED, Side.FAR),
    RED_AUDIENCE(Alliance.RED, Side.AUDIENCE),
    BLUE_AUDIENCE(Alliance.BLUE, Side.AUDIENCE),
    BLUE_FAR(Alliance.BLUE, Side.FAR);

    public enum Alliance { RED, BLUE }

    /** FAR = the CELL on the side of the field opposite the audience. */
    public enum Side { FAR, AUDIENCE }

    /** Alliance the CELL belongs to; also identifies its HIVE (one HIVE per alliance). */
    public final Alliance alliance;
    public final Side side;

    Cell(Alliance alliance, Side side) {
        this.alliance = alliance;
        this.side = side;
    }

    /** The HIVE this CELL is part of. */
    public Alliance hive() {
        return alliance;
    }
}
