package org.firstinspires.ftc.teamcode.vision;

/**
 * Every BIOBUZZ HIVE AprilTag, listed one by one (competition manual section 9.9). Each CELL has a cluster of
 * 4 tags on one sticker on its bottom face, facing the floor.
 *
 * {@code slot} is the tag's place in its cluster, 0..3 in increasing x of the SDK cluster layout
 * (AprilTagGameDatabase.getBioBuzzTagLibrary()). Where each tag sits relative to its CELL opening is in
 * {@link TagOffsets}, not inferred from the ID.
 */
public enum HiveTag {
    T30(30, Cell.RED_FAR, 0),
    T31(31, Cell.RED_FAR, 1),
    T32(32, Cell.RED_FAR, 2),
    T33(33, Cell.RED_FAR, 3),

    T34(34, Cell.RED_AUDIENCE, 0),
    T35(35, Cell.RED_AUDIENCE, 1),
    T36(36, Cell.RED_AUDIENCE, 2),
    T37(37, Cell.RED_AUDIENCE, 3),

    T38(38, Cell.BLUE_AUDIENCE, 0),
    T39(39, Cell.BLUE_AUDIENCE, 1),
    T40(40, Cell.BLUE_AUDIENCE, 2),
    T41(41, Cell.BLUE_AUDIENCE, 3),

    T42(42, Cell.BLUE_FAR, 0),
    T43(43, Cell.BLUE_FAR, 1),
    T44(44, Cell.BLUE_FAR, 2),
    T45(45, Cell.BLUE_FAR, 3);

    public final int id;
    public final Cell cell;
    public final int slot;
    public final Cell.Alliance alliance;
    public final Cell.Side side;

    HiveTag(int id, Cell cell, int slot) {
        this.id = id;
        this.cell = cell;
        this.slot = slot;
        this.alliance = cell.alliance;
        this.side = cell.side;
    }

    /** The HIVE tag with this ID, or null if it isn't one (e.g. a stray or misread tag). */
    public static HiveTag fromId(int id) {
        for (HiveTag tag : values()) {
            if (tag.id == id) return tag;
        }
        return null;
    }

    @Override
    public String toString() {
        return id + " " + cell + " slot " + slot;
    }
}
