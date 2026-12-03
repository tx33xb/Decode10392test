package org.firstinspires.ftc.teamcode.vision;

import java.util.EnumMap;
import java.util.Map;

/**
 * Where each tag's CELL opening center is, written in that tag's own frame (inches).
 *
 * Tag frame (AprilTag / FTC SDK convention): origin at the tag center, x to the tag's right and y toward the
 * tag's bottom as printed, z pointing INTO the tag (away from a camera looking at it). The tags face the floor
 * from the CELL's bottom face, so z points up into the CELL.
 *
 * Values come from the FTC SDK's official BIOBUZZ cluster layout (Vision 12.0.0,
 * AprilTagGameDatabase.getBioBuzzTagLibrary()), which places each tag relative to a cluster origin that FTC
 * documents as roughly the center of the CELL opening:
 *     slot 0 at (-6.50, 7.19, -5.62), slot 1 at (-2.75, 7.19, -5.62),
 *     slot 2 at ( 2.75, 7.19, -5.62), slot 3 at ( 6.50, 7.19, -5.62)   (same for all four CELLS)
 * The cluster and its tags share one orientation, so the opening is simply the negative of that position.
 *
 * Every ID has its own entry so a single tag can be corrected after measuring the real field.
 */
public final class TagOffsets {

    /**
     * Extra shift from the opening center to the point actually aimed at, in the tag frame (inches).
     * E.g. z = +2 aims 2 in deeper into the CELL. Tune empirically; 0 = aim at the opening center.
     */
    public static Vec3 AIM_ADJUST = Vec3.ZERO;

    private static final Map<HiveTag, Vec3> OPENING_IN_TAG = new EnumMap<>(HiveTag.class);

    static {
        put(HiveTag.T30,  6.50, -7.19, 5.62);
        put(HiveTag.T31,  2.75, -7.19, 5.62);
        put(HiveTag.T32, -2.75, -7.19, 5.62);
        put(HiveTag.T33, -6.50, -7.19, 5.62);

        put(HiveTag.T34,  6.50, -7.19, 5.62);
        put(HiveTag.T35,  2.75, -7.19, 5.62);
        put(HiveTag.T36, -2.75, -7.19, 5.62);
        put(HiveTag.T37, -6.50, -7.19, 5.62);

        put(HiveTag.T38,  6.50, -7.19, 5.62);
        put(HiveTag.T39,  2.75, -7.19, 5.62);
        put(HiveTag.T40, -2.75, -7.19, 5.62);
        put(HiveTag.T41, -6.50, -7.19, 5.62);

        put(HiveTag.T42,  6.50, -7.19, 5.62);
        put(HiveTag.T43,  2.75, -7.19, 5.62);
        put(HiveTag.T44, -2.75, -7.19, 5.62);
        put(HiveTag.T45, -6.50, -7.19, 5.62);
    }

    private TagOffsets() {}

    public static void put(HiveTag tag, double x, double y, double z) {
        OPENING_IN_TAG.put(tag, new Vec3(x, y, z));
    }

    /** Opening center (plus {@link #AIM_ADJUST}) in this tag's frame, inches. */
    public static Vec3 aimPointInTag(HiveTag tag) {
        Vec3 opening = OPENING_IN_TAG.get(tag);
        return (opening == null ? Vec3.ZERO : opening).plus(AIM_ADJUST);
    }
}
