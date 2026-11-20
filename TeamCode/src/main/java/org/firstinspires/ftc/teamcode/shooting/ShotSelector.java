package org.firstinspires.ftc.teamcode.shooting;

import org.firstinspires.ftc.teamcode.vision.TargetData;

/**
 * Suggests shooter settings for the current target. Only suggests: it never runs the shooter. The shooter
 * code decides whether to use {@link Recommendation#setting} after checking {@link Recommendation#usable}.
 */
public final class ShotSelector {

    /** Below this target confidence no shot is recommended. */
    public static double MIN_CONFIDENCE = 0.6;

    private ShotSelector() {}

    public static final class Recommendation {
        public final boolean usable;
        /** Why it isn't usable (or "ok"). */
        public final String reason;
        /** Interpolated setting, or null when not usable. */
        public final ShotSetting setting;
        public final GamePiece piece;
        public final double distanceIn;

        Recommendation(boolean usable, String reason, ShotSetting setting, GamePiece piece, double distanceIn) {
            this.usable = usable;
            this.reason = reason;
            this.setting = setting;
            this.piece = piece;
            this.distanceIn = distanceIn;
        }

        @Override
        public String toString() {
            return usable ? piece + " " + setting : piece + ": " + reason;
        }
    }

    public static Recommendation recommend(TargetData target, GamePiece piece) {
        return recommend(target, piece, ShotCalibration.tableFor(piece));
    }

    public static Recommendation recommend(TargetData target, GamePiece piece, ShotTable table) {
        double d = target.horizontalDistance;
        if (!target.isValid()) return new Recommendation(false, "no target", null, piece, d);
        if (target.confidence < MIN_CONFIDENCE) {
            return new Recommendation(false, String.format("low confidence %.2f", target.confidence), null, piece, d);
        }
        if (table.isEmpty()) return new Recommendation(false, "not calibrated", null, piece, d);
        ShotSetting setting = table.lookup(d);
        if (setting == null) {
            return new Recommendation(false, String.format("%.0f in outside calibrated %.0f-%.0f in",
                    d, table.minDistance(), table.maxDistance()), null, piece, d);
        }
        return new Recommendation(true, "ok", setting, piece, d);
    }
}
