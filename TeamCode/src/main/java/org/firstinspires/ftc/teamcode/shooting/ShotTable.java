package org.firstinspires.ftc.teamcode.shooting;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Measured shots sorted by distance. Between two measured distances the settings are interpolated in a straight
 * line between just those two neighbours, so the overall curve can be any shape: add more points where the
 * shooter's behaviour changes quickly. Outside the measured range nothing is extrapolated.
 */
public class ShotTable {

    private final List<ShotSetting> points = new ArrayList<>();

    public ShotTable add(ShotSetting point) {
        points.add(point);
        Collections.sort(points, new Comparator<ShotSetting>() {
            @Override
            public int compare(ShotSetting a, ShotSetting b) {
                return Double.compare(a.distanceIn, b.distanceIn);
            }
        });
        return this;
    }

    public boolean isEmpty() {
        return points.isEmpty();
    }

    public List<ShotSetting> getPoints() {
        return Collections.unmodifiableList(points);
    }

    public double minDistance() {
        return points.isEmpty() ? Double.NaN : points.get(0).distanceIn;
    }

    public double maxDistance() {
        return points.isEmpty() ? Double.NaN : points.get(points.size() - 1).distanceIn;
    }

    public boolean inRange(double distanceIn) {
        return !points.isEmpty() && distanceIn >= minDistance() && distanceIn <= maxDistance();
    }

    /** Interpolated setting at this distance, or null if the table is empty or the distance is outside it. */
    public ShotSetting lookup(double distanceIn) {
        if (!inRange(distanceIn)) return null;
        for (int i = 1; i < points.size(); i++) {
            ShotSetting lo = points.get(i - 1), hi = points.get(i);
            if (distanceIn <= hi.distanceIn) {
                double span = hi.distanceIn - lo.distanceIn;
                return span <= 0 ? hi : lo.lerp(hi, (distanceIn - lo.distanceIn) / span);
            }
        }
        return points.get(0); // single point, distance equal to it
    }
}
