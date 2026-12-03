package org.firstinspires.ftc.teamcode.vision;

/**
 * Read-only source of the current HIVE target, for autonomous or TeleOp code. It only reports where the target
 * is; moving the robot stays with Pedro Pathing and the caller decides what (if anything) to do with it.
 *
 * Example in a Pedro auto:
 * <pre>
 *     TargetData t = targeting.getTarget();
 *     if (t.isValid()) {
 *         Pose p = follower.pose();   // com.pedropathing.math.Pose, heading in radians
 *         Vec3 onField = t.fieldsPosition(p.x(), p.y(), p.heading());
 *     }
 * </pre>
 */
public interface TargetProvider {
    /** Latest filtered target; never null ({@link TargetData#NONE} when nothing is tracked). */
    TargetData getTarget();
}
