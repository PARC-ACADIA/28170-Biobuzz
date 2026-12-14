package org.firstinspires.ftc.teamcode.TeleOp.subsystems;

import com.pedropathing.math.Pose;

/**
 * Every stored field position in one place: start positions, HIVE aim points,
 * HIVE distance points and driver perspective.
 *
 * Pedro coordinates: inches, the field is 144 x 144, (0,0) is a corner.
 * Headings are typed in DEGREES here and converted to radians for Pedro.
 *
 * There are 2 buckets (the red HIVE and the blue HIVE), and each has its own
 * AIM point (where the cannon points) and DISTANCE point (what the
 * distance -> RPM / servo formulas measure to).
 */
public final class FieldPositions {

    private FieldPositions() {}

    public enum Alliance { RED, BLUE }
    public enum StartSpot { CLOSE, FAR }

    // ===================== START POSITIONS =====================
    // The robot BELIEVES it is exactly here when the OpMode starts.

    public static final Pose RED_CLOSE_START  = pose(9, 60, 0);
    public static final Pose RED_FAR_START    = pose(9, 108, 0);
    public static final Pose BLUE_CLOSE_START = pose(135, 60, 180);
    public static final Pose BLUE_FAR_START   = pose(135, 108, 180);

    // ===================== HIVE AIM POINTS (aiming only) =====================

    public static final Pose RED_HIVE_AIM  = point(57.0, 72.0);
    public static final Pose BLUE_HIVE_AIM = point(84.0, 72.0);

    // ===================== HIVE DISTANCE POINTS (RPM / servo only) =====================
    // The spot your test distances were measured TO.

    public static final Pose RED_HIVE_DISTANCE  = point(57.0, 86.0);
    public static final Pose BLUE_HIVE_DISTANCE = point(84.0, 72.0);

    // ===================== DRIVER PERSPECTIVE =====================
    // Field direction (degrees) that is "straight away" from each driver station.

    public static final double RED_DRIVER_FORWARD_DEG  = 0.0;
    public static final double BLUE_DRIVER_FORWARD_DEG = 180.0;

    // ===================== LOOKUPS =====================

    public static Pose startPose(Alliance alliance, StartSpot spot) {
        if (alliance == Alliance.RED) {
            return spot == StartSpot.CLOSE ? RED_CLOSE_START : RED_FAR_START;
        }
        return spot == StartSpot.CLOSE ? BLUE_CLOSE_START : BLUE_FAR_START;
    }

    public static Pose hiveAim(Alliance alliance) {
        return alliance == Alliance.RED ? RED_HIVE_AIM : BLUE_HIVE_AIM;
    }

    public static Pose hiveDistance(Alliance alliance) {
        return alliance == Alliance.RED ? RED_HIVE_DISTANCE : BLUE_HIVE_DISTANCE;
    }

    public static double driverForwardDeg(Alliance alliance) {
        return alliance == Alliance.RED ? RED_DRIVER_FORWARD_DEG : BLUE_DRIVER_FORWARD_DEG;
    }

    // ===================== HELPERS =====================

    /** A pose from inches and a heading in DEGREES. */
    public static Pose pose(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    /** A field point (heading unused). */
    public static Pose point(double x, double y) {
        return new Pose(x, y, 0);
    }
}