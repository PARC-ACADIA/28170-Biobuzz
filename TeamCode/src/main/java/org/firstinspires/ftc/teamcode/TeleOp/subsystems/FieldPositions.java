package org.firstinspires.ftc.teamcode.TeleOp.subsystems;

import com.pedropathing.math.Pose;

/**
 * Every stored field position in one place: start positions, the middle line,
 * the HIVE aim and distance points, and driver perspective.
 *
 * Pedro coordinates: inches, the field is 144 x 144, (0,0) is a corner.
 * Headings are typed in DEGREES here and converted to radians for Pedro.
 *
 * Each alliance has 2 HIVEs. The robot targets HIVE ONE while it is on the
 * low side of the middle line, and HIVE TWO once it crosses to the high side.
 * Each HIVE has an AIM point (where the cannon points) and a DISTANCE point
 * (what the distance -> RPM / servo formulas measure to).
 */
public final class FieldPositions {

    private FieldPositions() {}

    public enum Alliance { RED, BLUE }
    public enum StartSpot { CLOSE, FAR }
    /** ONE = the HIVE on the low side of the middle line, TWO = the high side. */
    public enum Hive { ONE, TWO }
    public enum Axis { X, Y }

    // ===================== START POSITIONS =====================
    // The robot BELIEVES it is exactly here when the OpMode starts.

    public static final Pose RED_CLOSE_START  = pose(9, 60, 0);
    public static final Pose RED_FAR_START    = pose(9, 108, 0);
    public static final Pose BLUE_CLOSE_START = pose(135, 60, 180);
    public static final Pose BLUE_FAR_START   = pose(135, 108, 180);

    // ===================== MIDDLE LINE =====================
    // The line that decides which HIVE to target.
    // MIDDLE_LINE_AXIS = X means a line at x = MIDDLE_LINE (robot x below it -> HIVE ONE).
    // MIDDLE_LINE_AXIS = Y means a line at y = MIDDLE_LINE (robot y below it -> HIVE ONE).

    public static final Axis MIDDLE_LINE_AXIS = Axis.X;
    public static final double MIDDLE_LINE = 72.0;
    /**
     * The robot must cross this many inches PAST the line before the target switches,
     * so it doesn't flicker between HIVEs while driving along the line.
     */
    public static final double MIDDLE_LINE_DEADBAND_IN = 3.0;

    // ===================== RED HIVES =====================

    // HIVE ONE (low side of the middle line)
    public static final Pose RED_HIVE_ONE_AIM      = point(57.0, 72.0);
    public static final Pose RED_HIVE_ONE_DISTANCE = point(57.0, 86.0);
    // HIVE TWO (high side of the middle line)
    public static final Pose RED_HIVE_TWO_AIM      = point(57.0, 72.0);
    public static final Pose RED_HIVE_TWO_DISTANCE = point(84.0, 72.0);

    // ===================== BLUE HIVES =====================
    // PLACEHOLDERS (copied from red): measure these for blue.

    public static final Pose BLUE_HIVE_ONE_AIM      = point(57.0, 72.0);
    public static final Pose BLUE_HIVE_ONE_DISTANCE = point(57.0, 86.0);
    public static final Pose BLUE_HIVE_TWO_AIM      = point(84.0, 72.0);
    public static final Pose BLUE_HIVE_TWO_DISTANCE = point(84.0, 72.0);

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

    public static Pose hiveAim(Alliance alliance, Hive hive) {
        if (alliance == Alliance.RED) return hive == Hive.ONE ? RED_HIVE_ONE_AIM : RED_HIVE_TWO_AIM;
        return hive == Hive.ONE ? BLUE_HIVE_ONE_AIM : BLUE_HIVE_TWO_AIM;
    }

    public static Pose hiveDistance(Alliance alliance, Hive hive) {
        if (alliance == Alliance.RED) return hive == Hive.ONE ? RED_HIVE_ONE_DISTANCE : RED_HIVE_TWO_DISTANCE;
        return hive == Hive.ONE ? BLUE_HIVE_ONE_DISTANCE : BLUE_HIVE_TWO_DISTANCE;
    }

    public static double driverForwardDeg(Alliance alliance) {
        return alliance == Alliance.RED ? RED_DRIVER_FORWARD_DEG : BLUE_DRIVER_FORWARD_DEG;
    }

    /**
     * Which HIVE to target from this pose. current = the HIVE targeted last loop
     * (or null for "no previous choice"): the target only switches once the robot
     * is MIDDLE_LINE_DEADBAND_IN past the line.
     */
    public static Hive hiveFor(Pose robot, Hive current) {
        double position = MIDDLE_LINE_AXIS == Axis.X ? robot.x() : robot.y();
        if (current == null) {
            return position < MIDDLE_LINE ? Hive.ONE : Hive.TWO;
        }
        if (current == Hive.ONE && position > MIDDLE_LINE + MIDDLE_LINE_DEADBAND_IN) return Hive.TWO;
        if (current == Hive.TWO && position < MIDDLE_LINE - MIDDLE_LINE_DEADBAND_IN) return Hive.ONE;
        return current;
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