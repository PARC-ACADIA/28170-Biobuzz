package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;

/**
 * Every stored field position in one place: start positions, the HIVE's two
 * CELLs, and driver perspective.
 *
 * Pedro coordinates: inches, the field is 144 x 144, (0,0) is a corner.
 * Headings are typed in DEGREES here and converted to radians for Pedro.
 *
 * Each alliance's HIVE has 2 CELLs (ONE and TWO). The robot always targets
 * the NEAREST CELL (the one whose DISTANCE point is closer). The switch happens
 * halfway between the two CELLs, like an invisible middle line, but only once
 * the other CELL is CELL_SWITCH_DEADBAND_IN closer, so it doesn't flicker.
 *
 * Each CELL has an AIM point (where the cannon points) and a DISTANCE point
 * (what the distance -> RPM / servo formulas measure to, and what "nearest" uses).
 */
public final class FieldPositions {

    private FieldPositions() {}

    /**
     * Inside size of the field in inches, wall to wall (as in the Pedro visualizer):
     * six 24 in tiles = 144 in, minus the walls covering 1.25 in on each side.
     */
    public static final double FIELD_SIZE = 141.5;

    public enum Alliance { RED, BLUE }
    public enum StartSpot { CLOSE, FAR }
    /** The two CELLs of an alliance's HIVE. */
    public enum Cell { ONE, TWO }

    // ===================== START POSITIONS =====================
    // The robot BELIEVES it is exactly here (including the heading) when the OpMode starts.

    public static final Pose RED_CLOSE_START  = pose(55.5, 8.5, 270); //Old: 9,60,0
    public static final Pose RED_FAR_START    = pose(9, 108, 0);
    public static final Pose BLUE_CLOSE_START = pose(85, 132, 270);   // facing the HIVE, start
    public static final Pose BLUE_FAR_START   = pose(132, 58, 180);

    // ===================== RED HIVE CELLS =====================

    public static final Pose RED_CELL_ONE_AIM      = point(57.0, 82.0);
    public static final Pose RED_CELL_ONE_DISTANCE = point(57.0, 89.0);
    public static final Pose RED_CELL_TWO_AIM      = point(57.0, 58.0);
    public static final Pose RED_CELL_TWO_DISTANCE = point(57.0, 51.0);

    // ===================== BLUE HIVE CELLS =====================

    /** CHECK THIS: y = 0 is the field wall. Was it meant to be 88? */
    public static final Pose BLUE_CELL_ONE_AIM      = point(84.0, 72.0);
    public static final Pose BLUE_CELL_ONE_DISTANCE = point(84.0, 88.0);   // the CELL at the start
    public static final Pose BLUE_CELL_TWO_AIM      = point(84.0, 72.0);
    public static final Pose BLUE_CELL_TWO_DISTANCE = point(84.0, 53.0);

    /** The other CELL must be this many inches closer before the target switches. */
    public static final double CELL_SWITCH_DEADBAND_IN = 3.0;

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

    public static Pose cellAim(Alliance alliance, Cell cell) {
        if (alliance == Alliance.RED) return cell == Cell.ONE ? RED_CELL_ONE_AIM : RED_CELL_TWO_AIM;
        return cell == Cell.ONE ? BLUE_CELL_ONE_AIM : BLUE_CELL_TWO_AIM;
    }

    public static Pose cellDistance(Alliance alliance, Cell cell) {
        if (alliance == Alliance.RED) return cell == Cell.ONE ? RED_CELL_ONE_DISTANCE : RED_CELL_TWO_DISTANCE;
        return cell == Cell.ONE ? BLUE_CELL_ONE_DISTANCE : BLUE_CELL_TWO_DISTANCE;
    }

    public static Cell otherCell(Cell cell) {
        return cell == Cell.ONE ? Cell.TWO : Cell.ONE;
    }

    public static double driverForwardDeg(Alliance alliance) {
        return alliance == Alliance.RED ? RED_DRIVER_FORWARD_DEG : BLUE_DRIVER_FORWARD_DEG;
    }

    /**
     * The NEAREST CELL to the robot. current = the CELL targeted last loop (or null for
     * "no previous choice"): the target only switches once the other CELL is
     * CELL_SWITCH_DEADBAND_IN inches closer.
     */
    public static Cell cellFor(Alliance alliance, Pose robot, Cell current) {
        double toOne = distanceTo(robot, cellDistance(alliance, Cell.ONE));
        double toTwo = distanceTo(robot, cellDistance(alliance, Cell.TWO));
        if (current == null) return toOne <= toTwo ? Cell.ONE : Cell.TWO;
        if (current == Cell.ONE && toTwo < toOne - CELL_SWITCH_DEADBAND_IN) return Cell.TWO;
        if (current == Cell.TWO && toOne < toTwo - CELL_SWITCH_DEADBAND_IN) return Cell.ONE;
        return current;
    }

    // ===================== HELPERS =====================

    /**
     * Mirrors a RED pose to the BLUE side across x = 72 (x -> 144 - x, heading flipped).
     * Only correct if the field is mirrored that way; check one pose on the real field first.
     */
    public static Pose mirror(Pose red) {
        return new Pose(144.0 - red.x(), red.y(), Math.PI - red.heading());
    }

    /**
     * Turns a RED pose half-way round the field centre to get the BLUE pose:
     * x -> FIELD_SIZE - x, y -> FIELD_SIZE - y, heading + 180 deg. This matches a field where blue's
     * side is red's side rotated, e.g. red (59, 9, 270) -> blue (82.5, 132.5, 90).
     */
    public static Pose rotate180(Pose red) {
        return new Pose(FIELD_SIZE - red.x(), FIELD_SIZE - red.y(), red.heading() + Math.PI);
    }

    /** The pose as-is for RED, rotated half-way round the field for BLUE. */
    public static Pose forAllianceRotated(Pose red, Alliance alliance) {
        return alliance == Alliance.RED ? red : rotate180(red);
    }

    /** The pose as-is for RED, mirrored for BLUE. */
    public static Pose forAlliance(Pose red, Alliance alliance) {
        return alliance == Alliance.RED ? red : mirror(red);
    }

    /** A pose from inches and a heading in DEGREES. */
    public static Pose pose(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    /** A field point (heading unused). */
    public static Pose point(double x, double y) {
        return new Pose(x, y, 0);
    }

    private static double distanceTo(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }
}