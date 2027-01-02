package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.FieldPositions.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.FieldPositions.Cell;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * The whole robot in one object. Works in TeleOp and Autonomous.
 *
 *   Bot bot = new Bot(hardwareMap, Alliance.RED);
 *   bot.setPose(startPose);              // once, at START
 *   ...every loop:
 *   bot.drive(forward, strafe, turn, slow, aim);
 *   bot.autoAdjust();                    // RPM + servo from distance
 *   bot.update();                        // ONCE per loop, last
 *
 *   bot.cannon    - flywheel + angle servo (Shooter)
 *   bot.intake    - intake motor + blockers (Intake)
 *   bot.flowerArm - flower arm, 2 servos (FlowerArm; skipped if not configured)
 *   bot.follower  - Pedro follower, for paths in Autonomous
 *
 * Robot configuration: "Cannon" (motor), "Intake" (motor), "AngleServo",
 * "RightBlocker", "LeftBlocker", "LeftFlowerArm", "RightFlowerArm" (servos), plus the drive motors and
 * localizer named in your Pedro Constants.
 */
public class Bot {

    // ===================== HARDWARE NAMES =====================

    public static final String CANNON_MOTOR  = "Cannon";
    public static final String ANGLE_SERVO   = "AngleServo";
    public static final String INTAKE_MOTOR  = "Intake";
    public static final String RIGHT_BLOCKER = "RightBlocker";
    public static final String LEFT_BLOCKER  = "LeftBlocker";
    public static final String LEFT_FLOWER_ARM  = "LeftArm";
    public static final String RIGHT_FLOWER_ARM = "RightArm";

    // ===================== ROBOT SETTINGS =====================

    /** 0 if the cannon shoots out the FRONT of the robot, 180 if out the BACK. */
    public static double CANNON_FACING_OFFSET_DEG = 180.0;
    /**
     * Distance from the robot's centre (Pedro tracks the centre) to its BACK edge.
     * Your test distances were measured from the back. MEASURE IT on your robot.
     */
    public static double ROBOT_CENTER_TO_BACK_IN = 7.5;

    // ===================== AUTO-AIM TUNING =====================

    /** Turn power per radian of heading error. Raise if aiming is slow, lower if it wobbles. */
    public static double AIM_KP = 1.2;
    public static double AIM_KI = 0.0;
    /** Damping (uses the robot's turn speed). Raise if it overshoots the target heading. */
    public static double AIM_KD = 0.06;
    /** Max turn power while aiming. */
    public static double AIM_MAX_TURN = 0.7;
    /** Counted as "aimed" inside this many degrees. */
    public static double AIM_TOLERANCE_DEG = 2.0;

    // ===================== DRIVING =====================

    public static double STICK_DEADZONE  = 0.05;
    // Slow mode: our linear equation, speed = (END - START) * stick + START.
    /** Slow mode speed when the stick just leaves the deadzone (enough to get the robot moving). */
    public static double SLOW_MODE_START = 0.1;
    /** Slow mode speed at full stick. */
    public static double SLOW_MODE_END   = 0.4;

    // ===================== PARTS =====================

    public final Follower follower;
    public final Shooter cannon;
    public final Intake intake;
    public final FlowerArm flowerArm;

    private final PIDController aimPid = new PIDController(AIM_KP, AIM_KI, AIM_KD);
    private Alliance alliance;
    private Cell targetCell = null;   // the nearest CELL of the HIVE (re-picked every loop)
    private boolean wasAiming = false;
    private boolean aiming = false;
    private double aimTrimIn = 0.0;   // + = aim this many inches further LEFT at the CELL

    public Bot(HardwareMap hardwareMap, Alliance alliance) {
        // Bulk reads make every loop faster (better flywheel and drive control).
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.create(hardwareMap);
        cannon = new Shooter(hardwareMap, CANNON_MOTOR, ANGLE_SERVO);
        intake = new Intake(hardwareMap, INTAKE_MOTOR, RIGHT_BLOCKER, LEFT_BLOCKER);
        flowerArm = new FlowerArm(hardwareMap, LEFT_FLOWER_ARM, RIGHT_FLOWER_ARM);
        this.alliance = alliance;
    }

    // ===================== SETUP =====================

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    /** Tell Pedro where the robot is (call once at START). */
    public void setPose(Pose pose) {
        follower.setPose(pose);
        follower.update();
        targetCell = null;   // re-pick the CELL from the new position
    }

    /**
     * The CELL being targeted: always the NEAREST of the HIVE's two CELLs.
     * It switches automatically once the other CELL is clearly closer (see FieldPositions).
     */
    public Cell targetCell() {
        targetCell = FieldPositions.cellFor(alliance, follower.pose(), targetCell);
        return targetCell;
    }

    public Pose getPose() {
        return follower.pose();
    }

    /** Field-centric heading reset: the robot must point straight away from the driver. */
    public void resetHeading() {
        follower.setHeading(Math.toRadians(FieldPositions.driverForwardDeg(alliance)));
    }

    // ===================== DRIVING =====================

    /**
     * Field-centric drive. Values are like the sticks, with natural signs:
     *   forward: + = away from the driver   (GamepadEx.getLeftY())
     *   strafe:  + = to the driver's right  (GamepadEx.getLeftX())
     *   turn:    + = clockwise              (GamepadEx.getRightX())
     * slow: drive and turn speed follow the linear equation, from SLOW_MODE_START to SLOW_MODE_END.
     * aim:  the robot turns the cannon to the nearest CELL (the turn value is ignored).
     */
    public void drive(double forward, double strafe, double turn, boolean slow, boolean aim) {
        // Pedro wants +strafe = LEFT and +turn = COUNTER-clockwise, so those two are flipped.
        double f = deadzone(forward);
        double s = -deadzone(strafe);
        double t = -deadzone(turn);
        if (slow) {
            // Use how far the stick is pushed in total, so the drive direction stays exact.
            double push = Math.hypot(forward, strafe);
            double k = push < STICK_DEADZONE ? 0.0 : slowSpeed(push) / push;
            f = forward * k;
            s = -strafe * k;
            t = -Math.signum(turn) * slowSpeed(Math.abs(turn));
        }

        Pose pose = follower.pose();
        DrivePowers powers = ManualDrive.fieldCentric(
                f, s, t,
                pose.heading(),
                -Math.toRadians(FieldPositions.driverForwardDeg(alliance)));

        if (aim) {
            if (!wasAiming) aimPid.reset();
            // Pedro's heading lock replaces the turn power; driving (forward/strafe) is kept.
            powers = ManualDrive.headingLock(follower, aimPid, powers, aimTargetHeading());
            powers = new DrivePowers(powers.forward(), powers.strafe(),
                    Range.clip(powers.turn(), -AIM_MAX_TURN, AIM_MAX_TURN));
        }
        wasAiming = aim;
        aiming = aim;

        follower.manual(powers);
    }

    // ===================== AIM =====================

    /** Heading (radians) that points the cannon at the targeted CELL's aim point, plus the aim trim. */
    public double aimTargetHeading() {
        Pose p = follower.pose();
        Pose aim = FieldPositions.cellAim(alliance, targetCell());
        double dx = aim.x() - p.x();
        double dy = aim.y() - p.y();
        // Turns the trim from inches at the CELL into an angle, so 1 in is 1 in at any distance.
        double trim = Math.atan2(aimTrimIn, Math.hypot(dx, dy));
        return Math.atan2(dy, dx) + trim + Math.toRadians(CANNON_FACING_OFFSET_DEG);
    }

    /**
     * Moves the aim sideways at the CELL, in inches. + = left, - = right, as seen looking
     * from the robot toward the CELL. Used by auto-aim; the shot distance is not changed.
     */
    public void adjustAimTrim(double inches) { aimTrimIn += inches; }
    public double getAimTrim()               { return aimTrimIn; }

    /** Clears every trim: RPM, angle servo, aim and flower arm. */
    public void clearTrims() {
        cannon.clearTrims();
        aimTrimIn = 0.0;
        flowerArm.clearTrim();
    }

    /** How far off the aim is, in degrees (-180..180). */
    public double aimErrorDeg() {
        return Math.toDegrees(wrap(aimTargetHeading() - follower.pose().heading()));
    }

    public boolean isAimed() {
        return Math.abs(aimErrorDeg()) <= AIM_TOLERANCE_DEG;
    }

    public boolean isAiming() {
        return aiming;
    }

    // ===================== AIMING HELPERS FOR PATHS =====================

    /**
     * A pose at (x, y) whose heading points the CANNON at the CELL nearest (x, y).
     * End a path here to arrive already aimed.
     */
    public Pose shootingPose(double x, double y) {
        return shootingPose(x, y, nearestCell(x, y));
    }

    /** Same, aiming at a chosen CELL. */
    public Pose shootingPose(double x, double y, Cell cell) {
        Pose aim = FieldPositions.cellAim(alliance, cell);
        double heading = Math.atan2(aim.y() - y, aim.x() - x) + Math.toRadians(CANNON_FACING_OFFSET_DEG);
        return new Pose(x, y, Angle.normalize(heading));
    }

    /** The CELL nearest the spot (x, y). */
    public Cell nearestCell(double x, double y) {
        return FieldPositions.cellFor(alliance, FieldPositions.point(x, y), null);
    }

    /**
     * A path heading that keeps the CANNON pointed at a CELL for the whole path,
     * e.g. Paths.line(a, b).heading(bot.cannonFacingCell(Cell.ONE)). Good for shooting while moving.
     */
    public Interpolator cannonFacingCell(Cell cell) {
        Interpolator facing = Interpolator.facingPoint(FieldPositions.cellAim(alliance, cell));
        double offset = Math.toRadians(CANNON_FACING_OFFSET_DEG);
        return (curve, t) -> Angle.normalize(facing.interpolate(curve, t) + offset);
    }

    /**
     * Returns the path with a speed limit while it runs, as a fraction of the robot's
     * top speed (0.4 = 40%). Handy for intaking. Needs Pedro's Foresight algorithm
     * (the Pedro 3 default); with any other algorithm the path is returned unchanged.
     */
    public Path limitSpeed(Path path, double fractionOfMax) {
        if (follower.algorithm() instanceof Foresight) {
            ForesightConfig config = ((Foresight) follower.algorithm()).config;
            return path.with(config.maxPathSpeed.at(fractionOfMax));
        }
        return path;
    }

    // ===================== DISTANCE =====================

    /** Distance from the BACK of the robot to the targeted CELL's distance point, in inches. */
    public double shotDistance() {
        Pose p = follower.pose();
        Pose d = FieldPositions.cellDistance(alliance, targetCell());
        return Math.hypot(d.x() - p.x(), d.y() - p.y()) - ROBOT_CENTER_TO_BACK_IN;
    }

    /** Sets the cannon's RPM and angle from the current shot distance. */
    public void autoAdjust() {
        cannon.AutoAdjust(shotDistance());
    }

    /** True when the cannon is at speed AND aimed. */
    public boolean isReadyToFire() {
        return cannon.isAtSpeed() && isAimed();
    }

    // ===================== LOOP =====================

    /** Call ONCE per loop, after drive()/follow() and autoAdjust(). */
    public void update() {
        follower.update();
        cannon.update();
    }

    /** Stops everything. */
    public void stop() {
        cannon.stop();
        intake.Stop();
        follower.stop();
        // (the flower arm is a servo: it simply stays where it is)
    }

    /** Adds the robot's main numbers to telemetry (you still call telemetry.update()). */
    public void addTelemetry(Telemetry telemetry) {
        Pose p = follower.pose();
        Cell cell = targetCell();
        Pose aim = FieldPositions.cellAim(alliance, cell);
        Pose dist = FieldPositions.cellDistance(alliance, cell);
        double shot = shotDistance();
        boolean inRange = shot >= Shooter.FIT_MIN_DIST && shot <= Shooter.FIT_MAX_DIST;

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pose", formatPose(p));
        telemetry.addData("Target CELL", cell);
        telemetry.addData("CELL aim / distance point", "(%.1f, %.1f) / (%.1f, %.1f)",
                aim.x(), aim.y(), dist.x(), dist.y());
        telemetry.addData("Shot distance (back of robot)", "%.1f in%s",
                shot, inRange ? "" : "  OUTSIDE TESTED RANGE (19-74)");
        telemetry.addData("Aim", "%s  error %.1f deg%s",
                isAimed() ? "AIMED" : "not aimed", aimErrorDeg(), aiming ? "  (aiming)" : "");
        telemetry.addData("Cannon", "%s  target %.0f  actual %.0f RPM",
                cannon.isEnabled() ? "ON" : "OFF", cannon.getTargetRpm(), cannon.getRpm());
        if (cannon.angle != null) {
            telemetry.addData("Angle servo", "%.3f", cannon.angle.getPosition());
        }
        telemetry.addData("Trims", "RPM %+.0f  servo %+.3f", cannon.getRpmTrim(), cannon.getServoTrim());
        telemetry.addData("Aim trim", aimTrimIn == 0 ? "0 in"
                : String.format("%.0f in %s", Math.abs(aimTrimIn), aimTrimIn > 0 ? "LEFT" : "RIGHT"));
        telemetry.addData("AT SPEED", cannon.isAtSpeed() ? "YES" : "no");
        telemetry.addData("Boost count", "%d  (should go up once per shot)", cannon.getBoostCount());
        telemetry.addData("READY TO FIRE", isReadyToFire() ? "YES - FIRE" : "no");
        telemetry.addData("Intake", "%.0f%%   blockers %s",
                intake.getPower() * 100, intake.isBlockerOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Flower arm", !flowerArm.isConfigured() ? "not configured"
                : String.format("%s  trim %+.1f%%", flowerArm.isUp() ? "UP" : "DOWN", flowerArm.getTrim() * 100));
    }

    // ===================== HELPERS =====================

    private static double deadzone(double v) {
        return Math.abs(v) < STICK_DEADZONE ? 0.0 : v;
    }

    /** Slow mode's linear equation. push = how far the stick is pushed, 0 to 1. */
    private static double slowSpeed(double push) {
        if (push < STICK_DEADZONE) return 0.0;
        return (SLOW_MODE_END - SLOW_MODE_START) * Math.min(push, 1.0) + SLOW_MODE_START;
    }

    /** Wraps an angle to -PI..PI. */
    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    public static String formatPose(Pose p) {
        if (p == null) return "none";
        return String.format("x %.1f  y %.1f  heading %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}