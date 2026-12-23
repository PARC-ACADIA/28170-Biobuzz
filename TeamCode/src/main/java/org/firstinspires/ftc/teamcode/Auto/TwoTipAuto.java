package org.firstinspires.ftc.teamcode.Auto;

import static org.firstinspires.ftc.teamcode.subsystems.AutoCommands.*;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.AutoCommand;
import org.firstinspires.ftc.teamcode.subsystems.Bot;
import org.firstinspires.ftc.teamcode.subsystems.FieldPositions;
import org.firstinspires.ftc.teamcode.subsystems.FieldPositions.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.PoseStorage;

/**
 * Two-TIP Autonomous.
 *
 *   1. START at (59, 9), heading 270 (the cannon on the back faces the HIVE). Spin up the
 *      cannon (about 2 s), then shoot the 4 preloads. It stays spinning for the later shots.
 *   2. GARDEN: drive to the garden and sweep up its 4 balls with the intake on.
 *   3. Drive AROUND the HIVE (it sits in the middle of the field) to the shooting spot (58, 122)
 *      and shoot those 4.
 *   4. FLOWER: lower the RAMP (flower arm) and stop in front of the nearby FLOWER. Start the
 *      intake and drive slowly into the FLOWER, so its balls roll out down the ramp into the
 *      intake. Back out, raise the ramp, drive back to the shooting spot and shoot again.
 *   5. PARK in the LOADING ZONE.
 *
 * SAFETY: whatever is happening, at PARK_BY_SECONDS the robot stops and drives to park,
 * so it always gets the AUTO PARK points. Every step also has its own time limit.
 *
 * Positions are written for RED and turned half-way round the field for BLUE
 * (red (59, 9, 270) -> blue (82.5, 132.5, 90)).
 *
 * GARDEN, FLOWER, LOADING ZONE and HIVE positions come from the Pedro visualizer's BIOBUZZ
 * field map. Check them on the real field (drive there in TeleOp and read "Pose").
 *
 * INIT (gamepad 1): D-pad left / right = RED / BLUE.
 *
 * HOW TO CHANGE THE ROUTE
 *   Positions: edit the RED values in "POSITIONS" below (inches, headings in degrees).
 *              BLUE is worked out from them automatically. The shooting-spot heading is
 *              worked out too, so the cannon always faces the nearest CELL.
 *   Shapes:    edit the "Path ..." lines in runOpMode (Paths.line / curve / through / path,
 *              with .linear / .constant / .tangent headings).
 *   Order:     edit the list inside sequence(...): each line is one step, run top to bottom.
 *   Timing:    edit "SETTINGS" (speeds are fractions of top speed; times are seconds).
 */
@Autonomous(name = "Two Tip Auto", group = "Competition", preselectTeleOp = "Main TeleOp")
public class TwoTipAuto extends LinearOpMode {

    // =====================================================================
    //  POSITIONS: RED side, inches, headings in degrees
    // =====================================================================

    /** Where the robot is placed at the start: back (cannon) toward the HIVE. */
    private static final Pose START = FieldPositions.pose(59, 9, 270);

    /** Shooting spot (given). The heading is worked out so the cannon faces the nearest CELL. */
    private static final double SHOOT_X = 58, SHOOT_Y = 122;

    /**
     * GARDEN: the 4 balls lie along the bottom wall in the bottom-left corner (x about 1-10).
     * The robot drives along the wall facing the corner (heading 180), intake first.
     */
    private static final Pose GARDEN_START = FieldPositions.pose(36, 8, 180);
    private static final Pose GARDEN_END   = FieldPositions.pose(10, 8, 180);
    /**
     * Before turning toward the GARDEN, the robot backs 6 in off the bottom wall: an 18 in
     * robot's corners swing out to 12.7 in from its centre while it turns.
     */
    private static final Pose OFF_WALL      = FieldPositions.point(59, 15);
    private static final Pose GARDEN_APPROACH = FieldPositions.point(40, 15);

    /**
     * Route up the left side: between the Red Alliance FLOWER (left wall, y about 44-50)
     * and the red HIVE (x about 46-69, y about 52-96).
     */
    private static final Pose LEFT_LANE_LOW  = FieldPositions.point(26, 60);
    /** Park route from low on the field: this point first, so the robot stays clear of the HIVE's corner. */
    private static final Pose PARK_LANE      = FieldPositions.point(26, 36);
    private static final Pose LEFT_LANE_HIGH = FieldPositions.point(30, 104);

    /**
     * Scoring-Side FLOWER on the top wall: x 43.4-50.1 (centre 46.75), its tip at y 137.7.
     * FLOWER_FRONT: where the robot stops to lower the ramp (front about 7 in from the FLOWER).
     *               Move it further back (smaller y) if the ramp needs more room to come down.
     * FLOWER_IN:    where the robot drives to, intaking (front 0.2 in from the FLOWER's tip:
     *               Pedro's small position error makes it touch). Larger y = push in further.
     */
    private static final Pose FLOWER_FRONT = FieldPositions.pose(46.75, 122, 90);
    private static final Pose FLOWER_IN    = FieldPositions.pose(46.75, 128.5, 90);

    /**
     * Red LOADING ZONE: the box on the left wall (x 0-11, y 96-120). PARK only needs the robot
     * partly inside it; at (14, 118) the robot's left 6 in and lower 11 in are inside.
     */
    private static final Pose LOADING_ZONE = FieldPositions.pose(14, 118, 90);

    // =====================================================================
    //  SETTINGS
    // =====================================================================

    // Shooting, per round: SHOOT_INTAKE_SECONDS = total time the intake runs (including the
    // delay), GATE_DELAY_SECONDS = time the intake runs before the gate opens.
    private static final double PRELOAD_SHOOT_INTAKE_SECONDS = 3;
    private static final double GARDEN_SHOOT_INTAKE_SECONDS  = 3;
    private static final double FLOWER_SHOOT_INTAKE_SECONDS  = 3;
    private static final double GATE_DELAY_SECONDS           = 0;
    /**
     * Before the first shot: longest time to wait for the cannon to reach speed (it takes
     * about 2 s from stopped). The wait ends early as soon as the cannon is at speed.
     */
    private static final double SPIN_UP_MAX_SECONDS          = 2.5;
    private static final double SWEEP_SPEED           = 0.4;   // fraction of top speed in the GARDEN
    private static final double SETTLE_AFTER_SWEEP    = 0.3;   // s, let the last ball get pulled in
    /** Time for the ramp to come down before driving in (servo travel). */
    private static final double RAMP_DOWN_SECONDS     = 0.4;
    /** Speed while driving into the FLOWER, as a fraction of top speed (gentle contact). */
    private static final double FLOWER_DRIVE_IN_SPEED = 0.3;
    /** Time to sit against the FLOWER, intaking, while the balls roll down the ramp. */
    private static final double FLOWER_INTAKE_SECONDS = 1.5;
    /** At this many seconds into AUTO, stop everything and go park (AUTO is 30 s). */
    private static final double PARK_BY_SECONDS       = 26.0;

    private Alliance alliance = Alliance.RED;

    @Override
    public void runOpMode() {
        Bot bot = new Bot(hardwareMap, alliance);
        GamepadEx driver = new GamepadEx(gamepad1);

        // ---------- INIT: pick the alliance ----------
        while (opModeInInit()) {
            driver.readButtons();
            if (driver.wasJustPressed(GamepadKeys.Button.DPAD_LEFT))  alliance = Alliance.RED;
            if (driver.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) alliance = Alliance.BLUE;
            bot.setAlliance(alliance);

            telemetry.addLine("=== TWO TIP AUTO ===");
            telemetry.addData("Alliance (D-pad L/R)", alliance);
            telemetry.addData("Place the robot at", Bot.formatPose(side(START)));
            telemetry.update();
        }
        if (isStopRequested()) return;

        // ---------- START: positions and paths ----------
        bot.setAlliance(alliance);
        Pose start = side(START);
        bot.setPose(start);

        Pose gardenStart  = side(GARDEN_START);
        Pose gardenEnd    = side(GARDEN_END);
        Pose laneLow      = side(LEFT_LANE_LOW);
        Pose laneHigh     = side(LEFT_LANE_HIGH);
        Pose shootSpot    = side(FieldPositions.point(SHOOT_X, SHOOT_Y));
        Pose shoot        = bot.shootingPose(shootSpot.x(), shootSpot.y());
        Pose flowerFront  = side(FLOWER_FRONT);
        Pose flowerIn     = side(FLOWER_IN);

        // Start -> GARDEN: back straight off the wall, turn toward the GARDEN while driving, then
        // ease down next to the wall facing the corner
        Pose offWall  = side(OFF_WALL);
        Pose approach = side(GARDEN_APPROACH);
        Path toGarden = Paths.path(
                Paths.line(start, offWall).constant(start),
                Paths.line(offWall, approach).linear(start, gardenStart),
                Paths.line(approach, gardenStart).constant(gardenStart));
        // Sweep the GARDEN slowly, facing the same way
        Path sweep = bot.limitSpeed(Paths.line(gardenStart, gardenEnd).constant(gardenStart), SWEEP_SPEED);
        // GARDEN -> up the left lane (past the FLOWER and the HIVE) -> shooting spot, arriving aimed
        Path toShoot = Paths.through(gardenEnd, laneLow, laneHigh, shoot).linear(gardenEnd, shoot);
        // Shooting spot -> in front of the FLOWER (turning to face it)
        Path toFlowerFront = Paths.line(shoot, flowerFront).linear(shoot, flowerFront);
        // Drive slowly straight into the FLOWER, then straight back out
        Path driveIntoFlower = bot.limitSpeed(
                Paths.line(flowerFront, flowerIn).constant(flowerFront), FLOWER_DRIVE_IN_SPEED);
        Path backOutOfFlower = Paths.line(flowerIn, flowerFront).constant(flowerFront);
        // In front of the FLOWER -> shooting spot, turning so the cannon faces the CELL
        Path backToShoot = Paths.line(flowerFront, shoot).linear(flowerFront, shoot);

        // ---------- The Autonomous ----------
        AutoCommand routine = sequence(
                // 1. Spin the cannon up, then shoot the 4 preloads straight from the start: it is
                //    already aimed (within about 2 deg), and turning against the wall would scrape it
                spinUp(bot, SPIN_UP_MAX_SECONDS),               // cannon on, wait until at speed
                shoot(bot, PRELOAD_SHOOT_INTAKE_SECONDS, GATE_DELAY_SECONDS),

                // 2. GARDEN: collect 4
                parallel(
                        follow(bot, toGarden, 4.0),
                        intakeOn(bot)),                         // blockers stay closed while intaking
                follow(bot, sweep, 4.0),
                waitSeconds(SETTLE_AFTER_SWEEP),
               // intakeOff(bot),

                // 3. Around the HIVE to (58, 122), shoot 4
                follow(bot, toShoot, 5.0), intakeOff(bot),
                aim(bot, 1),
                shoot(bot, GARDEN_SHOOT_INTAKE_SECONDS, GATE_DELAY_SECONDS),
                flowerArmDown(bot),                             // ramp down before driving to the FLOWER

                // 4. FLOWER: (ramp already coming down) drive in front of it, drive in intaking,
                //    back out, ramp up
                follow(bot, toFlowerFront, 2.0),
                waitSeconds(RAMP_DOWN_SECONDS),
                intakeOn(bot),
                follow(bot, driveIntoFlower, 2.0),              // slow, into the FLOWER
                waitSeconds(FLOWER_INTAKE_SECONDS),             // balls roll down the ramp
                follow(bot, backOutOfFlower, 1.5),              // intake still running
                flowerArmUp(bot),                               // ramp up
                intakeOff(bot),
                follow(bot, backToShoot, 2.0),
                aim(bot, 0.75),
                shoot(bot, FLOWER_SHOOT_INTAKE_SECONDS, GATE_DELAY_SECONDS)
        );

        AutoCommand auto = sequence(
                // Run the routine, but stop it at PARK_BY_SECONDS no matter what
                race(routine, waitSeconds(PARK_BY_SECONDS)),

                // 5. PARK in the LOADING ZONE, from wherever the robot is now
                intakeOff(bot),
                cannonOff(bot),
                flowerArmUp(bot),
                followLater(bot, () -> parkPath(bot.getPose()), 6.0)
        );

        // ---------- RUN ----------
        ElapsedTime matchTimer = new ElapsedTime();
        auto.start();
        boolean finished = false;

        while (opModeIsActive()) {
            if (!finished) finished = auto.update();   // run the current step
            bot.autoAdjust();                          // cannon RPM + angle from distance to the nearest CELL
            bot.update();                              // Pedro + cannon, ONCE per loop
            PoseStorage.save(bot.getPose());           // hand the pose to TeleOp

            telemetry.addData("Auto", "%s  (%.1f s)", finished ? "DONE (parked, holding)" : "running",
                    matchTimer.seconds());
            bot.addTelemetry(telemetry);
            telemetry.update();
        }

        bot.stop();
    }

    /**
     * Route to the LOADING ZONE from wherever the robot is. Above the HIVE (the usual case,
     * from the shooting spot or the FLOWER): straight there. Lower down: up the left lane first.
     * The robot keeps its heading until the last piece, then turns to the park heading.
     */
    private Path parkPath(Pose here) {
        Pose zone = side(LOADING_ZONE);
        if (distance(here, zone) < MIN_LEG_IN) return null;   // already parked: just hold

        boolean aboveHive = side(here).y() > 96;   // side() turned back to RED coordinates
        Pose lane = side(PARK_LANE);

        // Above the HIVE, or already at the lane point: straight to the zone.
        if (aboveHive || distance(here, lane) < MIN_LEG_IN) {
            return Paths.line(here, zone).linear(here, zone);
        }
        return Paths.path(
                Paths.line(here, lane).constant(here),
                Paths.line(lane, zone).linear(here, zone));
    }

    /** Legs shorter than this are skipped (Pedro refuses a zero-length line). */
    private static final double MIN_LEG_IN = 2.0;

    private static double distance(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }

    /** RED positions as written; BLUE turned half-way round the field. */
    private Pose side(Pose red) {
        return FieldPositions.forAllianceRotated(red, alliance);
    }
}