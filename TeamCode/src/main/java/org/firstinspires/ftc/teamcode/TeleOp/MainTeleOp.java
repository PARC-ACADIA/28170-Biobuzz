package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.PoseStorage;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.ShooterAngle;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Field-centric competition TeleOp (Pedro Pathing 3.x) with the cannon, intake and
 * auto-aim at your alliance's HIVE.
 *
 * GAMEPAD 1 (driver)
 *   Left stick       - drive (field-centric: push away from you = robot goes away from you)
 *   Right stick X    - turn
 *   Left bumper      - HOLD to auto-aim the cannon (back of the robot) at your HIVE; you can still drive
 *   Left trigger     - HOLD for slow mode (precise driving)
 *   Right trigger    - HOLD to run the intake IN (full power)
 *   Right bumper     - blockers: released = position 1, HOLD = position 2
 *   A                - flywheel ON / OFF
 *   D-pad up/down    - flywheel +/-100 RPM
 *   D-pad right/left - flywheel +/-25 RPM
 *   X / Y / B        - presets: close / mid / far (sets RPM and angle servo)
 *   BACK  (Share)    - RESET HEADING: point the robot straight away from you, then press
 *   START (Options)  - RESET POSE: put the robot at your alliance's RESET POSE, then press
 *
 * GAMEPAD 2 (operator)
 *   Right stick Y    - move the angle servo smoothly
 *   Right/left bumper- angle servo +/-0.02
 *   A                - HOLD to run the intake in REVERSE (clears jams; overrides the right trigger)
 *
 * DURING INIT (gamepad 1)
 *   D-pad left/right - choose RED / BLUE alliance
 *   D-pad up/down    - choose CLOSE / FAR start position
 *   B                - switch between "pose from Autonomous" and the chosen start position
 *
 * Robot configuration: "Cannon" (motor), "Intake" (motor), "AngleServo", "RightBlocker" and
 * "LeftBlocker" (servos), plus the drive motors and localizer named in your Pedro Constants.
 */
@TeleOp(name = "Field-Centric Cannon TeleOp", group = "Competition")
public class MainTeleOp extends LinearOpMode {

    // =====================================================================
    //  START POSITIONS  (edit these)
    //  Pedro coordinates: inches, the field is 144 x 144, (0,0) is a corner.
    //  Headings below are in DEGREES; 0 = facing +X, 90 = facing +Y.
    //  These are PLACEHOLDERS: measure your real positions (see the guide).
    // =====================================================================

    public enum Alliance { RED, BLUE }
    public enum StartSpot { CLOSE, FAR }

    /** Selected when the OpMode opens. You can change it with the D-pad during INIT. */
    private static final Alliance DEFAULT_ALLIANCE = Alliance.RED;
    private static final StartSpot DEFAULT_START = StartSpot.CLOSE;

    private static final Pose RED_CLOSE_START  = pose(9, 60, 0);
    private static final Pose RED_FAR_START    = pose(9, 108, 0);
    private static final Pose BLUE_CLOSE_START = pose(135, 60, 180);
    private static final Pose BLUE_FAR_START   = pose(135, 108, 180);

    /** Use the pose saved by Autonomous when there is one (recommended for matches). */
    private static final boolean USE_AUTO_END_POSE_BY_DEFAULT = true;

    // =====================================================================
    //  RESET POSES  (where the robot must be when the driver presses START)
    //  Pick a spot you can square up against quickly, e.g. backed into a corner.
    // =====================================================================

    private static final Pose RED_RESET_POSE  = pose(9, 9, 0);
    private static final Pose BLUE_RESET_POSE = pose(135, 9, 180);

    // =====================================================================
    //  HIVE AIM POINTS  (the spot the cannon should point at, in inches)
    //  The HIVE structure is in the middle of the field (72, 72). Start with the
    //  centre, then measure the exact point for each alliance (see the guide).
    // =====================================================================

    private static final double RED_HIVE_X  = 72.0;
    private static final double RED_HIVE_Y  = 72.0;
    private static final double BLUE_HIVE_X = 72.0;
    private static final double BLUE_HIVE_Y = 72.0;

    // =====================================================================
    //  DRIVER PERSPECTIVE
    //  The field direction (degrees) that is "straight away" from each driver
    //  station. If pushing the stick forward drives the robot sideways or
    //  toward you, change these (see the guide).
    // =====================================================================

    private static final double RED_DRIVER_FORWARD_DEG  = 0.0;
    private static final double BLUE_DRIVER_FORWARD_DEG = 180.0;

    // =====================================================================
    //  AUTO-AIM TUNING
    // =====================================================================

    /** 0 if the cannon shoots out the FRONT of the robot, 180 if out the BACK. */
    private static final double CANNON_FACING_OFFSET_DEG = 180.0;   // our cannon faces the back
    /** Turn power per radian of heading error. Raise if aiming is slow, lower if it wobbles. */
    private static final double AIM_KP = 1.2;
    private static final double AIM_KI = 0.0;
    /** Damping (uses the robot's turn speed). Raise if it overshoots the target heading. */
    private static final double AIM_KD = 0.06;
    /** Max turn power while aiming. */
    private static final double AIM_MAX_TURN = 0.7;
    /** Counted as "aimed" inside this many degrees. */
    private static final double AIM_TOLERANCE_DEG = 2.0;

    // =====================================================================
    //  DRIVING / SHOOTER / INTAKE SETTINGS
    // =====================================================================

    private static final double STICK_DEADZONE   = 0.05;
    private static final double SLOW_MODE_SCALE  = 0.4;

    private static final double[] PRESET_CLOSE = {3200, 0.35};   // {flywheel RPM, servo position}
    private static final double[] PRESET_MID   = {4000, 0.50};
    private static final double[] PRESET_FAR   = {4800, 0.65};
    private static final double COARSE_RPM_STEP = 100;
    private static final double FINE_RPM_STEP   = 25;
    private static final double SERVO_STEP      = 0.02;

    private static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.FORWARD;
    private static final double INTAKE_POWER      = 1.0;
    private static final double TRIGGER_THRESHOLD = 0.3;

    // Blocker servo positions (sides as seen from the front of the robot)
    // Position 1 = right bumper released, position 2 = right bumper held.
    private static final double RightServo1 = 0.05;
    private static final double RightServo2 = 0.2;
    private static final double LeftServo1 = 0.25;
    private static final double LeftServo2 = 0.15;

    // =====================================================================

    private Follower follower;
    private Alliance alliance = DEFAULT_ALLIANCE;
    private StartSpot startSpot = DEFAULT_START;
    private Servo RightServo;
    private Servo LeftServo;

    @Override
    public void runOpMode() {

        // ---------- Hardware ----------
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.create(hardwareMap);

        Shooter shooter = new Shooter(hardwareMap, "Cannon");
        ShooterAngle angle = new ShooterAngle(hardwareMap, "AngleServo");
        RightServo = hardwareMap.get(Servo.class, "RightBlocker");
        LeftServo = hardwareMap.get(Servo.class, "LeftBlocker");

        DcMotor intake = hardwareMap.get(DcMotor.class, "Intake");
        intake.setDirection(INTAKE_DIRECTION);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        PIDController aimPid = new PIDController(AIM_KP, AIM_KI, AIM_KD);

        // ---------- INIT: choose alliance and start position ----------
        boolean autoPoseAvailable = PoseStorage.hasPose();
        boolean useAutoPose = USE_AUTO_END_POSE_BY_DEFAULT && autoPoseAvailable;
        boolean pUp = false, pDown = false, pLeft = false, pRight = false, pB = false;

        while (opModeInInit()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean b = gamepad1.b;

            if (left && !pLeft)   alliance = Alliance.RED;
            if (right && !pRight) alliance = Alliance.BLUE;
            if (up && !pUp)       startSpot = StartSpot.FAR;
            if (down && !pDown)   startSpot = StartSpot.CLOSE;
            if (b && !pB && autoPoseAvailable) useAutoPose = !useAutoPose;
            pUp = up; pDown = down; pLeft = left; pRight = right; pB = b;

            Pose chosen = useAutoPose ? PoseStorage.get() : selectedStartPose();
            telemetry.addLine("=== SET UP (gamepad 1) ===");
            telemetry.addData("Alliance (D-pad L/R)", alliance);
            telemetry.addData("Start spot (D-pad U/D)", startSpot);
            if (autoPoseAvailable) {
                telemetry.addData("Start from (B)", useAutoPose ? "POSE FROM AUTONOMOUS" : "CHOSEN START SPOT");
            } else {
                telemetry.addLine("No Autonomous pose saved: using the chosen start spot.");
            }
            telemetry.addData("Start pose", formatPose(chosen));
            telemetry.update();
        }

        if (isStopRequested()) return;

        // ---------- START ----------
        Pose startPose = useAutoPose ? PoseStorage.get() : selectedStartPose();
        follower.setPose(startPose);
        follower.update();
        PoseStorage.clear(); // never reuse this pose in a later run

        // Button memory (each press counts once)
        boolean lastA = false, lastX = false, lastY = false, lastB = false;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastBack = false, lastStart = false;
        boolean last2LB = false, last2RB = false;

        boolean wasAiming = false;
        boolean wasAtSpeed = false;
        double lastIntakePower = 0.0;
        Boolean lastBlockerHeld = null;   // null = blockers not positioned yet (they don't move during INIT)
        long loops = 0;
        long startNs = System.nanoTime();

        while (opModeIsActive()) {
            // ---------- Read every input ONCE per loop ----------
            double ly = gamepad1.left_stick_y;
            double lx = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;
            boolean aimHeld     = gamepad1.left_bumper;
            boolean slow        = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            boolean intakeIn    = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            boolean blockerHeld = gamepad1.right_bumper;
            boolean intakeOut   = gamepad2.a;
            boolean a     = gamepad1.a;
            boolean x     = gamepad1.x;
            boolean y     = gamepad1.y;
            boolean b     = gamepad1.b;
            boolean up    = gamepad1.dpad_up;
            boolean down  = gamepad1.dpad_down;
            boolean left  = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            boolean back  = gamepad1.back;
            boolean start = gamepad1.start;
            double servoStick = gamepad2.right_stick_y;
            boolean g2lb = gamepad2.left_bumper;
            boolean g2rb = gamepad2.right_bumper;

            // ---------- Resets ----------
            if (back && !lastBack) {
                // Robot must be pointing straight away from the driver.
                follower.setHeading(Math.toRadians(driverForwardDeg()));
            }
            // START+A / START+B are Driver Station gamepad shortcuts, so ignore START when A or B is held.
            if (start && !lastStart && !a && !b) {
                follower.setPose(alliance == Alliance.RED ? RED_RESET_POSE : BLUE_RESET_POSE);
            }

            // ---------- Drive ----------
            Pose pose = follower.pose();
            double scale = slow ? SLOW_MODE_SCALE : 1.0;
            // Pedro: +forward = ahead, +strafe = LEFT, +turn = counter-clockwise, so all three sticks are negated.
            double forward = -deadzone(ly) * scale;
            double strafe  = -deadzone(lx) * scale;
            double turn    = -deadzone(rx) * scale;

            DrivePowers powers = ManualDrive.fieldCentric(
                    forward, strafe, turn,
                    pose.heading(),
                    -Math.toRadians(driverForwardDeg()));

            double hiveX = alliance == Alliance.RED ? RED_HIVE_X : BLUE_HIVE_X;
            double hiveY = alliance == Alliance.RED ? RED_HIVE_Y : BLUE_HIVE_Y;
            double targetHeading = Math.atan2(hiveY - pose.y(), hiveX - pose.x())
                    + Math.toRadians(CANNON_FACING_OFFSET_DEG);
            double aimErrorDeg = Math.toDegrees(wrap(targetHeading - pose.heading()));
            double distanceToHive = Math.hypot(hiveX - pose.x(), hiveY - pose.y());

            if (aimHeld) {
                if (!wasAiming) aimPid.reset();
                // Pedro's heading lock replaces the turn power; driving (forward/strafe) is kept.
                powers = ManualDrive.headingLock(follower, aimPid, powers, targetHeading);
                powers = new DrivePowers(powers.forward(), powers.strafe(),
                        Range.clip(powers.turn(), -AIM_MAX_TURN, AIM_MAX_TURN));
            }
            wasAiming = aimHeld;
            boolean aimed = Math.abs(aimErrorDeg) <= AIM_TOLERANCE_DEG;

            follower.manual(powers);
            follower.update();

            // ---------- Intake (full power or off) ----------
            // Reverse (gamepad 2 A) wins over intake-in, so a jam can always be cleared.
            double intakePower = 0.0;
            if (intakeIn)  intakePower = INTAKE_POWER;
            if (intakeOut) intakePower = -INTAKE_POWER;
            if (intakePower != lastIntakePower) {
                intake.setPower(intakePower);
                lastIntakePower = intakePower;
            }

            // ---------- Blockers (right bumper) ----------
            // Only send positions when the bumper changes (servo writes slow the loop).
            if (lastBlockerHeld == null || blockerHeld != lastBlockerHeld) {
                if (blockerHeld) {
                    RightServo.setPosition(RightServo1);
                    LeftServo.setPosition(LeftServo1);
                } else {
                    RightServo.setPosition(RightServo2);
                    LeftServo.setPosition(LeftServo2);
                }
                lastBlockerHeld = blockerHeld;
            }

            // ---------- Flywheel (gamepad 1) ----------
            if (a && !lastA) shooter.toggle();
            if (up && !lastUp)       shooter.adjustTargetRpm(COARSE_RPM_STEP);
            if (down && !lastDown)   shooter.adjustTargetRpm(-COARSE_RPM_STEP);
            if (right && !lastRight) shooter.adjustTargetRpm(FINE_RPM_STEP);
            if (left && !lastLeft)   shooter.adjustTargetRpm(-FINE_RPM_STEP);
            if (x && !lastX) applyPreset(PRESET_CLOSE, shooter, angle);
            if (y && !lastY) applyPreset(PRESET_MID, shooter, angle);
            if (b && !lastB) applyPreset(PRESET_FAR, shooter, angle);

            // ---------- Angle servo (gamepad 2) ----------
            angle.adjustWithStick(-servoStick);
            if (g2rb && !last2RB) angle.adjustPosition(SERVO_STEP);
            if (g2lb && !last2LB) angle.adjustPosition(-SERVO_STEP);

            // ---------- Remember buttons ----------
            lastA = a; lastX = x; lastY = y; lastB = b;
            lastUp = up; lastDown = down; lastLeft = left; lastRight = right;
            lastBack = back; lastStart = start;
            last2LB = g2lb; last2RB = g2rb;

            // ---------- Mechanisms ----------
            shooter.update();
            angle.update();

            boolean atSpeed = shooter.isAtSpeed();
            if (atSpeed && !wasAtSpeed) gamepad1.rumble(250);
            wasAtSpeed = atSpeed;

            // ---------- Telemetry ----------
            loops++;
            double elapsedS = (System.nanoTime() - startNs) / 1e9;

            telemetry.addData("Alliance", alliance);
            telemetry.addData("Pose", formatPose(pose));
            telemetry.addData("Hive distance", "%.1f in", distanceToHive);
            telemetry.addData("Aim", "%s  error %.1f deg%s",
                    aimed ? "AIMED" : "not aimed", aimErrorDeg, aimHeld ? "  (aiming)" : "");
            telemetry.addData("Flywheel", "%s  target %.0f  actual %.0f RPM",
                    shooter.isEnabled() ? "ON" : "OFF", shooter.getTargetRpm(), shooter.getRpm());
            telemetry.addData("AT SPEED", atSpeed ? "YES" : "no");
            telemetry.addData("READY TO FIRE", (atSpeed && aimed) ? "YES - FIRE" : "no");
            telemetry.addData("Servo pos", "%.3f", angle.getPosition());
            telemetry.addData("Intake", "%.0f%%", lastIntakePower * 100);
            telemetry.addData("Blockers", blockerHeld ? "POSITION 2 (held)" : "POSITION 1");
            telemetry.addData("Loop", "%.1f Hz", loops / Math.max(elapsedS, 1e-3));
            telemetry.update();
        }

        shooter.stop();
        intake.setPower(0);
        follower.stop();
    }

    // ===================== HELPERS =====================

    private Pose selectedStartPose() {
        if (alliance == Alliance.RED) {
            return startSpot == StartSpot.CLOSE ? RED_CLOSE_START : RED_FAR_START;
        }
        return startSpot == StartSpot.CLOSE ? BLUE_CLOSE_START : BLUE_FAR_START;
    }

    private double driverForwardDeg() {
        return alliance == Alliance.RED ? RED_DRIVER_FORWARD_DEG : BLUE_DRIVER_FORWARD_DEG;
    }

    private static void applyPreset(double[] preset, Shooter shooter, ShooterAngle angle) {
        shooter.setTargetRpm(preset[0]);
        angle.setPosition(preset[1]);
    }

    /** Builds a Pose from inches and a heading in DEGREES (Pedro stores radians). */
    private static Pose pose(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    private static double deadzone(double v) {
        return Math.abs(v) < STICK_DEADZONE ? 0.0 : v;
    }

    /** Wraps an angle to -PI..PI. */
    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private static String formatPose(Pose p) {
        if (p == null) return "none";
        return String.format("x %.1f  y %.1f  heading %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}