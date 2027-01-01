package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Flower arm on TWO servos (left and right), with two positions: up and down.
 *
 *   bot.flowerArm.Up();
 *   bot.flowerArm.Down();
 *
 * Each servo has its own up/down positions, because two servos driving one arm
 * usually face opposite ways (one has to turn the other direction).
 *
 * A servo that is missing from the robot configuration is skipped (nothing
 * crashes). The servos do not move until Up() or Down() is called.
 *
 * TRIM: adjustTrim(+TRIM_STEP) nudges the arm up, adjustTrim(-TRIM_STEP) nudges it down.
 * The trim is a fraction of the arm's full up/down travel, NOT a servo position. The left
 * servo is a 5-turn servo, so the same arm movement is a much smaller position change on it
 * (0.09 for full travel) than on the right one (0.52). Using a fraction keeps both servos
 * moving the arm by the same amount, so they don't fight.
 *
 * PLACEHOLDER positions: find yours with the Servo Tester, one servo at a time,
 * with the arm DISCONNECTED or able to move freely, so the two servos never fight.
 */
public class FlowerArm {

    // Sides as seen from the FRONT of the robot.
    public static double LEFT_UP     = 0.15;
    public static double LEFT_DOWN   = 0.062;
    public static double RIGHT_UP    = 0.04;   // mirrored: usually 1 - LEFT_UP
    public static double RIGHT_DOWN  = 0.55;   // mirrored: usually 1 - LEFT_DOWN

    /**
     * One trim nudge, as a fraction of full travel (0.025 = 2.5%, about 3.5 degrees of arm).
     * Don't go much smaller: a 5-turn servo ignores changes under about 3.6 degrees.
     */
    public static double TRIM_STEP = 0.025;
    /** The most either position can be trimmed, as a fraction of full travel. */
    public static double MAX_TRIM  = 0.25;

    private final Servo left;    // null if not in the configuration
    private final Servo right;   // null if not in the configuration
    private Boolean up = null;   // null = not moved yet
    private double upTrim = 0.0;     // + = higher. Up and down are trimmed separately.
    private double downTrim = 0.0;

    public FlowerArm(HardwareMap hardwareMap, String leftServoName, String rightServoName) {
        left = hardwareMap.tryGet(Servo.class, leftServoName);
        right = hardwareMap.tryGet(Servo.class, rightServoName);
    }

    public void Up() {
        set(true);
    }

    public void Down() {
        set(false);
    }

    public boolean isUp() {
        return up != null && up;
    }

    // ----- Trim -----

    /**
     * Nudges the position the arm is in now (up or down); the other position is not changed.
     * + = up, - = down. Ignored if the arm hasn't moved yet, or if the nudge would pass
     * MAX_TRIM or the end of EITHER servo's range (so one servo can't stop while the other goes on).
     */
    public void adjustTrim(double delta) {
        if (up == null) return;
        double trim = getTrim() + delta;
        if (Math.abs(trim) > MAX_TRIM + 1e-9) return;
        double height = (up ? 1.0 : 0.0) + trim;
        if (!inRange(leftAt(height)) || !inRange(rightAt(height))) return;
        if (up) upTrim = trim;
        else downTrim = trim;
        move();
    }

    /** Removes both trims (and moves the arm back to its normal position). */
    public void clearTrim() {
        upTrim = 0.0;
        downTrim = 0.0;
        if (up != null) move();
    }

    /** Trim of the position the arm is in now, as a fraction of full travel. */
    public double getTrim() {
        return up == null ? 0.0 : (up ? upTrim : downTrim);
    }

    /** True only if BOTH servos are in the configuration. */
    public boolean isConfigured() {
        return left != null && right != null;
    }

    private void set(boolean wantUp) {
        if (up != null && up == wantUp) return;   // already there: don't resend
        up = wantUp;
        move();
    }

    /** Sends both servos to the current position plus its trim. */
    private void move() {
        double height = (up ? 1.0 : 0.0) + getTrim();
        if (left != null)  left.setPosition(leftAt(height));
        if (right != null) right.setPosition(rightAt(height));
    }

    // Servo position for an arm height: 0 = down, 1 = up.
    private static double leftAt(double height)  { return LEFT_DOWN + (LEFT_UP - LEFT_DOWN) * height; }
    private static double rightAt(double height) { return RIGHT_DOWN + (RIGHT_UP - RIGHT_DOWN) * height; }

    private static boolean inRange(double position) { return position >= 0.0 && position <= 1.0; }
}