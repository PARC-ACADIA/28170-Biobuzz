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
 * PLACEHOLDER positions: find yours with the Servo Tester, one servo at a time,
 * with the arm DISCONNECTED or able to move freely, so the two servos never fight.
 */
public class FlowerArm {

    // Sides as seen from the FRONT of the robot.
    public static double LEFT_UP     = 0.14;
    public static double LEFT_DOWN   = 0.04;
    public static double RIGHT_UP    = 0.06;   // mirrored: usually 1 - LEFT_UP
    public static double RIGHT_DOWN  = 0.62;   // mirrored: usually 1 - LEFT_DOWN

    private final Servo left;    // null if not in the configuration
    private final Servo right;   // null if not in the configuration
    private Boolean up = null;   // null = not moved yet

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

    /** True only if BOTH servos are in the configuration. */
    public boolean isConfigured() {
        return left != null && right != null;
    }

    private void set(boolean wantUp) {
        if (up != null && up == wantUp) return;   // already there: don't resend
        if (left != null)  left.setPosition(wantUp ? LEFT_UP : LEFT_DOWN);
        if (right != null) right.setPosition(wantUp ? RIGHT_UP : RIGHT_DOWN);
        up = wantUp;
    }
}