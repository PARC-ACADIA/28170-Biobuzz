package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;

/**
 * Carries the robot's pose from Autonomous into TeleOp.
 *
 * Static fields stay in memory between OpModes as long as the Robot Controller
 * app keeps running, so Autonomous can save() its last pose and TeleOp can
 * pick it up when it starts.
 *
 * TeleOp calls clear() after using the pose, so an old pose from an earlier
 * match is never used by mistake.
 */
public final class PoseStorage {

    private static Pose pose = null;

    private PoseStorage() {}

    /** Call every loop in Autonomous (cheap), so the latest pose is always saved. */
    public static void save(Pose p) {
        pose = p;
    }

    public static boolean hasPose() {
        return pose != null;
    }

    public static Pose get() {
        return pose;
    }

    public static void clear() {
        pose = null;
    }
}