package org.firstinspires.ftc.teamcode.TeleOp.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Controls the servo that sets the cannon's launch angle (hood / pivot),
 * using raw servo positions (0.0 to 1.0) only.
 *
 * The position is always kept between MIN_POS and MAX_POS, so the servo
 * can't jam against the frame and burn out.
 *
 * Important: the servo does not move until update() is first called.
 * Call update() only after start, so the servo doesn't move during init.
 */
public class ShooterAngle {

    // ===================== LIMITS =====================
    // Find these by moving the servo slowly (right stick) and watching
    // "Servo pos" on telemetry. Start with a narrow range and widen it carefully.

    /** Lowest safe servo position. */
    public static double MIN_POS = 0.40;
    /** Highest safe servo position. */
    public static double MAX_POS = 0.80;
    /** Position when the OpMode starts. */
    public static double DEFAULT_POS = 0.50;

    /** Set true if pushing the stick up moves the servo the wrong way. */
    public static boolean REVERSED = false;

    // ===================== DRIVER FEEL =====================

    /** Position change per second when the stick is pushed all the way. */
    public static double STICK_RATE_PER_SEC = 0.25;
    /** Stick values smaller than this are ignored (stops drift). */
    public static double STICK_DEADZONE = 0.1;

    // ===================== STATE =====================

    private final Servo servo;
    private final ElapsedTime timer = new ElapsedTime();

    private double targetPos = DEFAULT_POS;
    private double lastWrittenPos = Double.NaN;

    public ShooterAngle(HardwareMap hardwareMap, String servoName) {
        servo = hardwareMap.get(Servo.class, servoName);
        servo.setDirection(REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        targetPos = Range.clip(DEFAULT_POS, MIN_POS, MAX_POS);
        timer.reset();
    }

    /** Call once per loop. Sends the position to the servo only when it changes. */
    public void update() {
        if (Double.isNaN(lastWrittenPos) || Math.abs(targetPos - lastWrittenPos) > 0.0005) {
            servo.setPosition(targetPos);
            lastWrittenPos = targetPos;
        }
    }

    /**
     * Smooth adjustment from a joystick axis (-1..1). Positive = increase position.
     * Call every loop; it uses loop time, so speed doesn't depend on loop rate.
     */
    public void adjustWithStick(double stick) {
        double dt = Math.min(timer.seconds(), 0.1);
        timer.reset();
        if (Math.abs(stick) < STICK_DEADZONE) return;

        // Rescale so the stick starts from 0 just past the deadzone
        double scaled = (Math.abs(stick) - STICK_DEADZONE) / (1.0 - STICK_DEADZONE);
        scaled = Math.copySign(scaled * scaled, stick); // squared = finer control near center
        adjustPosition(scaled * STICK_RATE_PER_SEC * dt);
    }

    public void setPosition(double pos) {
        targetPos = Range.clip(pos, MIN_POS, MAX_POS);
    }

    public void adjustPosition(double delta) {
        setPosition(targetPos + delta);
    }

    public double getPosition() {
        return targetPos;
    }
}