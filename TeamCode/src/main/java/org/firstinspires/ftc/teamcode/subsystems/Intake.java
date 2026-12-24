package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Intake motor plus the two blocker servos.
 *
 *   bot.intake.Intake();       // run in, full power
 *   bot.intake.Outtake();      // run out, full power
 *   bot.intake.Stop();
 *   bot.intake.BlockerOpen();  // let balls through
 *   bot.intake.BlockerClose(); // block balls (default)
 *
 * Nothing moves until you call one of these, so call them only after START.
 * Each method only sends a command to the hub when something changes.
 */
public class Intake {

    // ===================== SETTINGS =====================

    public static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static double INTAKE_POWER = 1.0;

    // Blocker positions (sides as seen from the FRONT of the robot).
    // OPEN   = your old "position 1" (right bumper held)
    // CLOSED = your old "position 2" (default, right bumper released)
    public static double RIGHT_BLOCKER_OPEN   = 0.05;//0.03
    public static double LEFT_BLOCKER_OPEN    = 0.33;//0.33
    public static double RIGHT_BLOCKER_CLOSED = 0.2;
    public static double LEFT_BLOCKER_CLOSED  = 0.17;//0.17

    // ===================== STATE =====================

    private final DcMotor motor;
    private final Servo rightBlocker;
    private final Servo leftBlocker;

    private double power = 0.0;
    private Boolean blockerOpen = null;   // null = blockers not positioned yet

    public Intake(HardwareMap hardwareMap, String motorName,
                  String rightBlockerName, String leftBlockerName) {
        motor = hardwareMap.get(DcMotor.class, motorName);
        motor.setDirection(INTAKE_DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        rightBlocker = hardwareMap.get(Servo.class, rightBlockerName);
        leftBlocker = hardwareMap.get(Servo.class, leftBlockerName);
    }

    // ===================== MOTOR =====================

    public void Intake() {
        setPower(INTAKE_POWER);
    }

    public void intakePower(double power){setPower(power);}

    public void Outtake() {
        setPower(-INTAKE_POWER);
    }

    public void Stop() {
        setPower(0.0);
    }

    public double getPower() {
        return power;
    }

    // ===================== BLOCKERS =====================

    public void BlockerOpen() {
        setBlocker(true);
    }

    public void BlockerClose() {
        setBlocker(false);
    }

    /** True if open, false if closed (also false before the blockers have been moved). */
    public boolean isBlockerOpen() {
        return blockerOpen != null && blockerOpen;
    }

    // ===================== HELPERS =====================

    private void setPower(double p) {
        if (p != power) {
            motor.setPower(p);
            power = p;
        }
    }

    private void setBlocker(boolean open) {
        if (blockerOpen == null || blockerOpen != open) {
            rightBlocker.setPosition(open ? RIGHT_BLOCKER_OPEN : RIGHT_BLOCKER_CLOSED);
            leftBlocker.setPosition(open ? LEFT_BLOCKER_OPEN : LEFT_BLOCKER_CLOSED);
            blockerOpen = open;
        }
    }
}