package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Moves a servo back and forth between two positions as fast as possible.
 *
 * A servo always moves at its maximum speed toward the last commanded position,
 * so the "as fast as possible" part is choosing how long to wait before sending
 * the next command. Too long wastes time at each end; too short and the servo
 * turns around before it reaches the target.
 *
 * Controls (gamepad1):
 *   dpad up / down    : +/- 10 ms switch interval
 *   dpad right / left : +/- 1 ms switch interval (fine tuning)
 *   A                 : pause / resume
 *
 * Tuning: start the OpMode, then press dpad down until the servo stops reaching
 * both end positions. Go back up a little and copy that value into
 * START_INTERVAL_MS.
 */
@TeleOp(name = "Servo Fast Oscillate", group = "Test")
public class ServoOcilation extends LinearOpMode {

    // ---------------- Settings ----------------
    private static final String SERVO_NAME = "servo";   // must match your Robot Configuration name
    private static final double POSITION_A = 0.2;        // 0.0 - 1.0
    private static final double POSITION_B = 0.8;        // 0.0 - 1.0
    private static final double START_INTERVAL_MS = 300; // time allowed for one A->B move
    private static final double MIN_INTERVAL_MS = 20;    // servo signal updates about every 20 ms
    private static final double MAX_INTERVAL_MS = 2000;
    // -------------------------------------------

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, SERVO_NAME);

        double intervalMs = START_INTERVAL_MS;
        boolean atA = true;
        boolean running = true;
        int cycles = 0;

        // Button states from the previous loop, for press detection
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false, prevA = false;

        servo.setPosition(POSITION_A);

        telemetry.addLine("Ready. Servo is at position A.");
        telemetry.update();

        waitForStart();

        ElapsedTime moveTimer = new ElapsedTime();
        ElapsedTime runTimer = new ElapsedTime();

        while (opModeIsActive()) {
            // ----- Gamepad tuning -----
            if (gamepad1.dpad_up && !prevUp)       intervalMs += 10;
            if (gamepad1.dpad_down && !prevDown)   intervalMs -= 10;
            if (gamepad1.dpad_right && !prevRight) intervalMs += 1;
            if (gamepad1.dpad_left && !prevLeft)   intervalMs -= 1;
            if (gamepad1.a && !prevA)              running = !running;

            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;
            prevRight = gamepad1.dpad_right;
            prevLeft = gamepad1.dpad_left;
            prevA = gamepad1.a;

            intervalMs = Range.clip(intervalMs, MIN_INTERVAL_MS, MAX_INTERVAL_MS);

            // ----- Oscillation -----
            // Non-blocking timer so the loop keeps reading the gamepad.
            if (running && moveTimer.milliseconds() >= intervalMs) {
                atA = !atA;
                servo.setPosition(atA ? POSITION_A : POSITION_B);
                moveTimer.reset();
                cycles++;
            }

            // ----- Telemetry -----
            double fullCyclesPerSec = 1000.0 / (2 * intervalMs);
            telemetry.addData("Status", running ? "RUNNING" : "PAUSED (press A)");
            telemetry.addData("Switch interval", "%.0f ms", intervalMs);
            telemetry.addData("Target rate", "%.2f round trips/sec", fullCyclesPerSec);
            telemetry.addData("Commanded", atA ? "A (%.2f)" : "B (%.2f)", atA ? POSITION_A : POSITION_B);
            telemetry.addData("Moves", cycles);
            telemetry.addData("Run time", "%.1f s", runTimer.seconds());
            telemetry.addLine("dpad up/down: ±10 ms | right/left: ±1 ms | A: pause");
            telemetry.update();
        }
    }
}