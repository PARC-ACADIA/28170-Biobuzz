package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.ShooterAngle;
import java.util.List;

/**
 * Gamepad 1 controls:
 *
 *   FLYWHEEL
 *   A              - toggle flywheel ON / OFF
 *   D-pad UP/DOWN  - +/-100 RPM
 *   D-pad RIGHT/LEFT - +/-25 RPM (fine)
 *
 *   ANGLE SERVO
 *   Right stick Y  - smoothly increase (push up) / decrease (pull down) servo position
 *   Right bumper   - +0.02 servo position
 *   Left bumper    - -0.02 servo position
 *
 *   PRESETS (set RPM AND servo position together)
 *   X / Y / B      - close / mid / far shot
 *
 *   INTAKE
 *   Right trigger  - intake IN  at full power (release = stop)
 *   Left trigger   - intake OUT at full power (reverse, to clear a jam)
 *
 *   Hold BACK      - flywheel kV calibration test
 *
 * Robot configuration: motors named "Cannon" and "Intake", and a servo named "AngleServo".
 */
@TeleOp(name = "Shooter TeleOp", group = "Shooter")
public class ShooterTeleOp extends LinearOpMode {

    // Presets: {flywheel RPM, servo position}. Tune these on the field.
    private static final double[] PRESET_CLOSE = {3200, 0.35};
    private static final double[] PRESET_MID   = {4000, 0.50};
    private static final double[] PRESET_FAR   = {4800, 0.65};

    private static final double COARSE_RPM_STEP = 100;
    private static final double FINE_RPM_STEP   = 25;
    private static final double SERVO_STEP      = 0.02;

    // Intake settings
    /** Flip to REVERSE if the right trigger spins the intake the wrong way. */
    private static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.FORWARD;
    /** Intake power while a trigger is pressed. */
    private static final double INTAKE_POWER = 1.0;
    /** How far a trigger must be pressed (0..1) to count as "pressed". */
    private static final double TRIGGER_THRESHOLD = 0.3;

    // Previous button states, so each press counts once
    private boolean lastA, lastX, lastY, lastB;
    private boolean lastUp, lastDown, lastLeft, lastRight;
    private boolean lastLB, lastRB;

    @Override
    public void runOpMode() {
        // Bulk reads make the loop much faster, so the speed controller reacts sooner.
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        Shooter shooter = new Shooter(hardwareMap, "Cannon");
        ShooterAngle angle = new ShooterAngle(hardwareMap, "AngleServo");

        DcMotor intake = hardwareMap.get(DcMotor.class, "Intake");
        intake.setDirection(INTAKE_DIRECTION);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // stops quickly when released
        double lastIntakePower = 0.0;

        telemetry.addLine("Shooter ready. Press A to spin up.");
        telemetry.addLine("Angle servo will move to its start position when you press START.");
        telemetry.update();

        waitForStart();

        boolean wasAtSpeed = false;
        long loops = 0;
        long startNs = System.nanoTime();

        while (opModeIsActive()) {
            // ---------- Read every button ONCE per loop ----------
            // The gamepad can change at any moment. If we read it at the top AND
            // again at the bottom, a press that lands in between gets lost.
            // So we take one snapshot and use it everywhere in this loop.
            boolean a     = gamepad1.a;
            boolean x     = gamepad1.x;
            boolean y     = gamepad1.y;
            boolean b     = gamepad1.b;
            boolean up    = gamepad1.dpad_up;
            boolean down  = gamepad1.dpad_down;
            boolean left  = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            boolean lb    = gamepad1.left_bumper;
            boolean rb    = gamepad1.right_bumper;
            boolean back  = gamepad1.back;
            double stickY = gamepad1.right_stick_y;
            double rt     = gamepad1.right_trigger;
            double lt     = gamepad1.left_trigger;

            // ---------- Intake (triggers) ----------
            // On/off only: right trigger = full in, left trigger = full out, neither (or both) = stop.
            boolean intakeIn  = rt > TRIGGER_THRESHOLD;
            boolean intakeOut = lt > TRIGGER_THRESHOLD;
            double intakePower = 0.0;
            if (intakeIn && !intakeOut)  intakePower = INTAKE_POWER;
            if (intakeOut && !intakeIn)  intakePower = -INTAKE_POWER;
            if (Math.abs(intakePower - lastIntakePower) > 0.01 || (intakePower == 0 && lastIntakePower != 0)) {
                intake.setPower(intakePower); // only send when it changes (keeps the loop fast)
                lastIntakePower = intakePower;
            }

            // ---------- Flywheel on/off ----------
            if (a && !lastA) {
                shooter.toggle();
            }

            // ---------- RPM adjustment ----------
            if (up && !lastUp)       shooter.adjustTargetRpm(COARSE_RPM_STEP);
            if (down && !lastDown)   shooter.adjustTargetRpm(-COARSE_RPM_STEP);
            if (right && !lastRight) shooter.adjustTargetRpm(FINE_RPM_STEP);
            if (left && !lastLeft)   shooter.adjustTargetRpm(-FINE_RPM_STEP);

            // ---------- Servo position adjustment ----------
            // Stick Y is negative when pushed UP, so flip the sign: up = increase position.
            angle.adjustWithStick(-stickY);
            if (rb && !lastRB) angle.adjustPosition(SERVO_STEP);
            if (lb && !lastLB) angle.adjustPosition(-SERVO_STEP);

            // ---------- Presets (RPM + servo position) ----------
            if (x && !lastX) applyPreset(PRESET_CLOSE, shooter, angle);
            if (y && !lastY) applyPreset(PRESET_MID, shooter, angle);
            if (b && !lastB) applyPreset(PRESET_FAR, shooter, angle);

            // Remember this loop's buttons for the next loop (same snapshot as above)
            lastA = a;
            lastX = x;
            lastY = y;
            lastB = b;
            lastUp = up;
            lastDown = down;
            lastLeft = left;
            lastRight = right;
            lastLB = lb;
            lastRB = rb;

            // ---------- Calibration (hold BACK) ----------
            shooter.setOpenLoopTest(back);

            // ---------- Run both mechanisms ----------
            shooter.update();
            angle.update();

            // ---------- Rumble when it reaches speed ----------
            boolean atSpeed = shooter.isAtSpeed();
            if (atSpeed && !wasAtSpeed) {
                gamepad1.rumble(250);
            }
            wasAtSpeed = atSpeed;

            // ---------- Telemetry ----------
            loops++;
            double elapsedS = (System.nanoTime() - startNs) / 1e9;

            if (shooter.isOpenLoopTest()) {
                telemetry.addLine("=== kV CALIBRATION (full power) ===");
                telemetry.addData("Measured RPM", "%.0f", shooter.getRpm());
                telemetry.addData("Battery", "%.2f V", shooter.getBatteryVoltage());
                telemetry.addData("Suggested kV", "%.7f", shooter.getSuggestedKV());
                telemetry.addLine("Hold until RPM stops rising, then copy kV into Shooter.java");
            } else {
                telemetry.addData("Flywheel", shooter.isEnabled() ? "ON" : "OFF");
                telemetry.addData("Target RPM", "%.0f", shooter.getTargetRpm());
                telemetry.addData("Actual RPM", "%.0f", shooter.getRpm());
                telemetry.addData("Error RPM", "%.0f", shooter.getTargetRpm() - shooter.getRpm());
                telemetry.addData("AT SPEED", atSpeed ? "YES - FIRE" : "no");
                telemetry.addData("Motor power", "%.2f", shooter.getPower());
                telemetry.addData("Boost", shooter.isBoosting() ? "BOOSTING" : "-");
                telemetry.addData("Boost count", shooter.getBoostCount());
                telemetry.addData("Battery", "%.2f V", shooter.getBatteryVoltage());
            }
            telemetry.addData("Servo pos", "%.3f", angle.getPosition());
            telemetry.addData("Intake power", "%.2f", lastIntakePower);
            telemetry.addData("Loop", "%.1f Hz", loops / Math.max(elapsedS, 1e-3));
            telemetry.update();
        }

        shooter.stop();
        intake.setPower(0);
    }

    private static void applyPreset(double[] preset, Shooter shooter, ShooterAngle angle) {
        shooter.setTargetRpm(preset[0]);
        angle.setPosition(preset[1]);
    }
}