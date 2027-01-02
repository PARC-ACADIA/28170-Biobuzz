package org.firstinspires.ftc.teamcode.TeleOp;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys.Button;
import com.arcrobotics.ftclib.gamepad.GamepadKeys.Trigger;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Bot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Tests the cannon, intake and blockers without driving. Gamepad 1:
 *
 *   A                - flywheel ON / OFF
 *   X                - blockers OPEN / CLOSED (start closed)
 *   D-pad up/down    - +/-100 RPM
 *   D-pad right/left - +/-25 RPM
 *   Right stick Y    - angle servo, smooth (up = increase)
 *   Right/left bumper- angle servo +/-0.02
 *   Right trigger    - HOLD to intake
 *   Left trigger     - HOLD to outtake
 *   BACK             - HOLD for the flywheel kV calibration test (full power)
 *
 * Hardware names come from Bot; motor, servo and blocker settings are in Shooter,
 * ShooterAngle and Intake.
 */
@TeleOp(name = "Shooter TeleOp", group = "Shooter")
public class ShooterTeleOp extends LinearOpMode {

    private static final double COARSE_RPM_STEP   = 100;
    private static final double FINE_RPM_STEP     = 25;
    private static final double SERVO_STEP        = 0.005;
    private static final double TRIGGER_THRESHOLD = 0.3;

    @Override
    public void runOpMode() {
        // Bulk reads make the loop faster, so the speed controller reacts sooner
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        Shooter shooter = new Shooter(hardwareMap, Bot.CANNON_MOTOR, Bot.ANGLE_SERVO);
        Intake intake = new Intake(hardwareMap, Bot.INTAKE_MOTOR, Bot.RIGHT_BLOCKER, Bot.LEFT_BLOCKER);
        GamepadEx pad = new GamepadEx(gamepad1);

        telemetry.addLine("Shooter ready. Press A to spin up.");
        telemetry.addLine("The angle servo and blockers move when you press START.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        intake.BlockerClose();
        boolean wasAtSpeed = false;

        while (opModeIsActive()) {
            pad.readButtons();

            // Flywheel
            if (pad.wasJustPressed(Button.A))          shooter.toggle();
            if (pad.wasJustPressed(Button.DPAD_UP))    shooter.adjustTargetRpm(COARSE_RPM_STEP);
            if (pad.wasJustPressed(Button.DPAD_DOWN))  shooter.adjustTargetRpm(-COARSE_RPM_STEP);
            if (pad.wasJustPressed(Button.DPAD_RIGHT)) shooter.adjustTargetRpm(FINE_RPM_STEP);
            if (pad.wasJustPressed(Button.DPAD_LEFT))  shooter.adjustTargetRpm(-FINE_RPM_STEP);
            shooter.setOpenLoopTest(pad.isDown(Button.BACK));

            // Angle servo (raw stick is negative when pushed up, and GamepadEx doesn't flip the right one)
            shooter.angle.adjustWithStick(-gamepad1.right_stick_y);
            if (pad.wasJustPressed(Button.RIGHT_BUMPER)) shooter.angle.adjustPosition(SERVO_STEP);
            if (pad.wasJustPressed(Button.LEFT_BUMPER))  shooter.angle.adjustPosition(-SERVO_STEP);

            // Blockers
            if (pad.wasJustPressed(Button.X)) {
                if (intake.isBlockerOpen()) intake.BlockerClose();
                else intake.BlockerOpen();
            }

            // Intake: neither trigger (or both) = stop
            boolean in  = pad.getTrigger(Trigger.RIGHT_TRIGGER) > TRIGGER_THRESHOLD;
            boolean out = pad.getTrigger(Trigger.LEFT_TRIGGER) > TRIGGER_THRESHOLD;
            if (in == out) intake.Stop();
            else if (in)   intake.Intake();
            else           intake.Outtake();

            shooter.update();   // flywheel + angle servo

            // Rumble once when the flywheel reaches speed
            boolean atSpeed = shooter.isAtSpeed();
            if (atSpeed && !wasAtSpeed) gamepad1.rumble(250);
            wasAtSpeed = atSpeed;

            // Telemetry
            if (shooter.isOpenLoopTest()) {
                telemetry.addLine("=== kV CALIBRATION (full power) ===");
                telemetry.addLine("Hold until RPM stops rising, then copy kV into Shooter.java");
                telemetry.addData("Suggested kV", "%.7f", shooter.getSuggestedKV());
            }
            telemetry.addData("Flywheel", shooter.isEnabled() ? "ON" : "OFF");
            telemetry.addData("RPM", "target %.0f  actual %.0f  error %.0f", shooter.getTargetRpm(),
                    shooter.getRpm(), shooter.getTargetRpm() - shooter.getRpm());
            telemetry.addData("AT SPEED", atSpeed ? "YES - FIRE" : "no");
            telemetry.addData("Motor power", "%.2f%s", shooter.getPower(), shooter.isBoosting() ? "  BOOSTING" : "");
            telemetry.addData("Boost count", shooter.getBoostCount());
            telemetry.addData("Battery", "%.2f V", shooter.getBatteryVoltage());
            telemetry.addData("Servo pos", "%.3f", shooter.angle.getPosition());
            telemetry.addData("Blockers", intake.isBlockerOpen() ? "OPEN" : "CLOSED");
            telemetry.addData("Intake power", "%.2f", intake.getPower());
            telemetry.update();
        }

        shooter.stop();
        intake.Stop();
    }
}