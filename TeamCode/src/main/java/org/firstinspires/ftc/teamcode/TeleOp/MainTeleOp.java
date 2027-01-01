package org.firstinspires.ftc.teamcode.TeleOp;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.Bot;
import org.firstinspires.ftc.teamcode.subsystems.FieldPositions;
import org.firstinspires.ftc.teamcode.subsystems.FlowerArm;
import org.firstinspires.ftc.teamcode.subsystems.FieldPositions.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.FieldPositions.Cell;
import org.firstinspires.ftc.teamcode.subsystems.FieldPositions.StartSpot;

/**
 * Field-centric competition TeleOp. All the robot logic lives in Bot; this file
 * only maps the gamepads to it.
 *
 * GAMEPAD 1 (driver)
 *   Left stick       - drive (field-centric)
 *   Right stick X    - turn
 *   Left bumper      - HOLD to auto-aim the cannon at the nearest CELL of your HIVE (you can
 *                      still drive). The target switches when the other CELL becomes nearer.
 *   Left trigger     - HOLD for slow mode
 *   Right trigger    - intake ON / OFF: press once to start, press again to stop (starts OFF)
 *   Right bumper     - HOLD to open the blockers (closed when released)
 *   A                - cannon ON / OFF
 *   B                - HOLD to outtake (always beats the intake; on release the intake goes
 *                      back to whatever it was, ON or OFF)
 *   X                - reset heading: point the robot straight away from you, then press
 *   Y                - flower arm: first press lowers it, next press raises it back (toggles)
 *
 * GAMEPAD 2 (operator, fine-tuning on top of the automatic RPM / servo)
 *   Left/right bumper  - auto-aim trim: 1 in further LEFT / RIGHT at the CELL per press
 *   Right/left trigger - flower arm trim: a tiny bit UP / DOWN per press (only the position
 *                        the arm is in now)
 *   D-pad up/down      - RPM trim +/-25
 *   D-pad right/left   - angle servo trim +/-0.005
 *   Y                  - clear ALL trims (aim, flower arm, RPM and angle servo)
 *
 * DURING INIT (gamepad 1)
 *   D-pad left/right - RED / BLUE alliance
 *   D-pad up/down    - FAR / CLOSE start position
 *   B                - pose from Autonomous, or the chosen start position
 *
 * Positions are in FieldPositions; robot settings are in Bot, Shooter and Intake.
 */
@TeleOp(name = "Main TeleOp", group = "Competition")
public class MainTeleOp extends LinearOpMode {

    private static final Alliance DEFAULT_ALLIANCE = Alliance.RED;
    private static final StartSpot DEFAULT_START = StartSpot.CLOSE;
    /** Use the pose saved by Autonomous when there is one. */
    private static final boolean USE_AUTO_END_POSE_BY_DEFAULT = true;

    private static final double TRIGGER_THRESHOLD = 0.3;
    /** A trigger must come back below this before its next press counts. */
    private static final double TRIGGER_RELEASE   = 0.15;
    private static final double RPM_TRIM_STEP     = 25;
    private static final double SERVO_TRIM_STEP   = 0.005;
    private static final double AIM_TRIM_STEP_IN  = 1.0;

    @Override
    public void runOpMode() {
        Bot bot = new Bot(hardwareMap, DEFAULT_ALLIANCE);
        GamepadEx driver = new GamepadEx(gamepad1);
        GamepadEx operator = new GamepadEx(gamepad2);

        // ---------- INIT: choose alliance and start position ----------
        Alliance alliance = DEFAULT_ALLIANCE;
        StartSpot startSpot = DEFAULT_START;
        boolean autoPoseAvailable = PoseStorage.hasPose();
        boolean useAutoPose = USE_AUTO_END_POSE_BY_DEFAULT && autoPoseAvailable;

        /*while (opModeInInit()) {
            driver.readButtons();
            if (driver.wasJustPressed(GamepadKeys.Button.DPAD_LEFT))  alliance = Alliance.RED;
            if (driver.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) alliance = Alliance.BLUE;
            if (driver.wasJustPressed(GamepadKeys.Button.DPAD_UP))    startSpot = StartSpot.FAR;
            if (driver.wasJustPressed(GamepadKeys.Button.DPAD_DOWN))  startSpot = StartSpot.CLOSE;
            if (driver.wasJustPressed(GamepadKeys.Button.B) && autoPoseAvailable) useAutoPose = !useAutoPose;

            Pose chosen = useAutoPose ? PoseStorage.get() : FieldPositions.startPose(alliance, startSpot);
            Cell firstCell = FieldPositions.cellFor(alliance, chosen, null);
            Pose aim = FieldPositions.cellAim(alliance, firstCell);
            Pose dist = FieldPositions.cellDistance(alliance, firstCell);

            telemetry.addLine("=== SET UP (gamepad 1) ===");
            telemetry.addData("Alliance (D-pad L/R)", alliance);
            telemetry.addData("Start spot (D-pad U/D)", startSpot);
            if (autoPoseAvailable) {
                telemetry.addData("Start from (B)", useAutoPose ? "POSE FROM AUTONOMOUS" : "CHOSEN START SPOT");
            } else {
                telemetry.addLine("No Autonomous pose saved: using the chosen start spot.");
            }
            telemetry.addData("Robot will think it starts at", Bot.formatPose(chosen));
            telemetry.addData("First target CELL (nearest)", firstCell);
            telemetry.addData("CELL aim point", "x %.1f  y %.1f", aim.x(), aim.y());
            telemetry.addData("CELL distance point", "x %.1f  y %.1f", dist.x(), dist.y());
            telemetry.update();
        }*/
        bot.flowerArm.Up();
        waitForStart();
        if (isStopRequested()) return;

        // ---------- START ----------
        bot.setAlliance(alliance);
        bot.setPose(useAutoPose ? PoseStorage.get() : FieldPositions.startPose(alliance, startSpot));
        PoseStorage.clear(); // never reuse this pose in a later run

        boolean wasAtSpeed = false;
        boolean intakeOn = false;            // right trigger toggles this; starts OFF
        boolean intakeTriggerDown = false;   // so one press counts once
        boolean rightArmTrigger = false;     // operator right trigger is held
        boolean leftArmTrigger = false;      // operator left trigger is held
        boolean flowerArmDown = false;   // the arm doesn't move until the first Y press

        while (opModeIsActive()) {
            driver.readButtons();
            operator.readButtons();

            // ---------- Driver: buttons ----------
            if (driver.wasJustPressed(GamepadKeys.Button.A)) bot.cannon.toggle();
            if (driver.wasJustPressed(GamepadKeys.Button.X)){
                bot.resetHeading();

            }
            if (driver.wasJustPressed(GamepadKeys.Button.Y)) {
                flowerArmDown = !flowerArmDown;
                if (flowerArmDown) bot.flowerArm.Down();
                else bot.flowerArm.Up();
            }

            // ---------- Driver: drive + aim ----------
            bot.drive(
                    driver.getLeftY(),
                    driver.getLeftX(),
                    driver.getRightX(),
                    driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > TRIGGER_THRESHOLD,  // slow mode
                    driver.isDown(GamepadKeys.Button.LEFT_BUMPER));                          // aim

            // ---------- Driver: intake + blockers ----------
            // Right trigger: each new press switches the intake ON or OFF
            double intakeTrigger = driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER);
            if (!intakeTriggerDown && intakeTrigger > TRIGGER_THRESHOLD) {
                intakeTriggerDown = true;
                intakeOn = !intakeOn;
            } else if (intakeTriggerDown && intakeTrigger < TRIGGER_RELEASE) {
                intakeTriggerDown = false;
            }

            // B (hold) outtakes and always wins over the intake
            if (driver.isDown(GamepadKeys.Button.B)) {
                bot.intake.Outtake();
            } else if (intakeOn) {
                bot.intake.Intake();
            } else {
                bot.intake.Stop();
            }

            if (driver.isDown(GamepadKeys.Button.RIGHT_BUMPER)) {
                bot.intake.BlockerOpen();
            } else {
                bot.intake.BlockerClose();
            }

            // ---------- Operator: trims ----------
            if (operator.wasJustPressed(GamepadKeys.Button.DPAD_UP))      bot.cannon.adjustRpmTrim(RPM_TRIM_STEP);
            if (operator.wasJustPressed(GamepadKeys.Button.DPAD_DOWN))    bot.cannon.adjustRpmTrim(-RPM_TRIM_STEP);
            if (operator.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT))   bot.cannon.adjustServoTrim(SERVO_TRIM_STEP);
            if (operator.wasJustPressed(GamepadKeys.Button.DPAD_LEFT))    bot.cannon.adjustServoTrim(-SERVO_TRIM_STEP);
            if (operator.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER))  bot.adjustAimTrim(AIM_TRIM_STEP_IN);   // left
            if (operator.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) bot.adjustAimTrim(-AIM_TRIM_STEP_IN);  // right
            if (operator.wasJustPressed(GamepadKeys.Button.Y))            bot.clearTrims();

            // Flower arm trim: one small nudge per trigger press
            boolean trimUp = triggerHeld(operator.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER), rightArmTrigger);
            if (trimUp && !rightArmTrigger) bot.flowerArm.adjustTrim(FlowerArm.TRIM_STEP);
            rightArmTrigger = trimUp;

            boolean trimDown = triggerHeld(operator.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER), leftArmTrigger);
            if (trimDown && !leftArmTrigger) bot.flowerArm.adjustTrim(-FlowerArm.TRIM_STEP);
            leftArmTrigger = trimDown;

            // ---------- Cannon RPM + angle from distance, then run everything ----------
            bot.autoAdjust();
            bot.update();

            // Rumble once when the cannon reaches speed
            boolean atSpeed = bot.cannon.isAtSpeed();
            if (atSpeed && !wasAtSpeed) gamepad1.rumble(250);
            wasAtSpeed = atSpeed;

            bot.addTelemetry(telemetry);
            telemetry.update();
        }
        bot.stop();
    }

    /** Is the trigger pressed? Once pressed, it must drop below TRIGGER_RELEASE to count as let go. */
    private static boolean triggerHeld(double value, boolean wasHeld) {
        return value > (wasHeld ? TRIGGER_RELEASE : TRIGGER_THRESHOLD);
    }
}