package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.Shooter;

import java.util.List;

/**
 * kV calibration for the shooter. No buttons needed.
 *
 * 1. Select "Shooter kV Calibration" on the Driver Station, press INIT, then START.
 * 2. The flywheel runs at FULL POWER for a few seconds, then stops by itself.
 * 3. Copy the "RESULT kV" number into kV in Shooter.java.
 *
 * Keep hands and balls clear of the flywheel.
 */
@TeleOp(name = "Shooter kV Calibration", group = "Shooter")
public class ShooterKvCalibration extends LinearOpMode {

    /** Total time at full power. */
    private static final double RUN_SECONDS = 6.0;
    /** Only measure after this long, once the flywheel has finished speeding up. */
    private static final double MEASURE_AFTER_SECONDS = 3.5;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        Shooter shooter = new Shooter(hardwareMap, "Cannon");

        telemetry.addLine("kV CALIBRATION");
        telemetry.addLine("On START the flywheel runs at FULL POWER for "
                + (int) RUN_SECONDS + " seconds, then stops.");
        telemetry.addLine("Keep hands and balls clear. Use a charged battery.");
        telemetry.addData("Current kV in code", "%.7f", Shooter.kV);
        telemetry.update();

        waitForStart();

        ElapsedTime timer = new ElapsedTime();
        double sumKv = 0, sumRpm = 0, sumVolts = 0;
        int samples = 0;

        // ---------- Full-power run ----------
        shooter.setOpenLoopTest(true);
        while (opModeIsActive() && timer.seconds() < RUN_SECONDS) {
            shooter.update();

            boolean measuring = timer.seconds() >= MEASURE_AFTER_SECONDS;
            double kv = shooter.getSuggestedKV();
            if (measuring && !Double.isNaN(kv)) {
                sumKv += kv;
                sumRpm += shooter.getRpm();
                sumVolts += shooter.getBatteryVoltage();
                samples++;
            }

            telemetry.addLine(measuring ? "MEASURING..." : "Spinning up...");
            telemetry.addData("Time", "%.1f / %.1f s", timer.seconds(), RUN_SECONDS);
            telemetry.addData("RPM", "%.0f", shooter.getRpm());
            telemetry.addData("Battery", "%.2f V", shooter.getBatteryVoltage());
            telemetry.update();
        }

        // ---------- Stop and show the result ----------
        shooter.stop();

        while (opModeIsActive()) {
            shooter.update(); // keeps the motor off

            telemetry.addLine("=== DONE ===");
            if (samples == 0 || sumRpm / samples < 1000) {
                telemetry.addLine("PROBLEM: the RPM was too low or negative to measure.");
                telemetry.addLine("Check the encoder cable port and ENCODER_REVERSED in Shooter.java.");
                if (samples > 0) telemetry.addData("Average RPM", "%.0f", sumRpm / samples);
            } else {
                telemetry.addData("RESULT kV", "%.7f", sumKv / samples);
                telemetry.addData("Average full-power RPM", "%.0f", sumRpm / samples);
                telemetry.addData("Average battery", "%.2f V", sumVolts / samples);
                telemetry.addData("Old kV in code", "%.7f", Shooter.kV);
                telemetry.addLine("Put RESULT kV into kV in Shooter.java, then redeploy.");
            }
            telemetry.addLine("Press STOP when done.");
            telemetry.update();
        }

        shooter.stop();
    }
}