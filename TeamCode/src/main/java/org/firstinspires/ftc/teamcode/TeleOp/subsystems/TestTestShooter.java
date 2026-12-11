package org.firstinspires.ftc.teamcode.TeleOp.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

/**
 * Flywheel / cannon speed controller for a 6000 RPM motor
 * (e.g. goBILDA Yellow Jacket 5203 1:1, 28 encoder ticks per motor rev).
 *
 * Control law (runs every loop, call update()):
 *
 *   NORMAL:  power = (kV * targetVel + kS + kP * error + kI * integral) * (12V / battery)
 *   BOOST:   power = 1.0   (when far below target, e.g. right after a ball is shot)
 *
 * Boost works for ANY target RPM because it triggers on the error (target - measured),
 * not on a fixed speed. Hysteresis (BOOST_ON_RPM / BOOST_OFF_RPM) prevents chatter.
 */
public class TestTestShooter {

    // ===================== HARDWARE SETTINGS =====================

    public static final double TICKS_PER_MOTOR_REV = 28.0;
    public static final double GEAR_RATIO = 1.0;
    public static final DcMotorSimple.Direction MOTOR_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final boolean ENCODER_REVERSED = false;
    public static final double MOTOR_FREE_RPM = 6000.0;
    public static final double MAX_TARGET_RPM = (MOTOR_FREE_RPM * 0.92) / GEAR_RATIO;
    public static final double DEFAULT_RPM = 4000.0;

    // ===================== TUNING CONSTANTS =====================

    /** Power per tick/s at 12V. Use the calibration test (hold X in ShooterTune) to refine. */
    public static double kV = 1.0 / 2750.0;   // NOTE: 1.0 / 2750.0, not 1 / 2750 (integer division = 0)
    public static double kS = 0.04;
    public static double kP = 0.001;
    public static double kI = 0.0;

    public static double INTEGRAL_ZONE_RPM = 250.0;
    public static double MAX_INTEGRAL_POWER = 0.15;

    // ---------- Boost recovery ----------
    public static boolean BOOST_ENABLED = true;
    /** Start full-power boost when this many RPM below target. */
    public static double BOOST_ON_RPM = 100.0;
    /** Stop boosting within this many RPM of target. Raise if it overshoots. */
    public static double BOOST_OFF_RPM = 40.0;

    // ---------- Feed readiness ----------
    /** OK to feed the next ball when within this many RPM of target (no settle delay). */
    public static double FEED_READY_TOLERANCE_RPM = 100.0;

    // ---------- At speed (strict, with settle) ----------
    public static double AT_SPEED_TOLERANCE_RPM = 75.0;
    public static double AT_SPEED_SETTLE_MS = 120.0;

    public static double VELOCITY_FILTER = 0.6;

    public static final double NOMINAL_VOLTAGE = 12.0;
    private static final double VOLTAGE_READ_INTERVAL_MS = 100.0;

    // ===================== STATE =====================

    private final DcMotorEx motor;
    private final List<VoltageSensor> voltageSensors;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime toleranceTimer = new ElapsedTime();

    private boolean enabled = false;
    private boolean openLoopTest = false;
    private boolean boosting = false;
    private double targetRpm = DEFAULT_RPM;

    private double filteredRpm = 0.0;
    private double integral = 0.0;
    private double batteryVoltage = NOMINAL_VOLTAGE;
    private double lastPower = 0.0;
    private boolean inTolerance = false;

    public TestTestShooter(HardwareMap hardwareMap, String motorName) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setDirection(MOTOR_DIRECTION);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        voltageSensors = hardwareMap.getAll(VoltageSensor.class);
        double v = readBatteryVoltage();
        if (v > 0) batteryVoltage = v;

        loopTimer.reset();
        voltageTimer.reset();
    }

    // ===================== PUBLIC API =====================

    /** Call this exactly once per loop, in both TeleOp and Autonomous. */
    public void update() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt > 0.1) dt = 0.1;

        if (voltageTimer.milliseconds() >= VOLTAGE_READ_INTERVAL_MS) {
            voltageTimer.reset();
            double v = readBatteryVoltage();
            if (v > 7.0) batteryVoltage += 0.3 * (v - batteryVoltage);
        }

        double rawTps = motor.getVelocity();
        if (ENCODER_REVERSED) rawTps = -rawTps;
        double rawRpm = ticksPerSecToRpm(rawTps);
        filteredRpm += VELOCITY_FILTER * (rawRpm - filteredRpm);

        if (openLoopTest) {
            setMotorPower(1.0);
            integral = 0;
            inTolerance = false;
            boosting = false;
            return;
        }

        if (!enabled || targetRpm <= 0) {
            setMotorPower(0.0);
            integral = 0;
            inTolerance = false;
            boosting = false;
            return;
        }

        double errorRpm = targetRpm - filteredRpm;

        // ---- Boost decision (hysteresis) ----
        if (BOOST_ENABLED) {
            if (!boosting && errorRpm > BOOST_ON_RPM) {
                boosting = true;
            } else if (boosting && errorRpm < BOOST_OFF_RPM) {
                boosting = false;
            }
        } else {
            boosting = false;
        }

        if (boosting) {
            integral = 0;
            setMotorPower(1.0);
        } else {
            double targetTps = rpmToTicksPerSec(targetRpm);
            double measuredTps = rpmToTicksPerSec(filteredRpm);
            double error = targetTps - measuredTps;

            double ff = kV * targetTps + kS;
            double p = kP * error;

            double i = 0.0;
            if (kI > 0) {
                if (Math.abs(error) < rpmToTicksPerSec(INTEGRAL_ZONE_RPM)) {
                    integral += error * dt;
                    double limit = MAX_INTEGRAL_POWER / kI;
                    integral = Range.clip(integral, -limit, limit);
                } else {
                    integral = 0;
                }
                i = kI * integral;
            }

            double power = (ff + p + i) * (NOMINAL_VOLTAGE / batteryVoltage);
            setMotorPower(Range.clip(power, 0.0, 1.0));
        }

        // ---- "At speed" tracking ----
        if (Math.abs(errorRpm) <= AT_SPEED_TOLERANCE_RPM) {
            if (!inTolerance) {
                inTolerance = true;
                toleranceTimer.reset();
            }
        } else {
            inTolerance = false;
        }
    }

    public void setEnabled(boolean on) {
        enabled = on;
        if (!on) {
            integral = 0;
            boosting = false;
        }
    }

    public void toggle() { setEnabled(!enabled); }
    public boolean isEnabled() { return enabled; }

    /** Sets the target FLYWHEEL RPM (clamped to 0..MAX_TARGET_RPM). */
    public void setTargetRpm(double rpm) {
        targetRpm = Range.clip(rpm, 0.0, MAX_TARGET_RPM);
    }

    public void adjustTargetRpm(double delta) { setTargetRpm(targetRpm + delta); }
    public double getTargetRpm() { return targetRpm; }
    public double getRpm() { return filteredRpm; }

    /** Strict: within AT_SPEED tolerance continuously for the settle time. */
    public boolean isAtSpeed() {
        return enabled && !openLoopTest && inTolerance
                && toleranceTimer.milliseconds() >= AT_SPEED_SETTLE_MS;
    }

    /** Fast check for feeding the next ball: on, and within FEED_READY_TOLERANCE_RPM of target. */
    public boolean isReadyToFeed() {
        return enabled && !openLoopTest
                && Math.abs(targetRpm - filteredRpm) <= FEED_READY_TOLERANCE_RPM;
    }

    /** True while the controller is in full-power recovery. Useful for telemetry. */
    public boolean isBoosting() { return boosting; }

    public double getPower() { return lastPower; }
    public double getBatteryVoltage() { return batteryVoltage; }

    public void setOpenLoopTest(boolean on) { openLoopTest = on; }
    public boolean isOpenLoopTest() { return openLoopTest; }

    /** From the full-power test: kV = (V/12 - kS) / measured ticks per second. */
    public double getSuggestedKV() {
        double tps = rpmToTicksPerSec(filteredRpm);
        if (tps < 100) return Double.NaN;
        return (batteryVoltage / NOMINAL_VOLTAGE - kS) / tps;
    }

    public void stop() {
        enabled = false;
        openLoopTest = false;
        boosting = false;
        setMotorPower(0.0);
    }

    // ===================== HELPERS =====================

    private void setMotorPower(double power) {
        if (Math.abs(power - lastPower) > 0.001 || (power == 0.0 && lastPower != 0.0)) {
            motor.setPower(power);
            lastPower = power;
        }
    }

    private double readBatteryVoltage() {
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            double v = sensor.getVoltage();
            if (v > 0) min = Math.min(min, v);
        }
        return Double.isInfinite(min) ? -1 : min;
    }

    /** Encoder ticks/sec (motor) -> flywheel RPM */
    public static double ticksPerSecToRpm(double tps) {
        return tps * 60.0 / (TICKS_PER_MOTOR_REV * GEAR_RATIO);
    }

    /** Flywheel RPM -> encoder ticks/sec (motor) */
    public static double rpmToTicksPerSec(double rpm) {
        return rpm * TICKS_PER_MOTOR_REV * GEAR_RATIO / 60.0;
    }
}