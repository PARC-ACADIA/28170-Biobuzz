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
 *   power = (kV * targetVel + kS + kP * error + kI * integral) * (12V / batteryVoltage)
 *
 *  - Feedforward (kV, kS) does most of the work: it predicts the power needed
 *    for a given speed, so the flywheel gets there fast without overshoot.
 *  - kP / kI correct for whatever the feedforward misses (friction, a ball
 *    passing through, etc).
 *  - Voltage compensation keeps the RPM the same whether your battery
 *    is at 13.5V or 12.0V. This is the main reason a plain setPower()
 *    shooter is inconsistent over a match.
 *  - Power is never negative, so the flywheel is never "braked" by reverse
 *    power (hard on the motor and gears). It coasts down instead.
 *
 * Wiring: the motor's encoder cable MUST be plugged into the encoder port
 * that matches the motor's power port, or the RPM will read 0.
 */
public class Shooter {

    // ===================== HARDWARE SETTINGS =====================

    /** Encoder ticks per MOTOR shaft revolution. goBILDA bare/1:1 motors = 28. */
    public static final double TICKS_PER_MOTOR_REV = 28.0;

    /**
     * Motor revolutions per ONE flywheel revolution.
     * 1.0 = flywheel directly on motor. 2.0 = flywheel spins at half motor speed.
     * 0.5 = flywheel spins twice as fast as the motor.
     */
    public static final double GEAR_RATIO = 1.0;

    /** Flip this if positive power spins the flywheel the wrong way. */
    public static final DcMotorSimple.Direction MOTOR_DIRECTION = DcMotorSimple.Direction.REVERSE;

    /**
     * Flip this if the telemetry shows NEGATIVE RPM while the flywheel spins the
     * correct way. It only flips the encoder reading, not the motor.
     * (MOTOR_DIRECTION flips both the motor and the encoder, so it can't fix this.)
     */
    public static final boolean ENCODER_REVERSED = false;

    /** Motor free speed. Under load it will not actually reach this. */
    public static final double MOTOR_FREE_RPM = 6000.0;

    /**
     * Highest FLYWHEEL RPM you're allowed to ask for. Kept below free speed so the
     * controller always has some power left over to recover after a shot.
     */
    public static final double MAX_TARGET_RPM = (MOTOR_FREE_RPM * 0.92) / GEAR_RATIO;

    public static final double DEFAULT_RPM = 4000.0;   // starting flywheel RPM

    // ===================== TUNING CONSTANTS =====================
    // Units: power (-1..1) per encoder tick/second.

    /** Power per tick/s at 12V. Ideal 6000 RPM motor: 1 / 2800 tps. Use the calibration test to measure yours. */
    public static double kV = 1.0 / 2800.0;
    /** Minimum power to overcome friction. Typical 0.02 - 0.08. */
    public static double kS = 0.04;
    /** Proportional gain. 100 RPM error ~ 47 tps -> 0.047 power with kP = 0.001. */
    public static double kP = 0.001;
    /** Integral gain. Leave at 0 unless the RPM sits slightly below the target. Try 0.0005. */
    public static double kI = 0.0;

    /** Integral only builds when within this many RPM of target (prevents windup during spin-up). */
    public static double INTEGRAL_ZONE_RPM = 250.0;
    /** Max power the integral term can add or remove. */
    public static double MAX_INTEGRAL_POWER = 0.15;

    // ===================== RECOVERY BOOST =====================
    // After a shot the RPM drops suddenly. When it falls more than BOOST_START_DROP_RPM
    // below the target, the motor goes to BOOST_POWER until the RPM is back within
    // BOOST_END_DROP_RPM of the target. Then the normal control takes over again.
    // This also makes the first spin-up faster.

    /** Set false to turn the boost off completely. */
    public static boolean RECOVERY_BOOST_ENABLED = true;
    /** Start boosting when the RPM is this far BELOW target. Lower = reacts to smaller drops. */
    public static double BOOST_START_DROP_RPM = 100.0;
    /** Stop boosting when the RPM is back within this much of target. Raise it if the RPM overshoots after a boost. */
    public static double BOOST_END_DROP_RPM = 30.0;
    /** Power used while boosting (1.0 = full). Lower it (e.g. 0.85) for a gentler boost. */
    public static double BOOST_POWER = 1.0;

    /** "At speed" = within this many RPM of target... */
    public static double AT_SPEED_TOLERANCE_RPM = 75.0;
    /** ...continuously for this long. */
    public static double AT_SPEED_SETTLE_MS = 120.0;

    /** Velocity low-pass filter. 1.0 = no filtering, smaller = smoother but laggier. */
    public static double VELOCITY_FILTER = 0.6;

    public static final double NOMINAL_VOLTAGE = 12.0;
    /** Battery voltage is read only this often, because reading it slows the loop down. */
    private static final double VOLTAGE_READ_INTERVAL_MS = 100.0;

    // ===================== AUTO ADJUST (distance -> RPM / servo) =====================
    // Fitted from shooting tests. Distance = from the BACK of the robot to the HIVE, in inches.

    /** The distances you tested; the formulas are not trusted outside this range. */
    public static final double FIT_MIN_DIST = 19.0;
    public static final double FIT_MAX_DIST = 74.0;

    // ===================== STATE =====================

    private final DcMotorEx motor;
    private final List<VoltageSensor> voltageSensors;

    /** The angle servo, or null if this Shooter was made without one. */
    public final ShooterAngle angle;

    private double rpmTrim = 0.0;
    private double servoTrim = 0.0;
    private double lastAutoDistance = Double.NaN;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime toleranceTimer = new ElapsedTime();

    private boolean enabled = false;
    private boolean openLoopTest = false;
    private double targetRpm = DEFAULT_RPM;

    private double filteredRpm = 0.0;
    private double integral = 0.0;
    private double batteryVoltage = NOMINAL_VOLTAGE;
    private double lastPower = 0.0;
    private boolean inTolerance = false;
    private boolean boosting = false;
    private int boostCount = 0;

    /** Flywheel only (used by ShooterTeleOp and the kV calibration). */
    public Shooter(HardwareMap hardwareMap, String motorName) {
        this(hardwareMap, motorName, null);
    }

    /** Flywheel plus the angle servo, so AutoAdjust() can set both. */
    public Shooter(HardwareMap hardwareMap, String motorName, String angleServoName) {
        angle = angleServoName == null ? null : new ShooterAngle(hardwareMap, angleServoName);
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setDirection(MOTOR_DIRECTION);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // We run our own velocity loop, so the hub's built-in one is turned off.
        // The encoder can still be read in this mode.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast, don't brake

        voltageSensors = hardwareMap.getAll(VoltageSensor.class);
        double v = readBatteryVoltage();
        if (v > 0) batteryVoltage = v;

        loopTimer.reset();
        voltageTimer.reset();
    }

    // ===================== PUBLIC API =====================

    /**
     * Sets the flywheel RPM and the angle servo from the distance between the
     * BACK of the robot and the HIVE (inches), plus any trims. Call every loop
     * before update(). Does not turn the flywheel on or off.
     */
    public void AutoAdjust(double distanceFromBackIn) {
        lastAutoDistance = distanceFromBackIn;
        setTargetRpm(rpmForDistance(distanceFromBackIn) + rpmTrim);
        if (angle != null) {
            angle.setPosition(servoForDistance(distanceFromBackIn) + servoTrim);
        }
    }

    /** Flywheel RPM for a distance: straight-line fit, within 20 RPM of every test shot. */
    public static double rpmForDistance(double distanceIn) {
        double x = Range.clip(distanceIn, FIT_MIN_DIST, FIT_MAX_DIST);
        return 6.72 * x + 2063.5;
    }

    /** Angle servo for a distance: curve that levels off at 0.515 from about 46 in. */
    public static double servoForDistance(double distanceIn) {
        double x = Range.clip(distanceIn, FIT_MIN_DIST, FIT_MAX_DIST);
        return Math.min(0.0000480 * x * x - 0.001661 * x + 0.4900, 0.515);
    }

    /** True if the last AutoAdjust distance was inside the range you tested. */
    public boolean isInTestedRange() {
        return lastAutoDistance >= FIT_MIN_DIST && lastAutoDistance <= FIT_MAX_DIST;
    }

    public double getLastAutoDistance() {
        return lastAutoDistance;
    }

    // ----- Trims: small corrections added on top of AutoAdjust -----

    public void adjustRpmTrim(double delta)   { rpmTrim += delta; }
    public void adjustServoTrim(double delta) { servoTrim += delta; }
    public void clearTrims()                  { rpmTrim = 0.0; servoTrim = 0.0; }
    public double getRpmTrim()                { return rpmTrim; }
    public double getServoTrim()              { return servoTrim; }

    /** Call this exactly once per loop, in both TeleOp and Autonomous. Also updates the angle servo. */
    public void update() {
        if (angle != null) angle.update();

        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt > 0.1) dt = 0.1; // ignore a huge gap (e.g. first loop)

        // Battery voltage (smoothed, read occasionally)
        if (voltageTimer.milliseconds() >= VOLTAGE_READ_INTERVAL_MS) {
            voltageTimer.reset();
            double v = readBatteryVoltage();
            if (v > 7.0) batteryVoltage += 0.3 * (v - batteryVoltage);
        }

        // Measured velocity
        double rawTps = motor.getVelocity();
        if (ENCODER_REVERSED) rawTps = -rawTps;
        double rawRpm = ticksPerSecToRpm(rawTps);
        filteredRpm += VELOCITY_FILTER * (rawRpm - filteredRpm);

        // Calibration mode: full power, no feedback
        if (openLoopTest) {
            setMotorPower(1.0);
            integral = 0;
            inTolerance = false;
            boosting = false;
            return;
        }

        // Off
        if (!enabled || targetRpm <= 0) {
            setMotorPower(0.0);
            integral = 0;
            inTolerance = false;
            boosting = false;
            return;
        }

        // Recovery boost: big drop below target -> extra power until nearly recovered
        double dropRpm = targetRpm - filteredRpm; // positive = too slow
        if (RECOVERY_BOOST_ENABLED) {
            if (!boosting && dropRpm >= BOOST_START_DROP_RPM) {
                boosting = true;
                boostCount++;
            } else if (boosting && dropRpm <= BOOST_END_DROP_RPM) {
                boosting = false;
            }
        } else {
            boosting = false;
        }

        if (boosting) {
            setMotorPower(Range.clip(BOOST_POWER, 0.0, 1.0));
            inTolerance = false; // never "at speed" while recovering
            return;              // integral is frozen while boosting (no windup)
        }

        double targetTps = rpmToTicksPerSec(targetRpm);
        double measuredTps = rpmToTicksPerSec(filteredRpm);
        double error = targetTps - measuredTps;

        // Feedforward
        double ff = kV * targetTps + kS;

        // Proportional
        double p = kP * error;

        // Integral, with anti-windup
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

        // Voltage compensation, then clip to 0..1 (no reverse braking)
        double power = (ff + p + i) * (NOMINAL_VOLTAGE / batteryVoltage);
        setMotorPower(Range.clip(power, 0.0, 1.0));

        // "At speed" tracking
        if (Math.abs(targetRpm - filteredRpm) <= AT_SPEED_TOLERANCE_RPM) {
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
        if (!on) integral = 0;
    }

    public void toggle() {
        setEnabled(!enabled);
    }

    public boolean isEnabled() {
        return enabled;
    }

    /** Sets the target FLYWHEEL RPM (clamped to 0..MAX_TARGET_RPM). */
    public void setTargetRpm(double rpm) {
        targetRpm = Range.clip(rpm, 0.0, MAX_TARGET_RPM);
    }

    public void adjustTargetRpm(double delta) {
        setTargetRpm(targetRpm + delta);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /** Current FLYWHEEL RPM (filtered). */
    public double getRpm() {
        return filteredRpm;
    }

    /** True when on and holding the target RPM. Use this to decide when to feed a ball. */
    public boolean isAtSpeed() {
        return enabled && !openLoopTest && inTolerance
                && toleranceTimer.milliseconds() >= AT_SPEED_SETTLE_MS;
    }

    public double getPower() {
        return lastPower;
    }

    /** True while the recovery boost is running. */
    public boolean isBoosting() {
        return boosting;
    }

    /** How many times the boost has kicked in (roughly = shots + spin-ups). */
    public int getBoostCount() {
        return boostCount;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    /**
     * Calibration: runs the motor at full power. Once the RPM settles, read
     * getSuggestedKV() and put that number into kV above.
     */
    public void setOpenLoopTest(boolean on) {
        openLoopTest = on;
    }

    public boolean isOpenLoopTest() {
        return openLoopTest;
    }

    /** From the full-power test: kV = (V/12 - kS) / measured ticks per second. */
    public double getSuggestedKV() {
        double tps = rpmToTicksPerSec(filteredRpm);
        if (tps < 100) return Double.NaN;
        return (batteryVoltage / NOMINAL_VOLTAGE - kS) / tps;
    }

    public void stop() {
        enabled = false;
        openLoopTest = false;
        setMotorPower(0.0);
    }

    // ===================== HELPERS =====================

    private void setMotorPower(double power) {
        // Skip tiny changes: each setPower() is a hub command and slows the loop.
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