package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Building blocks for an Autonomous. Combine them into one big command:
 *
 *   AutoCommand auto = AutoCommands.sequence(
 *       AutoCommands.follow(bot, toShoot),
 *       AutoCommands.shoot(bot, 3.0, 0.5),   // intake 3 s, gate opens after 0.5 s
 *       AutoCommands.parallel(
 *           AutoCommands.follow(bot, toPickup),
 *           AutoCommands.instant(() -> bot.intake.Intake())),
 *       AutoCommands.instant(() -> bot.intake.Stop()));
 *
 * Then run it in your LinearOpMode loop (see ExampleAuto):
 *
 *   auto.start();
 *   while (opModeIsActive() && !auto.update()) {
 *       bot.autoAdjust();
 *       bot.update();
 *   }
 *
 * Commands never block the loop, so Pedro keeps updating the whole time.
 */
public final class AutoCommands {

    private AutoCommands() {}

    // =====================================================================
    //  SHOOTING SETTINGS
    // =====================================================================

    /** shoot(): longest time (from the start of shoot) to wait for the flywheel before opening the gate anyway. */
    public static double SPIN_UP_TIMEOUT_S = 2.5;
    /**
     * shoot(): stop the intake for a moment after each shot while the flywheel recovers,
     * so the next ball isn't fired slow. Set false to keep the intake running the whole time.
     */
    public static boolean PAUSE_INTAKE_WHILE_RECOVERING = true;
    /** aim(): counted as done once aimed, or after this long. */
    public static double DEFAULT_AIM_TIMEOUT_S = 1.5;

    // =====================================================================
    //  COMBINING COMMANDS
    // =====================================================================

    /** Runs the commands one after another. */
    public static AutoCommand sequence(AutoCommand... commands) {
        return new AutoCommand() {
            int i = 0;

            @Override public void start() {
                i = 0;
                if (commands.length > 0) commands[0].start();
            }

            @Override public boolean update() {
                while (i < commands.length) {
                    if (!commands[i].update()) return false;
                    i++;
                    if (i < commands.length) commands[i].start();
                }
                return true;
            }

            @Override public void end() {
                if (i < commands.length) commands[i].end();
            }
        };
    }

    /** Runs the commands at the same time. Finished when ALL of them are finished. */
    public static AutoCommand parallel(AutoCommand... commands) {
        return new AutoCommand() {
            final boolean[] done = new boolean[commands.length];

            @Override public void start() {
                for (int i = 0; i < commands.length; i++) {
                    done[i] = false;
                    commands[i].start();
                }
            }

            @Override public boolean update() {
                boolean all = true;
                for (int i = 0; i < commands.length; i++) {
                    if (!done[i]) done[i] = commands[i].update();
                    all &= done[i];
                }
                return all;
            }

            @Override public void end() {
                for (int i = 0; i < commands.length; i++) if (!done[i]) commands[i].end();
            }
        };
    }

    /** Runs the commands at the same time. Finished as soon as ANY one finishes; the rest are stopped. */
    public static AutoCommand race(AutoCommand... commands) {
        return new AutoCommand() {
            @Override public void start() {
                for (AutoCommand c : commands) c.start();
            }

            @Override public boolean update() {
                int finished = -1;
                for (int i = 0; i < commands.length && finished < 0; i++) {
                    if (commands[i].update()) finished = i;
                }
                if (finished < 0) return false;
                for (int i = 0; i < commands.length; i++) if (i != finished) commands[i].end();
                return true;
            }

            @Override public void end() {
                for (AutoCommand c : commands) c.end();
            }
        };
    }

    /** Stops a command after a time limit, so a stuck step can't ruin the rest of Autonomous. */
    public static AutoCommand withTimeout(AutoCommand command, double seconds) {
        return race(command, waitSeconds(seconds));
    }

    // =====================================================================
    //  SIMPLE STEPS
    // =====================================================================

    /** Does something once and finishes immediately, e.g. instant(() -> bot.intake.Intake()). */
    public static AutoCommand instant(Runnable action) {
        return new AutoCommand() {
            @Override public void start() { action.run(); }
            @Override public boolean update() { return true; }
        };
    }

    /** Waits a fixed time. */
    public static AutoCommand waitSeconds(double seconds) {
        return new AutoCommand() {
            final ElapsedTime timer = new ElapsedTime();
            @Override public void start() { timer.reset(); }
            @Override public boolean update() { return timer.seconds() >= seconds; }
        };
    }

    /** Waits until something is true, e.g. waitUntil(() -> bot.cannon.isAtSpeed()). */
    public static AutoCommand waitUntil(BooleanSupplier condition) {
        return new AutoCommand() {
            @Override public void start() {}
            @Override public boolean update() { return condition.getAsBoolean(); }
        };
    }

    // =====================================================================
    //  DRIVING
    // =====================================================================

    /** Follows a Pedro path. Finished when Pedro says the path is done (it then holds the end pose). */
    public static AutoCommand follow(Bot bot, Path path) {
        return new AutoCommand() {
            @Override public void start() { bot.follower.follow(path); }
            @Override public boolean update() { return !bot.follower.isBusy(); }
            @Override public void end() { bot.follower.hold(bot.getPose()); }   // cut off: stop where we are
        };
    }

    /** Follows a path, giving up after maxSeconds (then holds where it is). */
    public static AutoCommand follow(Bot bot, Path path, double maxSeconds) {
        return withTimeout(follow(bot, path), maxSeconds);
    }

    /**
     * Builds the path when this step STARTS (from wherever the robot is then), then follows it.
     * If the maker returns null (nothing to drive), the robot just holds where it is.
     * Use it when the robot might not be where you planned, e.g. after a timeout:
     *   followLater(bot, () -> Paths.line(bot.getPose(), park).linear(bot.getPose(), park), 5.0)
     */
    public static AutoCommand followLater(Bot bot, Supplier<Path> pathMaker, double maxSeconds) {
        AutoCommand inner = new AutoCommand() {
            boolean nothingToDo;

            @Override public void start() {
                Path path = pathMaker.get();
                nothingToDo = (path == null);              // null = already there
                if (nothingToDo) bot.follower.hold(bot.getPose());
                else bot.follower.follow(path);
            }
            @Override public boolean update() { return nothingToDo || !bot.follower.isBusy(); }
            @Override public void end() { bot.follower.hold(bot.getPose()); }
        };
        return withTimeout(inner, maxSeconds);
    }

    /** Holds the robot at a pose (useful to stay still while doing something else). */
    public static AutoCommand hold(Bot bot, Pose pose) {
        return instant(() -> bot.follower.hold(pose));
    }

    /**
     * Turns in place so the cannon faces the targeted CELL, using Pedro's hold.
     * Finished when aimed, or after maxSeconds.
     */
    public static AutoCommand aim(Bot bot, double maxSeconds) {
        return new AutoCommand() {
            final ElapsedTime timer = new ElapsedTime();
            @Override public void start() {
                timer.reset();
                Pose p = bot.getPose();
                bot.follower.hold(new Pose(p.x(), p.y(), bot.aimTargetHeading()));
            }
            @Override public boolean update() { return bot.isAimed() || timer.seconds() >= maxSeconds; }
        };
    }

    public static AutoCommand aim(Bot bot) {
        return aim(bot, DEFAULT_AIM_TIMEOUT_S);
    }

    // =====================================================================
    //  DOING THINGS PART-WAY ALONG A PATH  (put these in parallel(...) with follow(...))
    // =====================================================================

    /**
     * Runs an action once the current path is this far along (0.0 = start, 1.0 = end).
     * Use with a single path (Paths.line / curve / through), not a chained Paths.path(...).
     */
    public static AutoCommand atProgress(Bot bot, double fraction, Runnable action) {
        return new AutoCommand() {
            final ElapsedTime timer = new ElapsedTime();
            @Override public void start() { timer.reset(); }
            @Override public boolean update() {
                // Skip the very first loop, before Pedro has measured progress on the new path.
                if (timer.milliseconds() < 50) return false;
                if (bot.follower.completion() >= fraction || !bot.follower.isBusy()) {
                    action.run();
                    return true;
                }
                return false;
            }
        };
    }

    /** Runs an action once the robot is within radiusIn inches of (x, y). Works with any path. */
    public static AutoCommand whenNear(Bot bot, double x, double y, double radiusIn, Runnable action) {
        return new AutoCommand() {
            @Override public void start() {}
            @Override public boolean update() {
                Pose p = bot.getPose();
                if (Math.hypot(x - p.x(), y - p.y()) <= radiusIn) {
                    action.run();
                    return true;
                }
                return false;
            }
        };
    }

    /** Runs an action when a chained path (Paths.path(a, b, c)) reaches piece number index (0 = first). */
    public static AutoCommand atChainPiece(Bot bot, int index, Runnable action) {
        return waitUntilThen(() -> bot.follower.pathIndex() >= index, action);
    }

    private static AutoCommand waitUntilThen(BooleanSupplier condition, Runnable action) {
        return new AutoCommand() {
            @Override public void start() {}
            @Override public boolean update() {
                if (!condition.getAsBoolean()) return false;
                action.run();
                return true;
            }
        };
    }

    // =====================================================================
    //  CANNON
    // =====================================================================

    /** Turns the cannon on (RPM and angle follow the distance automatically via bot.autoAdjust()). */
    public static AutoCommand cannonOn(Bot bot) {
        return instant(() -> bot.cannon.setEnabled(true));
    }

    public static AutoCommand cannonOff(Bot bot) {
        return instant(() -> bot.cannon.setEnabled(false));
    }

    /**
     * Turns the cannon on and waits until it is at speed, or until maxSeconds have passed.
     * Put it before the first shoot(): the cannon then stays on, so later shoot()s don't wait.
     */
    public static AutoCommand spinUp(Bot bot, double maxSeconds) {
        return sequence(cannonOn(bot), withTimeout(waitUntil(() -> bot.cannon.isAtSpeed()), maxSeconds));
    }

    /**
     * SHOOT, by time:
     *
     *   1. Runs the INTAKE and spins up the FLYWHEEL, with the GATE (blockers) still closed,
     *      so the balls are pushed up against the gate, ready to go.
     *   2. After gateDelaySeconds, OPENS THE GATE and the intake pushes the balls into the cannon.
     *      If the flywheel isn't at speed yet, the gate waits for it, but never past
     *      SPIN_UP_TIMEOUT_S from the start.
     *   3. If PAUSE_INTAKE_WHILE_RECOVERING is true, the intake stops for a moment after
     *      each shot while the flywheel gets back up to speed, so every shot is at full speed.
     *   4. At intakeSeconds (counted from the start, so it includes the delay), closes the
     *      gate and stops the intake. The flywheel is LEFT ON, so the next shoot() is faster;
     *      use cannonOff(bot) when you're done.
     *
     * Example: shoot(bot, 3.0, 0.5) = intake for 3 s in total, gate opens after 0.5 s.
     * Aim first: end your path facing the CELL, or use aim(bot) before this.
     */
    public static AutoCommand shoot(Bot bot, double intakeSeconds, double gateDelaySeconds) {
        return new AutoCommand() {
            final ElapsedTime timer = new ElapsedTime();
            boolean gateOpen;

            @Override public void start() {
                timer.reset();
                gateOpen = false;
                bot.intake.BlockerClose();      // gate shut while getting ready
                bot.intake.intakePower(1);;            // 1. intake running: balls wait at the gate
                bot.cannon.setEnabled(true);    // 1. flywheel spinning up
            }

            @Override public boolean update() {
                double t = timer.seconds();
                if (t >= intakeSeconds) {       // 4. time's up
                    finish();
                    return true;
                }

                if (!gateOpen) {
                    boolean delayDone = t >= gateDelaySeconds;
                    boolean flywheelReady = bot.cannon.isAtSpeed() || t >= SPIN_UP_TIMEOUT_S;
                    if (delayDone && flywheelReady) {
                        gateOpen = true;
                        bot.intake.BlockerOpen();          // 2. open the gate: fire
                    }
                    return false;
                }

                // 3. Optionally pause the intake while the flywheel recovers from the last shot.
               /* if (PAUSE_INTAKE_WHILE_RECOVERING && bot.cannon.isBoosting()) //bot.intake.Stop();
                else bot.intake.Intake();*/
                return false;
            }

            @Override public void end() { finish(); }

            private void finish() {
                bot.intake.Stop();
                bot.intake.BlockerClose();
            }
        };
    }


    // =====================================================================
    //  INTAKE, BLOCKERS, FLOWER ARM  (one-line shortcuts)
    // =====================================================================

    public static AutoCommand intakeOn(Bot bot)     { return instant(() -> bot.intake.Intake()); }
    public static AutoCommand outtake(Bot bot)      { return instant(() -> bot.intake.Outtake()); }
    public static AutoCommand intakeOff(Bot bot)    { return instant(() -> bot.intake.Stop()); }
    public static AutoCommand blockerOpen(Bot bot)  { return instant(() -> bot.intake.BlockerOpen()); }
    public static AutoCommand blockerClose(Bot bot) { return instant(() -> bot.intake.BlockerClose()); }
    public static AutoCommand flowerArmUp(Bot bot)   { return instant(() -> bot.flowerArm.Up()); }
    public static AutoCommand flowerArmDown(Bot bot) { return instant(() -> bot.flowerArm.Down()); }
}