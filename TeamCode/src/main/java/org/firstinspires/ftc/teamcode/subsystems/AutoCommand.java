package org.firstinspires.ftc.teamcode.subsystems;

/**
 * One step of an Autonomous: drive a path, shoot, wait, run the intake, ...
 *
 * You normally don't write these yourself: build them with AutoCommands
 * (AutoCommands.follow(...), AutoCommands.shoot(...), AutoCommands.sequence(...)).
 */
public interface AutoCommand {

    /** Called once when the command begins. */
    void start();

    /** Called every loop while the command runs. Return true when it is finished. */
    boolean update();

    /** Called once if the command is cut off early (for example by a timeout). */
    default void end() {}
}