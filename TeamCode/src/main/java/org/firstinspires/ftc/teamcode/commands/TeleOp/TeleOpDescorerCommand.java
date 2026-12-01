package org.firstinspires.ftc.teamcode.commands.TeleOp;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.framework.Command;
import org.firstinspires.ftc.teamcode.framework.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.DescorerSubsystem;

import java.util.Collections;
import java.util.Set;

/**
 * Command responsible for controlling descorer synchronized servos in TeleOp.
 * - Left Bumper: Toggle descorer position between Maximum (185°) and Minimum (80°) on rising edge.
 * - D-Pad UP: Increase descorer angle by +5 degrees on rising edge.
 * - D-Pad DOWN: Decrease descorer angle by -5 degrees on rising edge.
 * - Right Bumper: Unbound / free for other keybindings.
 */
@SuppressWarnings("unused")
public class TeleOpDescorerCommand implements Command {
    private final DescorerSubsystem descorerSubsystem;
    private final Gamepad gamepad;

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastLeftBumper = false;

    private static final double FIVE_DEGREES = 5.0;

    public TeleOpDescorerCommand(DescorerSubsystem descorerSubsystem, Gamepad gamepad) {
        this.descorerSubsystem = descorerSubsystem;
        this.gamepad = gamepad;
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(descorerSubsystem);
    }

    @Override
    public void init() {}

    @Override
    public void execute() {
        // Left Bumper toggles descorer state (Max / Min) on rising edge
        if (gamepad.left_bumper && !lastLeftBumper) {
            descorerSubsystem.toggleDescorer();
        }
        lastLeftBumper = gamepad.left_bumper;

        // D-pad UP increases descorer angle by 5 degrees on rising edge
        if (gamepad.dpad_up && !lastDpadUp) {
            descorerSubsystem.adjustDescorerAngleDegrees(FIVE_DEGREES);
        }
        lastDpadUp = gamepad.dpad_up;

        // D-pad DOWN decreases descorer angle by 5 degrees on rising edge
        if (gamepad.dpad_down && !lastDpadDown) {
            descorerSubsystem.adjustDescorerAngleDegrees(-FIVE_DEGREES);
        }
        lastDpadDown = gamepad.dpad_down;
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        // Servos hold position when command ends
    }
}
