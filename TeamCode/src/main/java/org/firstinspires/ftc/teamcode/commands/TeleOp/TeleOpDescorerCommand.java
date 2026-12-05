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
 */
@SuppressWarnings("unused")
public class TeleOpDescorerCommand implements Command {
    private final DescorerSubsystem descorerSubsystem;
    private final Gamepad gamepad;

    private boolean lastLeftBumper = false;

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
