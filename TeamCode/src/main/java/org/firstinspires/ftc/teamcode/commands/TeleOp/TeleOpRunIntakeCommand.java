package org.firstinspires.ftc.teamcode.commands.TeleOp;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.framework.Command;
import org.firstinspires.ftc.teamcode.framework.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

import java.util.Collections;
import java.util.Set;

/**
 * Command responsible for controlling the Intake mechanism in TeleOp:
 * - Left Trigger (held): Runs Intake (100% forward).
 * - Gamepad Y (held): Runs Intake in REVERSE at full power (100%).
 */
@SuppressWarnings("unused")
public class TeleOpRunIntakeCommand implements Command {
    private final IntakeSubsystem intakeSubsystem;
    private final Gamepad gamepad;
    private boolean intakeRunning = false;

    public TeleOpRunIntakeCommand(IntakeSubsystem intakeSubsystem, Gamepad gamepad) {
        this.intakeSubsystem = intakeSubsystem;
        this.gamepad = gamepad;
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(intakeSubsystem);
    }

    @Override
    public void init() {}

    @Override
    public void execute() {
        boolean leftTriggerPressed = gamepad.left_trigger > 0.2;
        boolean reversePressed = gamepad.y;

        if (reversePressed) {
            intakeSubsystem.reverseIntake(1.0);
            intakeRunning = true;
        } else if (leftTriggerPressed) {
            intakeSubsystem.runIntake(1.0);
            intakeRunning = true;
        } else if (intakeRunning) {
            intakeSubsystem.stopIntake();
            intakeRunning = false;
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        intakeSubsystem.stopIntake();
        intakeRunning = false;
    }
}
