package org.firstinspires.ftc.teamcode.commands.TeleOp;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.framework.Command;
import org.firstinspires.ftc.teamcode.framework.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

import java.util.Collections;
import java.util.Set;

/**
 * Command responsible for controlling the Intake and Indexer in TeleOp:
 * - Left Trigger (held): Runs Intake (100% forward) and Indexer (60% forward).
 * - Gamepad Y (held): Runs Intake and Indexer in REVERSE at half power (50%).
 */
@SuppressWarnings("unused")
public class TeleOpRunIntakeCommand implements Command {
    private final IntakeSubsystem intakeSubsystem;
    private final IndexerSubsystem indexerSubsystem;
    private final Gamepad gamepad;
    private boolean intakeRunning = false;

    public TeleOpRunIntakeCommand(IntakeSubsystem intakeSubsystem, IndexerSubsystem indexerSubsystem, Gamepad gamepad) {
        this.intakeSubsystem = intakeSubsystem;
        this.indexerSubsystem = indexerSubsystem;
        this.gamepad = gamepad;
    }

    public TeleOpRunIntakeCommand(IntakeSubsystem intakeSubsystem, Gamepad gamepad) {
        this(intakeSubsystem, null, gamepad);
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
            intakeSubsystem.reverseIntake(0.5);
            if (indexerSubsystem != null) {
                indexerSubsystem.reverseIndexer(0.5);
            }
            intakeRunning = true;
        } else if (leftTriggerPressed) {
            intakeSubsystem.runIntake();
            if (indexerSubsystem != null) {
                indexerSubsystem.runIndexer();
            }
            intakeRunning = true;
        } else if (intakeRunning) {
            intakeSubsystem.stopIntake();
            if (indexerSubsystem != null) {
                indexerSubsystem.stopIndexer();
            }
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
        if (indexerSubsystem != null) {
            indexerSubsystem.stopIndexer();
        }
        intakeRunning = false;
    }
}
