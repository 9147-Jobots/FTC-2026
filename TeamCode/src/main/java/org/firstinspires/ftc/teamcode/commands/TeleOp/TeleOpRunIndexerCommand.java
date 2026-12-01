package org.firstinspires.ftc.teamcode.commands.TeleOp;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.framework.Command;
import org.firstinspires.ftc.teamcode.framework.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;

import java.util.Collections;
import java.util.Set;

/**
 * Command responsible for controlling the Indexer mechanism in TeleOp:
 * - Gamepad B (held) or Left Trigger (held): Runs Indexer forward (60%).
 * - Gamepad Y (held): Runs Indexer in REVERSE at full power (100%).
 */
@SuppressWarnings("unused")
public class TeleOpRunIndexerCommand implements Command {
    private final IndexerSubsystem indexerSubsystem;
    private final Gamepad gamepad;
    private boolean indexerRunning = false;

    public TeleOpRunIndexerCommand(IndexerSubsystem indexerSubsystem, Gamepad gamepad) {
        this.indexerSubsystem = indexerSubsystem;
        this.gamepad = gamepad;
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(indexerSubsystem);
    }

    @Override
    public void init() {}

    @Override
    public void execute() {
        boolean leftTriggerPressed = gamepad.left_trigger > 0.2;
        boolean reversePressed = gamepad.y;
        boolean buttonBPressed = gamepad.b;

        if (reversePressed) {
            indexerSubsystem.reverseIndexer(1.0);
            indexerRunning = true;
        } else if (leftTriggerPressed || buttonBPressed) {
            indexerSubsystem.runIndexer();
            indexerRunning = true;
        } else if (indexerRunning) {
            indexerSubsystem.stopIndexer();
            indexerRunning = false;
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        indexerSubsystem.stopIndexer();
        indexerRunning = false;
    }
}
