package org.firstinspires.ftc.teamcode.commands.Auto;

import org.firstinspires.ftc.teamcode.framework.Command;
import org.firstinspires.ftc.teamcode.framework.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

import java.util.Collections;
import java.util.Set;

/**
 * Instant command responsible for pre-spinning the shooter flywheel and positioning the hood for autonomous routines.
 * Default velocity: 1400.0 TPS (most common operating velocity in ShooterLookupTable).
 * Default hood angle: 250.0 degrees.
 * Finishes immediately so the flywheel continues spinning in the background during autonomous path movement or wait sequences.
 */
@SuppressWarnings("unused")
public class AutoShooterRampUpCommand implements Command {
    public static final double DEFAULT_AUTO_TARGET_TPS = 1400.0;
    public static final double DEFAULT_AUTO_HOOD_DEGREES = 250.0;

    private final ShooterSubsystem shooterSubsystem;
    private final double targetTps;
    private final double hoodDegrees;

    public AutoShooterRampUpCommand(ShooterSubsystem shooterSubsystem) {
        this(shooterSubsystem, DEFAULT_AUTO_TARGET_TPS, DEFAULT_AUTO_HOOD_DEGREES);
    }

    public AutoShooterRampUpCommand(ShooterSubsystem shooterSubsystem, double targetTps) {
        this(shooterSubsystem, targetTps, DEFAULT_AUTO_HOOD_DEGREES);
    }

    public AutoShooterRampUpCommand(ShooterSubsystem shooterSubsystem, double targetTps, double hoodDegrees) {
        this.shooterSubsystem = shooterSubsystem;
        this.targetTps = targetTps;
        this.hoodDegrees = hoodDegrees;
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(shooterSubsystem);
    }

    @Override
    public void init() {
        shooterSubsystem.runFlywheelVelocity(targetTps);
        shooterSubsystem.setHoodAngleDegrees(hoodDegrees);
    }

    @Override
    public void execute() {
        // Instant action executed in init()
    }

    @Override
    public boolean isFinished() {
        return true;
    }

    @Override
    public void end(boolean interrupted) {
        // Flywheel continues running in background
    }
}
