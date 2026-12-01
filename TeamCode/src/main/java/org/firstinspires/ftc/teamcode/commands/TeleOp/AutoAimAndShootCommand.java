package org.firstinspires.ftc.teamcode.commands.TeleOp;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.framework.Command;
import org.firstinspires.ftc.teamcode.framework.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagVisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.util.AimSourceSelector.AimSource;
import org.firstinspires.ftc.teamcode.util.ShooterLookupTable;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;

/**
 * Command responsible for automatic vision and odometry aiming and 2D-velocity-compensated shooter control:
 * - Queries AprilTagVisionSubsystem for hybrid distance and trusted vision yaw offsets.
 * - Manages a 2-State Machine: RAMPING_UP and ACTIVE_SHOOTING.
 * - RAMPING_UP: Holds hood at nominal angle until flywheel velocity & heading targets are ready.
 * - ACTIVE_SHOOTING: Uses 2D bilinear interpolation to continuously adjust hood angle for real-time measured velocity sags without pausing.
 */
@SuppressWarnings("unused")
public class AutoAimAndShootCommand implements Command {

    public enum ShooterState {
        RAMPING_UP,        // Flywheel spinning up; hood held at nominal angle; feeding locked
        ACTIVE_SHOOTING    // Active feeding; hood continuously adjusts via 2D bilinear lookup against actual velocity
    }

    private final ShooterSubsystem shooterSubsystem;
    private final DriveSubsystem driveSubsystem;
    private final IndexerSubsystem indexerSubsystem;
    private final IntakeSubsystem intakeSubsystem;
    private final AprilTagVisionSubsystem visionSubsystem;
    private final Odometry odometry;
    private final Gamepad gamepad;
    private final ShooterLookupTable lookupTable;

    private final ElapsedTime commandTimer = new ElapsedTime();
    private static final double OVERRIDE_TIMEOUT_SECONDS = 3.0;

    public static final double DEFAULT_FALLBACK_DISTANCE_METERS = 1.2;

    private static final double KP_YAW = 0.015;
    private static final double MAX_YAW_POWER = 0.30; // 30% maximum turning power cap
    private static final double HEADING_TOLERANCE_DEGREES = 3.0;

    private boolean autoFeedingActive = false;
    private AimSource lastAimSource = AimSource.ODOMETRY;
    private ShooterState currentState = ShooterState.RAMPING_UP;

    /** Primary Constructor accepting Odometry subsystem directly. */
    public AutoAimAndShootCommand(ShooterSubsystem shooterSubsystem,
                                  DriveSubsystem driveSubsystem,
                                  IndexerSubsystem indexerSubsystem,
                                  IntakeSubsystem intakeSubsystem,
                                  AprilTagVisionSubsystem visionSubsystem,
                                  Odometry odometry,
                                  Gamepad gamepad,
                                  ShooterLookupTable lookupTable) {
        this.shooterSubsystem = shooterSubsystem;
        this.driveSubsystem = driveSubsystem;
        this.indexerSubsystem = indexerSubsystem;
        this.intakeSubsystem = intakeSubsystem;
        this.visionSubsystem = visionSubsystem;
        this.odometry = odometry;
        this.gamepad = gamepad;
        this.lookupTable = lookupTable;
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return new HashSet<>(Arrays.asList(shooterSubsystem, driveSubsystem, indexerSubsystem));
    }

    @Override
    public void init() {
        commandTimer.reset();
        autoFeedingActive = false;
        currentState = ShooterState.RAMPING_UP;
    }

    @Override
    public void execute() {
        AimSource source = (visionSubsystem != null) ? visionSubsystem.getAimSource(odometry) : AimSource.ODOMETRY;
        this.lastAimSource = source;

        double distanceMeters = (visionSubsystem != null) ? visionSubsystem.getTargetDistanceMeters(odometry) : DEFAULT_FALLBACK_DISTANCE_METERS;
        double yawErrorDegrees = (visionSubsystem != null) ? visionSubsystem.getTargetYawDegrees(odometry) : 0.0;
        boolean hasTarget = (visionSubsystem != null) && visionSubsystem.hasValidTarget(odometry);

        // Read real-time low-pass filtered flywheel velocity from subsystem
        double actualVelocity = shooterSubsystem.getFlywheelVelocity();

        // Query 2D Lookup Table based on state
        ShooterLookupTable.ShooterTargetState targetState;
        if (currentState == ShooterState.ACTIVE_SHOOTING) {
            // ACTIVE SHOOTING: Query 2D Bilinear map using real-time measured velocity
            targetState = lookupTable.get2DInterpolatedState(distanceMeters, actualVelocity, source);
        } else {
            // RAMPING / RECOVERING: Query nominal target state
            targetState = lookupTable.getInterpolatedState(distanceMeters, source);
        }

        // Apply flywheel target velocity & hood angle
        shooterSubsystem.setTargetState(targetState);

        // Compute drivetrain heading turning power (capped at 30%)
        double yawPower = hasTarget ? Math.max(-MAX_YAW_POWER, Math.min(MAX_YAW_POWER, KP_YAW * yawErrorDegrees)) : 0.0;

        // Combine driver translation inputs with automatic heading yaw
        double axial = gamepad != null ? -gamepad.left_stick_y : 0.0;
        double lateral = gamepad != null ? gamepad.left_stick_x : 0.0;

        driveSubsystem.drive(axial, lateral, yawPower);

        // State Machine Readiness Checks
        boolean timeoutOverride = commandTimer.seconds() >= OVERRIDE_TIMEOUT_SECONDS;
        boolean velocityOnTarget = shooterSubsystem.isReady();
        boolean headingOnTarget = !hasTarget || (Math.abs(yawErrorDegrees) <= HEADING_TOLERANCE_DEGREES);

        switch (currentState) {
            case RAMPING_UP:
                if ((velocityOnTarget && headingOnTarget) || timeoutOverride) {
                    currentState = ShooterState.ACTIVE_SHOOTING;
                    startFeeding();
                }
                break;

            case ACTIVE_SHOOTING:
                // Feeds continuously without pause; hood micro-adjusts via 2D lookup table
                break;

            default:
                break;
        }
    }

    private void startFeeding() {
        shooterSubsystem.startKickerPulsing();
        indexerSubsystem.runIndexer();
        intakeSubsystem.runIntake();
        autoFeedingActive = true;
    }

    private void stopFeeding() {
        shooterSubsystem.stopKicker();
        indexerSubsystem.stopIndexer();
        intakeSubsystem.stopIntake();
        autoFeedingActive = false;
    }

    public AimSource getActiveAimSource() {
        return lastAimSource;
    }

    public ShooterState getShooterState() {
        return currentState;
    }

    public boolean isAutoFeedingActive() {
        return autoFeedingActive;
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        shooterSubsystem.stopShooter();
        stopFeeding();
        driveSubsystem.drive(0, 0, 0);
        currentState = ShooterState.RAMPING_UP;
    }
}
