package org.firstinspires.ftc.teamcode.commands.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.framework.Command;
import org.firstinspires.ftc.teamcode.framework.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagVisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.util.AimSourceSelector;
import org.firstinspires.ftc.teamcode.util.AimSourceSelector.AimSource;
import org.firstinspires.ftc.teamcode.util.ShooterLookupTable;

import java.util.Collections;
import java.util.Set;

/**
 * Command responsible for dynamic shooter flywheel pre-spinning and hood pre-positioning.
 * - Computes dynamic target flywheel velocity and hood angle based on real-time distance (Vision or Odometry fallback).
 * - Pre-spins flywheel so that pulling Auto-Aim & Shoot trigger executes firing with 0ms delay.
 */
@SuppressWarnings("unused")
public class ShooterRampUpCommand implements Command {
    private final ShooterSubsystem shooterSubsystem;
    private final AprilTagVisionSubsystem visionSubsystem;
    private final Odometry odometry;
    private final ShooterLookupTable lookupTable;

    private final Double fixedTargetTps;
    private final Double fixedHoodDegrees;

    /** Dynamic pre-spin constructor using real-time Vision/Odometry distance lookup. */
    public ShooterRampUpCommand(ShooterSubsystem shooterSubsystem,
                                AprilTagVisionSubsystem visionSubsystem,
                                Odometry odometry,
                                ShooterLookupTable lookupTable) {
        this.shooterSubsystem = shooterSubsystem;
        this.visionSubsystem = visionSubsystem;
        this.odometry = odometry;
        this.lookupTable = lookupTable != null ? lookupTable : new ShooterLookupTable();
        this.fixedTargetTps = null;
        this.fixedHoodDegrees = null;
    }

    /** Static pre-spin constructor using fixed velocity and hood angle. */
    public ShooterRampUpCommand(ShooterSubsystem shooterSubsystem, double targetTps, double hoodDegrees) {
        this.shooterSubsystem = shooterSubsystem;
        this.visionSubsystem = null;
        this.odometry = null;
        this.lookupTable = null;
        this.fixedTargetTps = targetTps;
        this.fixedHoodDegrees = hoodDegrees;
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(shooterSubsystem);
    }

    @Override
    public void init() {}

    @Override
    public void execute() {
        if (fixedTargetTps != null && fixedHoodDegrees != null) {
            shooterSubsystem.runFlywheelVelocity(fixedTargetTps);
            shooterSubsystem.setHoodAngleDegrees(fixedHoodDegrees);
            return;
        }

        // Determine aiming source (Vision or Odometry)
        AimSource source = visionSubsystem != null ?
                AimSourceSelector.selectAimSource(visionSubsystem) :
                AimSourceSelector.selectAimSource(false);

        double distanceMeters;
        if (source.isVision() && visionSubsystem != null && visionSubsystem.getProjectedTargetResult().isTargetDetected()) {
            distanceMeters = visionSubsystem.getProjectedTargetResult().getDistanceMeters();
        } else if (odometry != null) {
            Pose2D pose = odometry.getPose();
            if (pose != null) {
                double robotX = pose.getX(DistanceUnit.METER);
                double robotY = pose.getY(DistanceUnit.METER);
                double[] hivePos = AutoAimAndShootCommand.resolveTargetHivePosition(visionSubsystem, robotX, robotY);
                distanceMeters = Math.hypot(hivePos[0] - robotX, hivePos[1] - robotY);
            } else {
                distanceMeters = AutoAimAndShootCommand.DEFAULT_FALLBACK_DISTANCE_METERS;
            }
        } else {
            distanceMeters = AutoAimAndShootCommand.DEFAULT_FALLBACK_DISTANCE_METERS;
        }

        // Query lookup table for nominal target state at calculated distance
        ShooterLookupTable activeTable = (lookupTable != null) ? lookupTable : new ShooterLookupTable();
        ShooterLookupTable.ShooterTargetState targetState = activeTable.getInterpolatedState(distanceMeters, source);
        shooterSubsystem.setTargetState(targetState);
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        shooterSubsystem.stopShooter();
    }
}
