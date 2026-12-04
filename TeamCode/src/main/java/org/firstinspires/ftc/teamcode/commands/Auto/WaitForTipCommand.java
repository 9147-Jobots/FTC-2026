package org.firstinspires.ftc.teamcode.commands.Auto;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.framework.Command;
import org.firstinspires.ftc.teamcode.framework.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagVisionSubsystem;
import org.firstinspires.ftc.teamcode.vision.AprilTagTargetGroup;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.Collections;
import java.util.List;
import java.util.Set;

/**
 * Autonomous Command that waits until an AprilTag of the active alliance is detected by vision.
 * Features customizable timeout protection and consecutive detection frame debouncing.
 */
@SuppressWarnings("unused")
public class WaitForTipCommand implements Command {

    public static final double DEFAULT_TIMEOUT_SECONDS = 12.0;
    public static final int DEFAULT_REQUIRED_FRAMES = 2;

    private final AprilTagVisionSubsystem visionSubsystem;
    private final double timeoutSeconds;
    private final int requiredConsecutiveFrames;

    private final ElapsedTime timer = new ElapsedTime();
    private int consecutiveDetections = 0;

    /** Full Constructor with configurable timeout and debounce frame threshold. */
    public WaitForTipCommand(AprilTagVisionSubsystem visionSubsystem, double timeoutSeconds, int requiredConsecutiveFrames) {
        this.visionSubsystem = visionSubsystem;
        this.timeoutSeconds = timeoutSeconds;
        this.requiredConsecutiveFrames = requiredConsecutiveFrames;
    }

    /** Constructor with configurable timeout and default 2-frame debounce. */
    public WaitForTipCommand(AprilTagVisionSubsystem visionSubsystem, double timeoutSeconds) {
        this(visionSubsystem, timeoutSeconds, DEFAULT_REQUIRED_FRAMES);
    }

    /** Default Constructor (12.0s timeout, 2-frame debounce). */
    public WaitForTipCommand(AprilTagVisionSubsystem visionSubsystem) {
        this(visionSubsystem, DEFAULT_TIMEOUT_SECONDS, DEFAULT_REQUIRED_FRAMES);
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(visionSubsystem);
    }

    @Override
    public void init() {
        timer.reset();
        consecutiveDetections = 0;
    }

    @Override
    public void execute() {
        if (visionSubsystem == null) return;

        boolean allianceTagDetected = false;
        List<AprilTagDetection> detections = visionSubsystem.getDetections();
        AprilTagTargetGroup.Alliance activeAlliance = visionSubsystem.getActiveAlliance();

        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDetection = (AprilTagSingleDetection) detection;
                int tagId = singleDetection.id;
                AprilTagTargetGroup group = AprilTagTargetGroup.getGroupForTag(tagId);
                if (group != null && group.getAlliance() == activeAlliance) {
                    allianceTagDetected = true;
                    break;
                }
            }
        }

        if (allianceTagDetected) {
            consecutiveDetections++;
        } else {
            consecutiveDetections = 0;
        }
    }

    @Override
    public boolean isFinished() {
        return visionSubsystem == null
                || consecutiveDetections >= requiredConsecutiveFrames
                || timer.seconds() >= timeoutSeconds;
    }

    @Override
    public void end(boolean interrupted) {
        // Command finishes when tag is detected or timeout occurs
    }

    /** Returns true if the command finished due to seeing the target rather than timing out. */
    public boolean isTargetDetected() {
        return consecutiveDetections >= requiredConsecutiveFrames;
    }
}
