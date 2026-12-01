package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagVisionSubsystem;

/**
 * Selective system decider between Vision and Odometry target tracking applications.
 * Vision distance is used under 0.8m threshold; Odometry distance is used at or above 0.8m.
 */
@Config
public class AimSourceSelector {

    public static double VISION_DISTANCE_CUTOFF_METERS = 0.8;

    public enum AimSource {
        VISION,
        ODOMETRY;

        public boolean isVision() {
            return this == VISION;
        }

        public boolean isOdometry() {
            return this == ODOMETRY;
        }
    }

    /**
     * Decides distance aim source: returns VISION if target is detected and distance < 0.8m; otherwise ODOMETRY.
     */
    public static AimSource selectAimSource(AprilTagVisionSubsystem visionSubsystem) {
        if (visionSubsystem != null && visionSubsystem.getProjectedTargetResult().isTargetDetected()) {
            double visionDist = visionSubsystem.getProjectedTargetResult().getDistanceMeters();
            if (visionDist < VISION_DISTANCE_CUTOFF_METERS) {
                return AimSource.VISION;
            }
        }
        return AimSource.ODOMETRY;
    }

    /** Overload accepting explicit detection and distance. */
    public static AimSource selectAimSource(boolean hasAprilTags, double visionDistanceMeters) {
        if (hasAprilTags && visionDistanceMeters < VISION_DISTANCE_CUTOFF_METERS) {
            return AimSource.VISION;
        }
        return AimSource.ODOMETRY;
    }

    public static AimSource selectAimSource(boolean hasAprilTags) {
        return hasAprilTags ? AimSource.VISION : AimSource.ODOMETRY;
    }
}
