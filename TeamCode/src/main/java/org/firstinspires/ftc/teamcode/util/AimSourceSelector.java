package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.subsystems.AprilTagVisionSubsystem;

/**
 * Selective system decider between Vision and Odometry target tracking applications.
 */
public class AimSourceSelector {

    /**
     * Enum return value representing the active decider choice between Vision and Odometry.
     */
    public enum AimSource {
        VISION,
        ODOMETRY;

        /**
         * Simple boolean check to decide if Vision is selected.
         */
        public boolean isVision() {
            return this == VISION;
        }

        /**
         * Simple boolean check to decide if Odometry is selected.
         */
        public boolean isOdometry() {
            return this == ODOMETRY;
        }
    }

    /**
     * Decides between using VISION and ODOMETRY positional values and lookup tables.
     * Configured to always use ODOMETRY for 100% field position tracking.
     */
    public static AimSource selectAimSource(AprilTagVisionSubsystem visionSubsystem) {
        return AimSource.ODOMETRY;
    }

    /**
     * Overload for deciding aim source based on a direct boolean check.
     */
    public static AimSource selectAimSource(boolean hasAprilTags) {
        return AimSource.ODOMETRY;
    }
}
