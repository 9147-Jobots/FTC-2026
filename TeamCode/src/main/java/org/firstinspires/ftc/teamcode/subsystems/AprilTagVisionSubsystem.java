package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.framework.SubsystemBase;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.util.AimSourceSelector;
import org.firstinspires.ftc.teamcode.util.AimSourceSelector.AimSource;
import org.firstinspires.ftc.teamcode.vision.AprilTagTargetGroup;
import org.firstinspires.ftc.teamcode.vision.VisionTargetResult;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * Subsystem responsible for AprilTag detection, tag group filtering (TAG_36h11),
 * 50° camera pitch 3D rotation, and floor-projected center target estimation.
 * Active target Hive is determined via Pinpoint Odometry field pose.
 */
@SuppressWarnings({"unused", "ReassignedVariable"})
public class AprilTagVisionSubsystem extends SubsystemBase {

    private final Telemetry telemetry;
    private final AprilTagProcessor aprilTagProcessor;
    private final VisionPortal visionPortal;
    private final Odometry odometry;

    private AprilTagTargetGroup.Alliance activeAlliance = AprilTagTargetGroup.Alliance.BLUE;
    private AprilTagTargetGroup activeTargetGroup = null; // null means resolve active group from Odometry pose

    // Camera mount pitch orientation angle (50.0 degrees tilted upwards from horizontal floor)
    public static double CAMERA_PITCH_DEGREES = 50.0;
    // Camera mount forward offset in front of robot center (0.08 meters / 8 cm)
    public static double CAMERA_FORWARD_OFFSET_METERS = 0.08;

    private VisionTargetResult latestProjectedResult = VisionTargetResult.noTarget();

    public AprilTagVisionSubsystem(HardwareMap hardwareMap, Telemetry telemetry, Odometry odometry) {
        super();

        this.telemetry = telemetry;
        this.odometry = odometry;

        // Build Custom AprilTag Library registering team tags 30-45 with exact 3.25 inch tag size
        AprilTagLibrary.Builder libraryBuilder = new AprilTagLibrary.Builder();
        for (int tagId = 30; tagId <= 45; tagId++) {
            libraryBuilder.addTag(new AprilTagMetadata(
                    tagId,
                    "Tag " + tagId,
                    3.25, // Tag size: 3.25 inches
                    DistanceUnit.INCH
            ));
        }
        AprilTagLibrary teamTagLibrary = libraryBuilder.build();

        // Configure AprilTagProcessor with explicit TAG_36h11 family, custom TagLibrary, and Arducam intrinsics
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(teamTagLibrary)
                .setLensIntrinsics(900.0, 900.0, 640.0, 400.0)
                .build();

        // Use VisionPortal.Builder to configure 1280x800 high-resolution MJPEG stream format on Camera1
        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hardwareMap.get(WebcamName.class, "Camera1"));
        builder.addProcessor(aprilTagProcessor);
        builder.setCameraResolution(new Size(1280, 800));
        builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);
        builder.enableLiveView(true);

        visionPortal = builder.build();
    }

    /**
     * Resolves the active target Hive group from Odometry field pose (closest Hive center to robot).
     */
    public static AprilTagTargetGroup resolveTargetGroupFromOdometry(double robotX, double robotY, AprilTagTargetGroup.Alliance alliance) {
        if (alliance == AprilTagTargetGroup.Alliance.RED) {
            double distSq1 = Math.pow(Constants.RED_HIVE_1_CENTER_X_METERS - robotX, 2)
                    + Math.pow(Constants.RED_HIVE_1_CENTER_Y_METERS - robotY, 2);
            double distSq2 = Math.pow(Constants.RED_HIVE_2_CENTER_X_METERS - robotX, 2)
                    + Math.pow(Constants.RED_HIVE_2_CENTER_Y_METERS - robotY, 2);
            return (distSq1 <= distSq2) ? AprilTagTargetGroup.RED_GROUP_1 : AprilTagTargetGroup.RED_GROUP_2;
        } else {
            double distSq1 = Math.pow(Constants.BLUE_HIVE_1_CENTER_X_METERS - robotX, 2)
                    + Math.pow(Constants.BLUE_HIVE_1_CENTER_Y_METERS - robotY, 2);
            double distSq2 = Math.pow(Constants.BLUE_HIVE_2_CENTER_X_METERS - robotX, 2)
                    + Math.pow(Constants.BLUE_HIVE_2_CENTER_Y_METERS - robotY, 2);
            return (distSq1 <= distSq2) ? AprilTagTargetGroup.BLUE_GROUP_1 : AprilTagTargetGroup.BLUE_GROUP_2;
        }
    }

    /**
     * Returns the list of all currently detected AprilTags.
     */
    public List<AprilTagDetection> getDetections() {
        if (aprilTagProcessor == null) return new ArrayList<>();
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        return detections != null ? detections : new ArrayList<>();
    }

    /**
     * Checks if any AprilTags are currently detected.
     */
    public boolean hasDetections() {
        return !getDetections().isEmpty();
    }

    /**
     * Returns the latest projected center target result (distance in meters, yaw in degrees).
     */
    public VisionTargetResult getProjectedTargetResult() {
        return latestProjectedResult;
    }

    public void setActiveAlliance(AprilTagTargetGroup.Alliance alliance) {
        this.activeAlliance = alliance;
    }

    public AprilTagTargetGroup.Alliance getActiveAlliance() {
        return activeAlliance;
    }

    public void setActiveTargetGroup(AprilTagTargetGroup targetGroup) {
        this.activeTargetGroup = targetGroup;
    }

    public AprilTagTargetGroup getActiveTargetGroup() {
        return activeTargetGroup;
    }

    @Override
    public void periodic() {
        List<AprilTagDetection> detections = getDetections();
        telemetry.addData("AprilTag Count", detections.size());
        telemetry.addData("Active Alliance", activeAlliance.name());

        double pitchRad = Math.toRadians(CAMERA_PITCH_DEGREES);
        double cosPitch = Math.cos(pitchRad);
        double sinPitch = Math.sin(pitchRad);

        // Determine active target group: if explicitly set, use it; otherwise ALWAYS resolve from Odometry field pose
        AprilTagTargetGroup selectedGroup = activeTargetGroup;
        if (selectedGroup == null && odometry != null) {
            Pose2D pose = odometry.getPose();
            if (pose != null) {
                double rx = pose.getX(DistanceUnit.METER);
                double ry = pose.getY(DistanceUnit.METER);
                selectedGroup = resolveTargetGroupFromOdometry(rx, ry, activeAlliance);
            }
        }

        double totalCenterXInches = 0.0;
        double totalCenterYInches = 0.0;
        int validDetectionCount = 0;
        int primaryTagId = -1;

        // Process detections belonging ONLY to the Odometry-selected target group
        if (selectedGroup != null) {
            for (AprilTagDetection detection : detections) {
                if (!(detection instanceof AprilTagSingleDetection)) continue;
                AprilTagSingleDetection singleDetection = (AprilTagSingleDetection) detection;

                if (singleDetection.ftcPose == null) continue;

                int tagId = singleDetection.id;
                AprilTagTargetGroup tagGroup = AprilTagTargetGroup.getGroupForTag(tagId);
                if (tagGroup == selectedGroup) {
                    double xCam = singleDetection.ftcPose.x;
                    double yCam = singleDetection.ftcPose.y;
                    double zCam = singleDetection.ftcPose.z;

                    // Rotate 3D pose from 50° tilted camera frame to horizontal floor frame
                    double yFloor = yCam * cosPitch - zCam * sinPitch;

                    // Apply group horizontal offset to projected target center
                    double offsetInches = tagGroup.getTagHorizontalOffsetInches(tagId);
                    double centerXFloorInches = xCam - offsetInches;

                    totalCenterXInches += centerXFloorInches;
                    totalCenterYInches += yFloor;
                    validDetectionCount++;

                    if (primaryTagId == -1) {
                        primaryTagId = tagId;
                    }
                }
            }
        }

        if (validDetectionCount > 0) {
            double avgCenterXInches = totalCenterXInches / validDetectionCount;
            double avgCenterYInches = totalCenterYInches / validDetectionCount;

            // Compute raw 2D floor distance from camera lens (in meters)
            double cameraRawDistInches = Math.hypot(avgCenterXInches, avgCenterYInches);
            double cameraRawDistMeters = cameraRawDistInches * 0.0254;

            // Add direct 8 cm (0.08 m) offset backwards along the same axis
            double distMeters = cameraRawDistMeters + CAMERA_FORWARD_OFFSET_METERS;
            double dist2DFloorInches = distMeters / 0.0254;

            // Compute horizontal yaw offset to projected center in floor plane (in degrees)
            double yawDegrees = Math.toDegrees(Math.atan2(avgCenterXInches, avgCenterYInches));

            latestProjectedResult = new VisionTargetResult(true, primaryTagId, selectedGroup, distMeters, yawDegrees);

            telemetry.addData("Selected Active Group (Odometry)", selectedGroup.name());
            telemetry.addData("Floor Center Dist (M / Inches)", "%4.2fm (%4.1fin)", distMeters, dist2DFloorInches);
            telemetry.addData("Camera Raw Dist (M)", "%4.2fm", cameraRawDistMeters);
            telemetry.addData("Floor Center Yaw (Deg)", "%4.1f°", yawDegrees);
            telemetry.addData("Group Valid Tags Count", validDetectionCount);
        } else {
            latestProjectedResult = VisionTargetResult.noTarget();
            telemetry.addData("Target Center Status", "No Target in Active Group/Alliance");
        }
    }

    /**
     * Resolves the $[X, Y]$ field coordinates (in meters) of the active target Hive center.
     */
    public double[] getActiveHiveCenterPosition(double robotX, double robotY) {
        AprilTagTargetGroup group = (activeTargetGroup != null) ?
                activeTargetGroup :
                resolveTargetGroupFromOdometry(robotX, robotY, activeAlliance);

        switch (group) {
            case BLUE_GROUP_1:
                return new double[]{Constants.BLUE_HIVE_1_CENTER_X_METERS, Constants.BLUE_HIVE_1_CENTER_Y_METERS};
            case BLUE_GROUP_2:
                return new double[]{Constants.BLUE_HIVE_2_CENTER_X_METERS, Constants.BLUE_HIVE_2_CENTER_Y_METERS};
            case RED_GROUP_1:
                return new double[]{Constants.RED_HIVE_1_CENTER_X_METERS, Constants.RED_HIVE_1_CENTER_Y_METERS};
            case RED_GROUP_2:
                return new double[]{Constants.RED_HIVE_2_CENTER_X_METERS, Constants.RED_HIVE_2_CENTER_Y_METERS};
            default:
                return new double[]{Constants.BLUE_HIVE_1_CENTER_X_METERS, Constants.BLUE_HIVE_1_CENTER_Y_METERS};
        }
    }

    /**
     * Returns active AimSource: VISION if AprilTag is detected AND distance < 0.8m, otherwise ODOMETRY.
     */
    public AimSource getAimSource(Odometry odometry) {
        VisionTargetResult result = getProjectedTargetResult();
        if (result.isTargetDetected() && result.getDistanceMeters() < AimSourceSelector.VISION_DISTANCE_CUTOFF_METERS) {
            return AimSource.VISION;
        }
        return AimSource.ODOMETRY;
    }

    /**
     * Computes target distance in meters: Vision distance if AprilTag detected AND < 0.8m, otherwise Odometry distance to Hive center.
     */
    public double getTargetDistanceMeters(Odometry odometry) {
        VisionTargetResult result = getProjectedTargetResult();
        if (result.isTargetDetected() && result.getDistanceMeters() < AimSourceSelector.VISION_DISTANCE_CUTOFF_METERS) {
            return result.getDistanceMeters();
        }
        if (odometry != null) {
            Pose2D pose = odometry.getPose();
            if (pose != null) {
                double rx = pose.getX(DistanceUnit.METER);
                double ry = pose.getY(DistanceUnit.METER);
                double[] hivePos = getActiveHiveCenterPosition(rx, ry);
                return Math.hypot(hivePos[0] - rx, hivePos[1] - ry);
            }
        }
        return 1.2; // Fallback distance
    }

    /**
     * Computes target yaw offset in degrees: Always trusts Vision Yaw when AprilTag detected, otherwise Odometry heading error.
     */
    public double getTargetYawDegrees(Odometry odometry) {
        VisionTargetResult result = getProjectedTargetResult();
        if (result.isTargetDetected()) {
            return result.getYawDegrees(); // Always trust Vision Yaw when detected
        }
        if (odometry != null) {
            Pose2D pose = odometry.getPose();
            if (pose != null) {
                double rx = pose.getX(DistanceUnit.METER);
                double ry = pose.getY(DistanceUnit.METER);
                double[] hivePos = getActiveHiveCenterPosition(rx, ry);
                double dx = hivePos[0] - rx;
                double dy = hivePos[1] - ry;
                double targetAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
                double currentHeadingDeg = pose.getHeading(AngleUnit.DEGREES);
                return -AngleUnit.normalizeDegrees(targetAngleDeg - currentHeadingDeg);
            }
        }
        return 0.0;
    }

    /**
     * Returns true if either an AprilTag is detected or Odometry field pose is available.
     */
    public boolean hasValidTarget(Odometry odometry) {
        return hasDetections() || (odometry != null && odometry.getPose() != null);
    }

    /**
     * Safely closes the VisionPortal stream when OpMode terminates.
     */
    public void stopVision() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
