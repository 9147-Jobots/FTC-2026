package org.firstinspires.ftc.teamcode.nationals_auto;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.commands.Auto.AutoDescorerMaxCommand;
import org.firstinspires.ftc.teamcode.commands.Auto.AutoDescorerMinCommand;
import org.firstinspires.ftc.teamcode.commands.Auto.AutoRunIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.Auto.AutoShooterRampUpCommand;
import org.firstinspires.ftc.teamcode.commands.Auto.AutoStopIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.Auto.FollowPathCommand;
import org.firstinspires.ftc.teamcode.commands.TeleOp.AutoAimAndShootCommand;
import org.firstinspires.ftc.teamcode.commands.TeleOp.ShooterRampUpCommand;
import org.firstinspires.ftc.teamcode.framework.Command;
import org.firstinspires.ftc.teamcode.framework.CommandScheduler;
import org.firstinspires.ftc.teamcode.framework.ParallelDeadlineGroup;
import org.firstinspires.ftc.teamcode.framework.SequentialCommandGroup;
import org.firstinspires.ftc.teamcode.framework.WaitCommand;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.nationals_paths.BlueDoubleDescorePath;
import org.firstinspires.ftc.teamcode.pedroPathing.nationals_paths.BlueFlowerShootParkPath;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagVisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.DescorerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.util.ShooterLookupTable;
import org.firstinspires.ftc.teamcode.vision.AprilTagTargetGroup;

/**
 * Autonomous OpMode for Blue 2 Alliance Shoot & Park.
 * Sequence:
 * 1. Drives Path 1 and Path 2 to end of 2nd path.
 * 2. Pauses and waits 15 seconds.
 * 3. Runs AutoAimAndShootCommand for 5 seconds.
 * 4. Drives Path 3 to park.
 */
@Autonomous(name="Blue Double Descore", group="Blue Alliance")
@SuppressWarnings("unused")
public class BlueDoubleDescoreAuto extends LinearOpMode {

    @Override
    public void runOpMode() {
        CommandScheduler.getInstance().reset();

        DriveSubsystem drive = new DriveSubsystem(hardwareMap, telemetry);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap, telemetry);
        IndexerSubsystem indexer = new IndexerSubsystem(hardwareMap, telemetry);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, telemetry);
        DescorerSubsystem descorer = new DescorerSubsystem(hardwareMap, telemetry);

        Follower follower = Constants.create(hardwareMap);
        BlueDoubleDescorePath autoPaths = new BlueDoubleDescorePath();

        // Initialize Odometry with starting pose from Blue Flower Shoot Park path
        Pose2D autoStartPose = new Pose2D(DistanceUnit.INCH, autoPaths.start.x(), autoPaths.start.y(), AngleUnit.RADIANS, autoPaths.start.heading());
        Odometry odometry = new Odometry(hardwareMap, telemetry, autoStartPose);
        AprilTagVisionSubsystem vision = new AprilTagVisionSubsystem(hardwareMap, telemetry, odometry);

        // Configure Blue Alliance vision target group
        vision.setActiveAlliance(AprilTagTargetGroup.Alliance.BLUE);

        ShooterLookupTable lookupTable = new ShooterLookupTable();

        // Auto Aim Command for Autonomous (uses vision when target detected, Pinpoint Odometry subsystem otherwise)
        AutoAimAndShootCommand autoAimCommand = new AutoAimAndShootCommand(
                shooter, drive, indexer, intake, vision, odometry, gamepad1, lookupTable
        );

        AutoShooterRampUpCommand rampUpShooterCommand = new AutoShooterRampUpCommand(shooter);


        // Set starting pose from Blue 2 Shoot Park paths
        follower.localizer.setPose(autoPaths.start);

        // Chain Path 1 -> Path 2 -> 15s Wait -> 5s Auto-Shoot -> Path 3 (Park)
        Command autoRoutine = new SequentialCommandGroup(
                new ParallelDeadlineGroup(new WaitCommand(4.0), autoAimCommand),
                new FollowPathCommand(drive, follower, autoPaths.descore1p1()),
                new AutoDescorerMinCommand(descorer),
                new WaitCommand(0.5),
                new AutoRunIntakeCommand(intake, indexer),
                new ParallelDeadlineGroup(new WaitCommand(2), new SequentialCommandGroup(new FollowPathCommand(drive, follower, autoPaths.descore1Extract().with(Constants.foresightConfig.maxPathSpeed.at(0.4))), new WaitCommand(2))),
                new FollowPathCommand(drive, follower, autoPaths.descore1Back()),
                rampUpShooterCommand,
                new AutoDescorerMaxCommand(descorer),
                new AutoStopIntakeCommand(intake, indexer),
                new FollowPathCommand(drive, follower, autoPaths.shootPrep1()),
                new FollowPathCommand(drive, follower, autoPaths.shootPrep2()),
                rampUpShooterCommand,
                new FollowPathCommand(drive, follower, autoPaths.shootPrep3()),
                new ParallelDeadlineGroup(new WaitCommand(4.0), autoAimCommand),
                new FollowPathCommand(drive, follower, autoPaths.descore2p1()),
                new AutoDescorerMinCommand(descorer),
                new WaitCommand(0.5),
                new AutoRunIntakeCommand(intake, indexer),
                new ParallelDeadlineGroup(new WaitCommand(2), new SequentialCommandGroup(new FollowPathCommand(drive, follower, autoPaths.descore2Extract().with(Constants.foresightConfig.maxPathSpeed.at(0.4))), new WaitCommand(2))),
                new FollowPathCommand(drive, follower, autoPaths.descore2Back()),
                rampUpShooterCommand,
                new AutoDescorerMaxCommand(descorer),
                new AutoStopIntakeCommand(intake, indexer),
                new FollowPathCommand(drive, follower, autoPaths.shootPrep2p1()),
                new ParallelDeadlineGroup(new WaitCommand(4.0), autoAimCommand),
                new FollowPathCommand(drive, follower, autoPaths.park())
        );

        // Continuously update localizer while waiting for start button
        while (!isStarted() && !isStopRequested()) {
            follower.localizer.update();
            telemetry.addData("Status", "Initialized Blue Double Descore Auto");
            telemetry.addData("X", "%4.2f", follower.pose().x());
            telemetry.addData("Y", "%4.2f", follower.pose().y());
            telemetry.addData("Heading Deg", "%4.2f", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }

        CommandScheduler.getInstance().schedule(autoRoutine);

        while (opModeIsActive()) {
            CommandScheduler.getInstance().run();
            org.firstinspires.ftc.teamcode.util.PoseStorage.currentPose = follower.pose();
            telemetry.addData("Follower Mode", follower.mode());
            telemetry.addData("Is Following", follower.following());
            telemetry.addData("X", "%4.2f", follower.pose().x());
            telemetry.addData("Y", "%4.2f", follower.pose().y());
            telemetry.addData("Heading Deg", "%4.2f", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }

        vision.stopVision();
    }
}
