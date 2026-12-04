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
import org.firstinspires.ftc.teamcode.commands.Auto.WaitForTipCommand;
import org.firstinspires.ftc.teamcode.commands.TeleOp.AutoAimAndShootCommand;
import org.firstinspires.ftc.teamcode.framework.Command;
import org.firstinspires.ftc.teamcode.framework.CommandScheduler;
import org.firstinspires.ftc.teamcode.framework.ParallelDeadlineGroup;
import org.firstinspires.ftc.teamcode.framework.SequentialCommandGroup;
import org.firstinspires.ftc.teamcode.framework.WaitCommand;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.nationals_paths.RedTripleTipPrimaryPath;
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
 * Autonomous OpMode for Red Triple Tip Primary Auto.
 */
@Autonomous(name="Red Triple Tip Primary Auto", group="Red Alliance")
@SuppressWarnings("unused")
public class RedTripleTipPrimaryAuto extends LinearOpMode {

    @Override
    public void runOpMode() {
        CommandScheduler.getInstance().reset();

        DriveSubsystem drive = new DriveSubsystem(hardwareMap, telemetry);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap, telemetry);
        IndexerSubsystem indexer = new IndexerSubsystem(hardwareMap, telemetry);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, telemetry);
        DescorerSubsystem descorer = new DescorerSubsystem(hardwareMap, telemetry);

        Follower follower = Constants.create(hardwareMap);
        RedTripleTipPrimaryPath autoPaths = new RedTripleTipPrimaryPath();

        // Initialize Odometry with starting pose from Red Triple Tip Primary path
        Pose2D autoStartPose = new Pose2D(DistanceUnit.INCH, autoPaths.start.x(), autoPaths.start.y(), AngleUnit.RADIANS, autoPaths.start.heading());
        Odometry odometry = new Odometry(hardwareMap, telemetry, autoStartPose);
        AprilTagVisionSubsystem vision = new AprilTagVisionSubsystem(hardwareMap, telemetry, odometry);

        // Configure Red Alliance vision target group
        vision.setActiveAlliance(AprilTagTargetGroup.Alliance.RED);

        ShooterLookupTable lookupTable = new ShooterLookupTable();

        // Auto Aim Command for Autonomous
        AutoAimAndShootCommand autoAimCommand = new AutoAimAndShootCommand(
                shooter, drive, indexer, intake, vision, odometry, gamepad1, lookupTable
        );

        AutoShooterRampUpCommand rampUpShooterCommand = new AutoShooterRampUpCommand(shooter);

        // Set starting pose
        follower.localizer.setPose(autoPaths.start);

        Command autoRoutine = new SequentialCommandGroup(
                rampUpShooterCommand,
                new ParallelDeadlineGroup(new WaitCommand(4.0), autoAimCommand),
                new FollowPathCommand(drive, follower, autoPaths.garden1()),
                new FollowPathCommand(drive, follower, autoPaths.garden2()),
                new AutoDescorerMinCommand(descorer),
                new WaitCommand(0.5),
                new AutoRunIntakeCommand(intake, indexer),
                new ParallelDeadlineGroup(new WaitCommand(3), new SequentialCommandGroup(new FollowPathCommand(drive, follower, autoPaths.gardenExtract().with(Constants.foresightConfig.maxPathSpeed.at(0.4))), new WaitCommand(2))),
                new FollowPathCommand(drive, follower, autoPaths.gardenBack()),
                new AutoDescorerMaxCommand(descorer),
                new AutoStopIntakeCommand(intake, indexer),
                new FollowPathCommand(drive, follower, autoPaths.shoot1p1()),
                rampUpShooterCommand,
                new FollowPathCommand(drive, follower, autoPaths.shoot1p2()),
                new WaitForTipCommand(vision),
                new ParallelDeadlineGroup(new WaitCommand(4.0), autoAimCommand),
                new FollowPathCommand(drive, follower, autoPaths.flower1()),
                new AutoDescorerMinCommand(descorer),
                new WaitCommand(0.5),
                new AutoRunIntakeCommand(intake, indexer),
                new ParallelDeadlineGroup(new WaitCommand(2), new SequentialCommandGroup(new FollowPathCommand(drive, follower, autoPaths.flowerExtract().with(Constants.foresightConfig.maxPathSpeed.at(0.4))), new WaitCommand(2))),
                new FollowPathCommand(drive, follower, autoPaths.flowerBack()),
                rampUpShooterCommand,
                new AutoDescorerMaxCommand(descorer),
                new AutoStopIntakeCommand(intake, indexer),
                new FollowPathCommand(drive, follower, autoPaths.shooter2p1()),
                new ParallelDeadlineGroup(new WaitCommand(4.0), autoAimCommand),
                new FollowPathCommand(drive, follower, autoPaths.park1()),
                new FollowPathCommand(drive, follower, autoPaths.park2())
        );

        while (!isStarted() && !isStopRequested()) {
            follower.localizer.update();
            telemetry.addData("Status", "Initialized Red Triple Tip Primary Auto");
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
