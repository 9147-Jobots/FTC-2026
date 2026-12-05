package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.commands.TeleOp.AutoAimAndShootCommand;
import org.firstinspires.ftc.teamcode.commands.TeleOp.ShooterRampUpCommand;
import org.firstinspires.ftc.teamcode.commands.TeleOp.TeleOpDescorerCommand;
import org.firstinspires.ftc.teamcode.commands.TeleOp.TeleOpDriveCommand;
import org.firstinspires.ftc.teamcode.commands.TeleOp.TeleOpRunIndexerCommand;
import org.firstinspires.ftc.teamcode.commands.TeleOp.TeleOpRunIntakeCommand;
import org.firstinspires.ftc.teamcode.framework.CommandScheduler;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagVisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.DescorerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.util.ShooterLookupTable;
import org.firstinspires.ftc.teamcode.vision.AprilTagTargetGroup;
import org.firstinspires.ftc.teamcode.vision.VisionTargetResult;

@TeleOp(name="Red Main TeleOp", group="Red Alliance")
@SuppressWarnings({"unused", "ReassignedVariable"})
public class RedMainTeleOp extends LinearOpMode {
    private final ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {
        // Enable auto bulk caching on all REV LynxModules for optimized loop latency
        org.firstinspires.ftc.teamcode.util.LynxUtil.enableAutoBulkCaching(hardwareMap);

        // Reset scheduler state for this run
        CommandScheduler.getInstance().reset();

        // Subsystems Initialization (passes Red alliance default start tile pose: 11.53", 9.04", 90°)
        Pose2D redDefaultPose = new Pose2D(DistanceUnit.INCH, 11.53, 9.04, AngleUnit.DEGREES, 90.0);
        Odometry odometry = new Odometry(hardwareMap, telemetry, redDefaultPose);
        DriveSubsystem drive = new DriveSubsystem(hardwareMap, telemetry);
        drive.setExternalHeadingSupplier(() -> odometry.getPose().getHeading(AngleUnit.RADIANS));
        drive.setFieldCentricHeading(0.0);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, telemetry);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap, telemetry);
        IndexerSubsystem indexer = new IndexerSubsystem(hardwareMap, telemetry);
        AprilTagVisionSubsystem vision = new AprilTagVisionSubsystem(hardwareMap, telemetry, odometry);
        DescorerSubsystem descorer = new DescorerSubsystem(hardwareMap, telemetry);

        // Pre-configure Red Alliance target tracking
        vision.setActiveAlliance(AprilTagTargetGroup.Alliance.RED);

        ShooterLookupTable lookupTable = new ShooterLookupTable();

        // Default Commands
        drive.setDefaultCommand(new TeleOpDriveCommand(drive, gamepad1));
        intake.setDefaultCommand(new TeleOpRunIntakeCommand(intake, gamepad1));
        indexer.setDefaultCommand(new TeleOpRunIndexerCommand(indexer, gamepad1));
        descorer.setDefaultCommand(new TeleOpDescorerCommand(descorer, gamepad1));

        AutoAimAndShootCommand autoAimCommand = new AutoAimAndShootCommand(
                shooter, drive, indexer, intake, vision, odometry, gamepad1, lookupTable
        );
        ShooterRampUpCommand shooterRampUpCommand = new ShooterRampUpCommand(
                shooter, vision, odometry, lookupTable
        );

        // Pre-match initialization loop
        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Status", "Red Main TeleOp Initialized - Press START when ready");
            telemetry.addData("Alliance", "%s Alliance", vision.getActiveAlliance());
            telemetry.addData("Auto-Aim Control", "Hold Gamepad 1 Right Trigger to Auto-Aim & Shoot");
            telemetry.addData("Shooter Pre-Spin", "Hold Gamepad 1 Right Bumper to Pre-Spin Shooter");
            telemetry.addData("Intake Controls", "Hold Left Trigger (Forward), Hold Button Y (Reverse 50%)");
            telemetry.addData("Odometry Reset", "Press Gamepad 1 D-Pad UP to reset odometry (9.2\", 132.3\", 0°)");
            telemetry.update();

            sleep(20);
        }

        runtime.reset();

        boolean autoAimActive = false;
        boolean shooterRampUpActive = false;
        boolean lastXPressed = false;
        boolean lastDpadUpPressed = false;

        // Run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            // Activate Auto-Aim while Right Trigger is held (overrides shooter ramp-up)
            boolean triggerPressed = gamepad1.right_trigger > 0.2;
            if (triggerPressed && !autoAimActive) {
                if (shooterRampUpActive) {
                    CommandScheduler.getInstance().cancel(shooterRampUpCommand);
                    shooterRampUpActive = false;
                }
                CommandScheduler.getInstance().schedule(autoAimCommand);
                autoAimActive = true;
            } else if (!triggerPressed && autoAimActive) {
                CommandScheduler.getInstance().cancel(autoAimCommand);
                autoAimActive = false;
            }

            // Dynamic Shooter Pre-spin while Right Bumper is held (only when Auto-Aim trigger is NOT held)
            boolean rightBumperPressed = gamepad1.right_bumper && !triggerPressed;
            if (rightBumperPressed && !shooterRampUpActive) {
                CommandScheduler.getInstance().schedule(shooterRampUpCommand);
                shooterRampUpActive = true;
            } else if (!rightBumperPressed && shooterRampUpActive) {
                CommandScheduler.getInstance().cancel(shooterRampUpCommand);
                shooterRampUpActive = false;
            }

            // Reset IMU driver heading orientation on rising edge of Gamepad 1 X button
            // Note: Does NOT reset odometry field position so odometry backup aiming remains accurate
            boolean xPressed = gamepad1.x;
            if (xPressed && !lastXPressed) {
                drive.resetHeading();
            }
            lastXPressed = xPressed;

            // Reset Odometry position to Red set pose (9.2", 132.3", 0°) on rising edge of Gamepad 1 D-Pad UP
            boolean dpadUpPressed = gamepad1.dpad_up;
            if (dpadUpPressed && !lastDpadUpPressed) {
                odometry.resetPoseTo(9.2, 132.3, 0.0);
            }
            lastDpadUpPressed = dpadUpPressed;

            // One simple call automatically runs all active subsystems and scheduled commands
            CommandScheduler.getInstance().run();

            VisionTargetResult targetResult = vision.getProjectedTargetResult();
            telemetry.addData("Status", "Run Time: " + runtime);
            telemetry.addData("Auto Aim Active", autoAimActive);
            telemetry.addData("Shooter Pre-Spin Active", shooterRampUpActive);
            if (autoAimActive && targetResult.isTargetDetected()) {
                telemetry.addData("Target Group", targetResult.getGroup());
                telemetry.addData("Target Dist (M)", "%4.2f", targetResult.getDistanceMeters());
                telemetry.addData("Yaw Error (Deg)", "%4.1f°", targetResult.getYawDegrees());
            }

            telemetry.update();
        }

        // Clean up vision portal when OpMode ends
        vision.stopVision();
    }
}
