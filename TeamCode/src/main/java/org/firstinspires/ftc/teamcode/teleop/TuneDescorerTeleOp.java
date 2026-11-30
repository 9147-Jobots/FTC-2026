package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.framework.CommandScheduler;
import org.firstinspires.ftc.teamcode.subsystems.DescorerSubsystem;
import org.firstinspires.ftc.teamcode.util.LynxUtil;

import java.util.Locale;

/**
 * Dedicated Calibration OpMode for Descorer Mechanism.
 * Controls:
 * - D-Pad UP / DOWN: Increments / Decrements descorer angle (+/- 2.5 degrees)
 * - Left / Right Bumpers: Fine adjustment (+/- 1.0 degree)
 * - Y / X Buttons: Set descorer to Max Position (180.0°) / Min Position (75.0°)
 * - Initial State: Descorer starts initialized at Max Angle (180.0°)
 */
@TeleOp(name = "Tune Descorer TeleOp", group = "Tuning")
@SuppressWarnings("unused")
public class TuneDescorerTeleOp extends LinearOpMode {

    private final ElapsedTime runtime = new ElapsedTime();

    private static final double STEP_LARGE_DEGREES = 2.5;
    private static final double STEP_FINE_DEGREES = 1.0;

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastLeftBumper = false;
    private boolean lastRightBumper = false;
    private boolean lastY = false;
    private boolean lastX = false;

    @Override
    public void runOpMode() {
        // Enable auto bulk caching on all REV LynxModules for optimized loop latency
        LynxUtil.enableAutoBulkCaching(hardwareMap);

        CommandScheduler.getInstance().reset();

        DescorerSubsystem descorer = new DescorerSubsystem(hardwareMap, telemetry);

        // Explicitly initialize descorer to maximum position (180°)
        descorer.setDescorerMax();

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Status", "Tune Descorer TeleOp Initialized - Press START when ready");
            telemetry.addData("Initial State", "Descorer set to Max Angle (180.0°)");
            telemetry.addData("Controls Help", "D-Pad Up/Down=+/-2.5°, Bumpers=+/-1.0°, Y=Max(180°), X=Min(75°)");
            telemetry.addData("Current Angle", "%4.1f°", descorer.getDescorerAngleDegrees());
            telemetry.update();

            sleep(20);
        }

        runtime.reset();

        while (opModeIsActive()) {
            // 1. D-Pad UP / DOWN: Coarse Angle Adjust (+/- 2.5°)
            if (gamepad1.dpad_up && !lastDpadUp) {
                descorer.adjustDescorerAngleDegrees(STEP_LARGE_DEGREES);
            }
            lastDpadUp = gamepad1.dpad_up;

            if (gamepad1.dpad_down && !lastDpadDown) {
                descorer.adjustDescorerAngleDegrees(-STEP_LARGE_DEGREES);
            }
            lastDpadDown = gamepad1.dpad_down;

            // 2. Left / Right Bumpers: Fine Angle Adjust (+/- 1.0°)
            if (gamepad1.right_bumper && !lastRightBumper) {
                descorer.adjustDescorerAngleDegrees(STEP_FINE_DEGREES);
            }
            lastRightBumper = gamepad1.right_bumper;

            if (gamepad1.left_bumper && !lastLeftBumper) {
                descorer.adjustDescorerAngleDegrees(-STEP_FINE_DEGREES);
            }
            lastLeftBumper = gamepad1.left_bumper;

            // 3. Quick Preset Buttons
            if (gamepad1.y && !lastY) {
                descorer.setDescorerMax();
            }
            lastY = gamepad1.y;

            if (gamepad1.x && !lastX) {
                descorer.setDescorerMin();
            }
            lastX = gamepad1.x;

            // Run command scheduler periodic routines
            CommandScheduler.getInstance().run();

            // 4. Calibration Dashboard Telemetry
            double currentAngle = descorer.getDescorerAngleDegrees();
            double currentPosition = descorer.getDescorerPosition();

            telemetry.addLine("=== DESCORER CALIBRATION DASHBOARD ===");
            telemetry.addData("Run Time", "%4.1f s", runtime.seconds());
            telemetry.addData("Current Descorer Angle", "%4.1f°", currentAngle);
            telemetry.addData("Current Servo Position (0-1)", "%4.3f", currentPosition);

            telemetry.addLine("--- COPY-PASTE FOR DescorerSubsystem.java ---");
            telemetry.addLine(String.format(Locale.US, "public static final double DESCORER_ANGLE_DEGREES = %.1f;", currentAngle));
            telemetry.addLine(String.format(Locale.US, "public static final double DESCORER_POSITION = %.3f;", currentPosition));

            telemetry.update();
        }
    }
}
