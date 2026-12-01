package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.framework.SubsystemBase;

/**
 * Subsystem encapsulating the intake motor mechanism.
 */
@SuppressWarnings("unused")
public class IntakeSubsystem extends SubsystemBase {
    private static final double DEFAULT_INTAKE_POWER = 1.0;

    private final Telemetry telemetry;
    private final DcMotor intakeMotor;

    public IntakeSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        super();
        this.telemetry = telemetry;
        intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
    }

    @Override
    public void periodic() {
        telemetry.addData("Intake Power", "%4.2f", intakeMotor.getPower());
    }

    /** Runs intake motor at default forward power (1.0). */
    public void runIntake() {
        runIntake(DEFAULT_INTAKE_POWER);
    }

    /** Runs intake motor at specified power level. */
    public void runIntake(double power) {
        intakeMotor.setPower(power);
    }

    /** Runs intake motor in reverse at specified power magnitude. */
    public void reverseIntake(double power) {
        intakeMotor.setPower(-Math.abs(power));
    }

    /** Runs intake motor in reverse at default full power (1.0). */
    public void reverseIntake() {
        reverseIntake(DEFAULT_INTAKE_POWER);
    }

    /** Stops intake motor. */
    public void stopIntake() {
        intakeMotor.setPower(0.0);
    }
}
