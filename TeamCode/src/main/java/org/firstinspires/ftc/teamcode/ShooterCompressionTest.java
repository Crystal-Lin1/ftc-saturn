package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Shooter Compression Test", group = "Test")
public class ShooterCompressionTest extends LinearOpMode {

    // Adjust to match your motor's encoder ticks per revolution (e.g., 28 for bare goBILDA/REV HD Hex)
    private static final double TICKS_PER_REV = 28.0;
    private static final double RPM_TOLERANCE = 50.0;

    private DcMotorEx flywheel;
    private double targetRPM = 3000.0;
    private double minRPMDuringShot = 99999.0;
    private double recoveryTimeMs = 0.0;

    private boolean isRecovering = false;
    private ElapsedTime recoveryTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Optional: Tune PIDF coefficients for faster recovery under high compression
        // flywheel.setVelocityPIDFCoefficients(p, i, d, f);

        boolean lastDpadUp = false;
        boolean lastDpadDown = false;

        telemetry.addLine("Ready. Press START to spin up flywheel.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Adjust target RPM with D-pad (100 RPM increments)
            if (gamepad1.dpad_up && !lastDpadUp) {
                targetRPM += 100.0;
                minRPMDuringShot = targetRPM;
            }
            if (gamepad1.dpad_down && !lastDpadDown) {
                targetRPM = Math.max(0.0, targetRPM - 100.0);
                minRPMDuringShot = targetRPM;
            }
            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;

            // Reset shot metrics with X button
            if (gamepad1.x) {
                minRPMDuringShot = targetRPM;
                recoveryTimeMs = 0.0;
                isRecovering = false;
            }

            // Convert RPM to encoder ticks per second
            double targetTicksPerSec = (targetRPM * TICKS_PER_REV) / 60.0;
            flywheel.setVelocity(targetTicksPerSec);

            // Read current velocity and convert to RPM
            double currentTicksPerSec = flywheel.getVelocity();
            double currentRPM = (currentTicksPerSec * 60.0) / TICKS_PER_REV;

            // Track RPM drop and recovery time when a game piece passes through
            if (targetRPM > 0 && currentRPM < (targetRPM - RPM_TOLERANCE)) {
                if (!isRecovering) {
                    isRecovering = true;
                    recoveryTimer.reset();
                }
                if (currentRPM < minRPMDuringShot) {
                    minRPMDuringShot = currentRPM;
                }
            } else if (isRecovering && currentRPM >= (targetRPM - RPM_TOLERANCE)) {
                recoveryTimeMs = recoveryTimer.milliseconds();
                isRecovering = false;
            }

            double rpmDrop = Math.max(0.0, targetRPM - minRPMDuringShot);

            // Output diagnostic metrics to Driver Station
            telemetry.addData("Target RPM", "%.0f", targetRPM);
            telemetry.addData("Current RPM", "%.0f", currentRPM);
            telemetry.addData("Last Shot RPM Drop", "%.0f", rpmDrop);
            telemetry.addData("Recovery Time (ms)", "%.0f", recoveryTimeMs);
            telemetry.addData("Motor Current (A)", "%.2f", flywheel.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS));
            telemetry.addLine("\nControls: D-Pad Up/Down = +/- 100 RPM | X = Reset Metrics");
            telemetry.update();
        }
    }
}