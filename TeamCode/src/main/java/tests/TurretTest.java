package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Dual Motor Shooter (Tuned RPM)", group = "Linear Opmode")
public class TurretTest extends LinearOpMode {

    private DcMotorEx leftShooter;
    private DcMotorEx rightShooter;

    // Set your target RPM (6000 is max theoretical for a 1:1 bare motor)
    private final double TARGET_RPM = 5200.0;
    private final double TICKS_PER_REV = 28.0;
    private final double TARGET_TICKS_PER_SEC = (TARGET_RPM / 60.0) * TICKS_PER_REV;

    // Tuned PIDF values for high-speed flywheels (higher F pushes closer to max voltage)
    private final double P = 10.0;
    private final double I = 0.0;
    private final double D = 0.0;
    private final double F = 13.5;

    @Override
    public void runOpMode() {
        leftShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");
        rightShooter = hardwareMap.get(DcMotorEx.class, "right_shooter");

        leftShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        rightShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        leftShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Apply custom PIDF coefficients so the hub doesn't artificially cap top speed
        leftShooter.setVelocityPIDFCoefficients(P, I, D, F);
        rightShooter.setVelocityPIDFCoefficients(P, I, D, F);

        telemetry.addData("Status", "Initialized (Tuned RPM)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.right_trigger > 0.1) {
                leftShooter.setVelocity(TARGET_TICKS_PER_SEC);
                rightShooter.setVelocity(TARGET_TICKS_PER_SEC);
            } else {
                leftShooter.setVelocity(0);
                rightShooter.setVelocity(0);
            }

            double leftActualRPM = (leftShooter.getVelocity() / TICKS_PER_REV) * 60.0;
            double rightActualRPM = (rightShooter.getVelocity() / TICKS_PER_REV) * 60.0;

            telemetry.addData("Left Actual RPM", "%.0f", leftActualRPM);
            telemetry.addData("Right Actual RPM", "%.0f", rightActualRPM);
            telemetry.update();
        }
    }
}



