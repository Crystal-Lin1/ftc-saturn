package tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Two Motor Shooter Test", group = "Test")
public class TwoMotorShooterTest extends LinearOpMode {

    private static final double TICKS_PER_REV = 28.0;

    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private double targetRPM = 3000.0;

    @Override
    public void runOpMode() {
        shooter1 = hardwareMap.get(DcMotorEx.class, "flywheel");
        shooter2 = hardwareMap.get(DcMotorEx.class, "flywheel2");

        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(DcMotorSimple.Direction.REVERSE);

        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        boolean lastA = false;

        telemetry.addLine("Ready. Press Start to test the two-motor shooter.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !lastDpadUp) {
                targetRPM = Math.min(6000.0, targetRPM + 100.0);
            }
            if (gamepad1.dpad_down && !lastDpadDown) {
                targetRPM = Math.max(0.0, targetRPM - 100.0);
            }
            if (gamepad1.a && !lastA) {
                targetRPM = targetRPM == 3000.0 ? 0.0 : 3000.0;
            }

            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;
            lastA = gamepad1.a;

            double targetTicksPerSecond = targetRPM * TICKS_PER_REV / 60.0;
            shooter1.setVelocity(targetTicksPerSecond);
            shooter2.setVelocity(targetTicksPerSecond);

            double shooter1RPM = shooter1.getVelocity() * 60.0 / TICKS_PER_REV;
            double shooter2RPM = shooter2.getVelocity() * 60.0 / TICKS_PER_REV;

            telemetry.addData("Target RPM", "%.0f", targetRPM);
            telemetry.addData("Shooter 1 RPM", "%.0f", shooter1RPM);
            telemetry.addData("Shooter 2 RPM", "%.0f", shooter2RPM);
            telemetry.addLine("A = on/off at 3000 RPM");
            telemetry.addLine("D-pad Up/Down = +/- 100 RPM");
            telemetry.update();
        }

        shooter1.setVelocity(0.0);
        shooter2.setVelocity(0.0);
        shooter1.setPower(0.0);
        shooter2.setPower(0.0);
    }
}
