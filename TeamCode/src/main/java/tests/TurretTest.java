package tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Bring-up test for the turret alone. Start with the turret facing straight forward.
 *
 * Step 1 (MANUAL, default): push the left stick right/left. Check that the angle reads positive
 *   when it turns counterclockwise. If it is backwards, change MOTOR_DIRECTION.
 * Step 2: rotate it by hand 90 deg and check getAngle() reads ~90. If not, fix TICKS_PER_RAD.
 * Step 3 (ANGLE mode, press A): D-pad up = 0 deg, left = +90, right = -90, down = 180 (clamped
 *   to the limits). Watch for overshoot or jitter and tune kP, kD, kS.
 */
@TeleOp(name = "Turret Test", group = "Test")
public class TurretTest extends LinearOpMode {

    private static final double TICKS_PER_REV = 28.0;
    private static final double TICKS_PER_RAD = TICKS_PER_REV / (2.0 * Math.PI);
    private static final double KP = 0.015;
    private static final double KD = 0.001;
    private static final double KS = 0.05;
    private static final double AT_TARGET_TOLERANCE_RAD = Math.toRadians(3.0);
    private static final double MAX_MANUAL_POWER = 0.3;

    @Override
    public void runOpMode() {
        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        boolean angleMode = false;
        boolean lastA = false;
        boolean lastB = false;
        double targetAngle = 0.0;
        double lastError = 0.0;
        ElapsedTime loopTimer = new ElapsedTime();
        loopTimer.reset();

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.a && !lastA) {
                angleMode = true;
                targetAngle = getCurrentAngle(turret);
            }
            if (gamepad1.b && !lastB) angleMode = false;
            lastA = gamepad1.a;
            lastB = gamepad1.b;

            double power;

            if (angleMode) {
                if (gamepad1.dpad_up) targetAngle = Math.toRadians(0.0);
                if (gamepad1.dpad_left) targetAngle = Math.toRadians(90.0);
                if (gamepad1.dpad_right) targetAngle = Math.toRadians(-90.0);
                if (gamepad1.dpad_down) targetAngle = Math.toRadians(180.0);

                double currentAngle = getCurrentAngle(turret);
                double error = targetAngle - currentAngle;
                double dt = loopTimer.seconds();
                loopTimer.reset();
                double derivative = dt > 0.0 ? (error - lastError) / dt : 0.0;
                lastError = error;

                power = KP * error + KD * -derivative;
                if (Math.abs(error) > AT_TARGET_TOLERANCE_RAD) {
                    power += Math.copySign(KS, power);
                } else {
                    power = 0.0;
                }
                power = Math.max(-1.0, Math.min(1.0, power));
            } else {
                power = -gamepad1.left_stick_x * MAX_MANUAL_POWER;
                lastError = 0.0;
            }
            turret.setPower(power);

            double currentAngle = getCurrentAngle(turret);
            double errorRad = targetAngle - currentAngle;
            telemetry.addData("Mode (A=angle, B=manual)", angleMode ? "ANGLE" : "MANUAL");
            telemetry.addData("Ticks", turret.getCurrentPosition());
            telemetry.addData("Angle (deg)", "%.1f", Math.toDegrees(currentAngle));
            telemetry.addData("Target (deg)", "%.1f", Math.toDegrees(targetAngle));
            telemetry.addData("Error (deg)", "%.1f", Math.toDegrees(errorRad));
            telemetry.addData("Power", "%.2f", power);
            telemetry.addData("At target", angleMode
                    && Math.abs(errorRad) <= AT_TARGET_TOLERANCE_RAD);
            telemetry.update();
        }
        turret.setPower(0.0);
    }

    private double getCurrentAngle(DcMotorEx turret) {
        return turret.getCurrentPosition() / TICKS_PER_RAD;
    }
}