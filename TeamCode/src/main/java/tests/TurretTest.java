package tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Bring-up test for the turret alone. Start with the turret facing straight forward.
 *
 * Step 1 (MANUAL, default): push the left stick right/left. Check that the angle reads positive
 *   when it turns counterclockwise. If it's backwards, change Turret.DIRECTION or swap the sign.
 * Step 2: rotate it by hand 90 deg and check getAngle() reads ~90. If not, fix TICKS_PER_RAD.
 * Step 3 (ANGLE mode, press A): D-pad up = 0 deg, left = +90, right = -90, down = 180 (clamped
 *   to the limits). Watch for overshoot or jitter and tune kP, kD, kS.
 */
@TeleOp(name = "Turret Test", group = "Test")
public class TurretTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Turret turret = new Turret(hardwareMap, "turret"); // name must match your configuration
        boolean angleMode = false;

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.a) angleMode = true;
            if (gamepad1.b) angleMode = false;

            if (angleMode) {
                if (gamepad1.dpad_up)    turret.setTarget(0);
                if (gamepad1.dpad_left)  turret.setTarget(Math.toRadians(90));
                if (gamepad1.dpad_right) turret.setTarget(Math.toRadians(-90));
                if (gamepad1.dpad_down)  turret.setTarget(Math.toRadians(180));
                turret.update();
            } else {
                turret.manual(-gamepad1.left_stick_x * 0.3); // slow while testing
            }

            telemetry.addData("Mode (A=angle, B=manual)", angleMode ? "ANGLE" : "MANUAL");
            telemetry.addData("Ticks", turret.getTicks());
            telemetry.addData("Angle (deg)", "%.1f", Math.toDegrees(turret.getAngle()));
            telemetry.addData("Target (deg)", "%.1f", Math.toDegrees(turret.getTarget()));
            telemetry.addData("At target", turret.atTarget());
            telemetry.update();
        }
        turret.stop();
    }
}