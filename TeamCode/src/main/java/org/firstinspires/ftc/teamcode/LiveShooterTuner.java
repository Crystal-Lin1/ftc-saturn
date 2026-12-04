package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Live Shooter & Hood Tuner", group = "Test")
public class LiveShooterTuner extends LinearOpMode {

    private Servo hoodServo;
    private DcMotor shooterMotor;

    private double hoodPos = 0.50;
    private double shooterPower = 0.80;
    private boolean shooterOn = false;

    // Button edge-detection flags
    private boolean lastUp = false, lastDown = false;
    private boolean lastRight = false, lastLeft = false;
    private boolean lastRB = false, lastLB = false;
    private boolean lastY = false;

    @Override
    public void runOpMode() {
        hoodServo = hardwareMap.get(Servo.class, "hood_servo");
        shooterMotor = hardwareMap.get(DcMotor.class, "shooter_motor");

        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        // Change to RUN_WITHOUT_ENCODER if you do not have an encoder wire plugged into this motor
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        hoodServo.setPosition(hoodPos);

        telemetry.addLine("D-Pad Up/Down: Hood +/- 0.05 | Left/Right: Hood +/- 0.01");
        telemetry.addLine("LB / RB: Shooter Power -/+ 0.05");
        telemetry.addLine("Y Button: Toggle Shooter ON/OFF");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // --- Hood Compression Controls ---
            if (gamepad1.dpad_up && !lastUp)       hoodPos += 0.05;
            if (gamepad1.dpad_down && !lastDown)   hoodPos -= 0.05;
            if (gamepad1.dpad_right && !lastRight) hoodPos += 0.01;
            if (gamepad1.dpad_left && !lastLeft)   hoodPos -= 0.01;
            if (gamepad1.a)                        hoodPos = 0.50;

            // --- Shooter Power Controls ---
            if (gamepad1.right_bumper && !lastRB)  shooterPower += 0.05;
            if (gamepad1.left_bumper && !lastLB)   shooterPower -= 0.05;
            if (gamepad1.y && !lastY)              shooterOn = !shooterOn;

            // Save previous button states
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastRight = gamepad1.dpad_right;
            lastLeft = gamepad1.dpad_left;
            lastRB = gamepad1.right_bumper;
            lastLB = gamepad1.left_bumper;
            lastY = gamepad1.y;

            // Clip values to safe ranges
            hoodPos = Range.clip(hoodPos, 0.0, 1.0);
            shooterPower = Range.clip(shooterPower, 0.0, 1.0);

            hoodServo.setPosition(hoodPos);
            shooterMotor.setPower(shooterOn ? shooterPower : 0.0);

            telemetry.addData("Hood Position", "%.2f", hoodPos);
            telemetry.addData("Shooter State", shooterOn ? "RUNNING" : "OFF");
            telemetry.addData("Target Power", "%.2f", shooterPower);
            telemetry.update();
        }

        shooterMotor.setPower(0.0);
    }
}