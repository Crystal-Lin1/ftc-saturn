package org.firstinspires.ftc.teamcode;

import android.graphics.Color;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Mecanum TeleOp (No Odometry)")
public class MecanumTeleOpNoOdometry extends LinearOpMode {

    private static final String FL = "Fl";
    private static final String FR = "Fr";
    private static final String BL = "Bl";
    private static final String BR = "Br";
    private static final String INTAKE = "intake";
    private static final String FLYWHEEL = "flywheel";
    private static final String COLOR = "color_sensor";
    private static final double TICKS_PER_REV = 28.0;
    private static final double RPM_READY_TOLERANCE = 50.0;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, FL);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, FR);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, BL);
        DcMotor backRight = hardwareMap.get(DcMotor.class, BR);
        DcMotor intake = hardwareMap.get(DcMotor.class, INTAKE);
        CRServo transferServo = hardwareMap.get(CRServo.class, "transfer_servo");
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL);
        NormalizedColorSensor sensor = hardwareMap.get(NormalizedColorSensor.class, COLOR);

        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        sensor.setGain(2);
        if (sensor instanceof SwitchableLight) {
            ((SwitchableLight) sensor).enableLight(true);
        }

        double targetRPM = 3000.0;
        boolean flywheelOn = false;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;

        telemetry.addLine("Ready. No odometry or Pinpoint required.");
        telemetry.addLine("Gamepad 1: sticks = drive; A/B = shooter; D-pad = RPM; triggers = intake + transfer servo");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;

            double fl = drive + strafe + turn;
            double fr = drive - strafe - turn;
            double bl = drive - strafe + turn;
            double br = drive + strafe - turn;
            double maxPower = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br))));
            frontLeft.setPower(fl / maxPower);
            frontRight.setPower(fr / maxPower);
            backLeft.setPower(bl / maxPower);
            backRight.setPower(br / maxPower);

            if (gamepad1.a) flywheelOn = true;
            if (gamepad1.b) flywheelOn = false;
            if (gamepad1.dpad_up && !lastDpadUp) targetRPM += 100.0;
            if (gamepad1.dpad_down && !lastDpadDown) {
                targetRPM = Math.max(0.0, targetRPM - 100.0);
            }
            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;

            if (flywheelOn && targetRPM > 0.0) {
                flywheel.setVelocity(targetRPM * TICKS_PER_REV / 60.0);
            } else {
                flywheel.setPower(0.0);
            }
            double currentRPM = flywheel.getVelocity() * 60.0 / TICKS_PER_REV;

            NormalizedRGBA colors = sensor.getNormalizedColors();
            float brightest = Math.max(colors.red, Math.max(colors.green, colors.blue));
            float[] hsv = new float[3];
            if (brightest > 0.0f) {
                Color.RGBToHSV((int) (255 * colors.red / brightest),
                        (int) (255 * colors.green / brightest),
                        (int) (255 * colors.blue / brightest), hsv);
            }
            double distanceCm = sensor instanceof DistanceSensor
                    ? ((DistanceSensor) sensor).getDistance(DistanceUnit.CM) : -1.0;
            String detected = classify(hsv[0], hsv[1], distanceCm);
            double intakePower = 0.0;
            if (gamepad1.right_trigger > 0.1) intakePower = -gamepad1.right_trigger;
            if (gamepad1.left_trigger > 0.1) intakePower = gamepad1.left_trigger;
            if (gamepad1.x) intakePower = 1.0;
            intake.setPower(intakePower);
            transferServo.setPower(intakePower);

            boolean atSpeed = flywheelOn && targetRPM > 0.0
                    && Math.abs(currentRPM - targetRPM) <= RPM_READY_TOLERANCE;
            telemetry.addData("Detected", detected);
            telemetry.addData("Distance (cm)", "%.1f", distanceCm);
            telemetry.addData("Intake power", "%.2f", intakePower);
            telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF");
            telemetry.addData("Target / Current RPM", "%.0f / %.0f", targetRPM, currentRPM);
            telemetry.addData("Shooter ready", atSpeed ? "YES" : "no");
            telemetry.addLine("Gamepad 1: A = shooter on, B = off, D-pad = RPM +/- 100");
            telemetry.addLine("Gamepad 1: X = shoot/feed; right trigger = intake + transfer servo backward, left = forward");
            telemetry.update();
        }

        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
        intake.setPower(0.0);
        transferServo.setPower(0.0);
        flywheel.setPower(0.0);
    }

    private String classify(float hue, float saturation, double distanceCm) {
        if (distanceCm < 0.5 || distanceCm > 4.5) return "Out of range";
        if (saturation < 0.4f) return "Unknown";
        if (hue >= 160 && hue <= 230) return "Blue Nectar";
        if (hue < 50 || hue > 335) return "Red Nectar";
        if (hue >= 90 && hue <= 130) return "Yellow Pollen";
        return "Unknown";
    }
}
