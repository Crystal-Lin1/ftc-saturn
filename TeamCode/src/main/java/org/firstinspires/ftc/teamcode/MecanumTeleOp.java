package org.firstinspires.ftc.teamcode;

import android.graphics.Color;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "MecanumTeleOp")
public class MecanumTeleOp extends LinearOpMode {

    // ---- Verify these against Configure Robot ----
    private static final String FL = "Fl";
    private static final String FR = "Fr";
    private static final String BL = "Bl";
    private static final String BR = "Br";
    private static final String INTAKE = "intake";
    private static final String FLYWHEEL = "flywheel";
    private static final String COLOR = "color_sensor";

    private static final double TICKS_PER_REV = 28.0;

    private DcMotor frontLeft, frontRight, backLeft, backRight, intake;
    private DcMotorEx flywheel;
    private NormalizedColorSensor sensor;

    private double targetRPM = 3000.0;
    private boolean flywheelOn = false;

    @Override
    public void runOpMode() {
        // Drive
        frontLeft = hardwareMap.get(DcMotor.class, FL);
        frontRight = hardwareMap.get(DcMotor.class, FR);
        backLeft = hardwareMap.get(DcMotor.class, BL);
        backRight = hardwareMap.get(DcMotor.class, BR);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Intake
        intake = hardwareMap.get(DcMotor.class, INTAKE);

        // Flywheel
        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Color sensor
        sensor = hardwareMap.get(NormalizedColorSensor.class, COLOR);
        sensor.setGain(2);
        if (sensor instanceof SwitchableLight) {
            ((SwitchableLight) sensor).enableLight(true);
        }

        boolean lastUp = false, lastDown = false;

        telemetry.addLine("Ready");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // ===== DRIVE (gamepad1 sticks) =====
            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            double fl = drive + strafe + turn;
            double fr = drive - strafe - turn;
            double bl = drive - strafe + turn;
            double br = drive + strafe - turn;

            double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br)));
            if (max > 1.0) { fl /= max; fr /= max; bl /= max; br /= max; }

            frontLeft.setPower(fl);
            frontRight.setPower(fr);
            backLeft.setPower(bl);
            backRight.setPower(br);

            // ===== FLYWHEEL (gamepad2) =====
            if (gamepad2.dpad_up && !lastUp) targetRPM += 100.0;
            if (gamepad2.dpad_down && !lastDown) targetRPM = Math.max(0.0, targetRPM - 100.0);
            lastUp = gamepad2.dpad_up;
            lastDown = gamepad2.dpad_down;

            if (gamepad2.a) flywheelOn = true;
            if (gamepad2.b) flywheelOn = false;

            if (flywheelOn) {
                flywheel.setVelocity(targetRPM * TICKS_PER_REV / 60.0);
            } else {
                flywheel.setPower(0);
            }
            double currentRPM = flywheel.getVelocity() * 60.0 / TICKS_PER_REV;

            // ===== COLOR SENSOR AND AUTOMATIC INTAKE =====
            NormalizedRGBA c = sensor.getNormalizedColors();
            float maxC = Math.max(c.red, Math.max(c.green, c.blue));
            float[] hsv = new float[3];
            if (maxC > 0) {
                Color.RGBToHSV((int) (255 * c.red / maxC),
                        (int) (255 * c.green / maxC),
                        (int) (255 * c.blue / maxC), hsv);
            }
            double dist = (sensor instanceof DistanceSensor)
                    ? ((DistanceSensor) sensor).getDistance(DistanceUnit.CM) : -1;

            String detected = classify(hsv[0], hsv[1], dist);
            boolean ballDetected = detected.equals("Blue Nectar")
                    || detected.equals("Red Nectar")
                    || detected.equals("Yellow Pollen");
            intake.setPower(ballDetected ? 0.8 : 0);

            telemetry.addData("Detected", detected);
            telemetry.addData("Intake", ballDetected ? "RUNNING" : "STOPPED");
            telemetry.addData("Dist (cm)", "%.1f", dist);
            telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF");
            telemetry.addData("Target / Current RPM", "%.0f / %.0f", targetRPM, currentRPM);
            telemetry.update();
        }

        flywheel.setPower(0);
        intake.setPower(0);
    }


    // Copied unchanged from your ColorSensor test
    private String classify(float hue, float sat, double distCm) {
        if (distCm < 0.5 || distCm > 4.5) return "Out of range";
        if (sat < 0.4f) return "Unknown";
        if (hue >= 160 && hue <= 230) return "Blue Nectar";
        if (hue < 50 || hue > 335)    return "Red Nectar";
        if (hue >= 90 && hue <= 130)  return "Yellow Pollen";
        return "Unknown";
    }
}