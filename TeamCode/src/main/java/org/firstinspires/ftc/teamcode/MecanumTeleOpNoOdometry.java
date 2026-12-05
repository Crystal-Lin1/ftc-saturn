package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Mecanum TeleOp (No Odometry)")
public class MecanumTeleOpNoOdometry extends LinearOpMode {

    private static final String FL = "Fl";
    private static final String FR = "Fr";
    private static final String BL = "Bl";
    private static final String BR = "Br";
    private static final String INTAKE = "intake";
    private static final String FLYWHEEL = "flywheel";

    private static final double TICKS_PER_REV = 28.0;
    private static final double RPM_READY_TOLERANCE = 50.0;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, FL);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, FR);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, BL);
        DcMotor backRight = hardwareMap.get(DcMotor.class, BR);
        DcMotor intake = hardwareMap.get(DcMotor.class, INTAKE);

        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL);

        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0.0);

        double targetRPM = 3000.0;
        boolean flywheelOn = false;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;

        telemetry.addLine("Ready. Hold Y=Flywheel ON, release to stop; A=Flywheel full power.");
        telemetry.update();

        waitForStart();

        flywheelOn = false;
        flywheel.setPower(0.0);

        while (opModeIsActive()) {
            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;

            double fl = drive + strafe + turn;
            double fr = drive - strafe - turn;
            double bl = drive - strafe + turn;
            double br = drive + strafe - turn;

            double maxPower = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br))));
            frontLeft.setPower(fl / maxPower);
            frontRight.setPower(fr / maxPower);
            backLeft.setPower(bl / maxPower);
            backRight.setPower(br / maxPower);

            // Hold Y to run the flywheel; releasing it stops the flywheel.
            flywheelOn = gamepad1.y;

            // Adjust target RPM
            if (gamepad1.dpad_up && !lastDpadUp) targetRPM += 100.0;
            if (gamepad1.dpad_down && !lastDpadDown) {
                targetRPM = Math.max(0.0, targetRPM - 100.0);
            }
            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;

            if (gamepad1.a) {
                flywheel.setPower(1.0);
            } else if (flywheelOn && targetRPM > 0.0) {
                flywheel.setVelocity(targetRPM * TICKS_PER_REV / 60.0);
            } else {
                flywheel.setVelocity(0.0);
                flywheel.setPower(0.0);
            }

            double currentRPM = flywheel.getVelocity() * 60.0 / TICKS_PER_REV;

            // Intake controls
            double intakePower = 0.0;
            if (gamepad1.right_trigger > 0.2) intakePower = -gamepad1.right_trigger;
            if (gamepad1.left_trigger > 0.2) intakePower = gamepad1.left_trigger;
            if (gamepad1.x) intakePower = 1.0;

            intake.setPower(intakePower);

            boolean flywheelActive = flywheelOn || gamepad1.a;
            boolean atSpeed = flywheelActive && targetRPM > 0.0
                    && Math.abs(currentRPM - targetRPM) <= RPM_READY_TOLERANCE;

            telemetry.addData("Intake Power", "%.2f", intakePower);
            telemetry.addData("Flywheel (Hold Y, A=FULL)", gamepad1.a ? "FULL POWER" : flywheelOn ? "ON" : "OFF");
            telemetry.addData("Target / Current RPM", "%.0f / %.0f", targetRPM, currentRPM);
            telemetry.addData("Shooter ready", atSpeed ? "YES" : "no");
            telemetry.update();
        }

        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
        intake.setPower(0.0);
        flywheel.setVelocity(0.0);
        flywheel.setPower(0.0);
    }
}