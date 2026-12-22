package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Mecanum TeleOp (No Odometry)")
public class MecanumTeleOpNoOdometry extends LinearOpMode {

    // Drivetrain motor names
    private static final String FL = "Fl";
    private static final String FR = "Fr";
    private static final String BL = "Bl";
    private static final String BR = "Br";

    // Intake motor name
    private static final String INTAKE = "intake";

    @Override
    public void runOpMode() {
        // Initialize drivetrain motors
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, FL);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, FR);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, BL);
        DcMotor backRight = hardwareMap.get(DcMotor.class, BR);

        // Initialize intake motor
        DcMotor intake = hardwareMap.get(DcMotor.class, INTAKE);

        // All drivetrain motors run in their normal (FORWARD) direction by default

        // Uncomment the line below if your intake spins backward:
        // intake.setDirection(DcMotor.Direction.REVERSE);

        // Set Brake behavior for drivetrain and intake
        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight, intake}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("Ready. Check controller mapping.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Mecanum Drive Math
            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            double fl = drive + strafe + turn;
            double fr = drive - strafe - turn;
            double bl = drive - strafe + turn;
            double br = drive + strafe - turn;

            double maxPower = Math.max(1.0, Math.max(
                    Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br))
            ));

            frontLeft.setPower(fl / maxPower);
            frontRight.setPower(fr / maxPower);
            backLeft.setPower(bl / maxPower);
            backRight.setPower(br / maxPower);

            // Single-Motor Intake (Left Trigger = Intake, Right Trigger = Outtake)
            double intakePower = 0.0;
            if (gamepad1.left_trigger > 0.1) {
                intakePower = 1.0;
            } else if (gamepad1.right_trigger > 0.1) {
                intakePower = -1.0;
            }

            intake.setPower(intakePower);

            telemetry.addData("Intake Power", "%.2f", intakePower);
            telemetry.update();
        }

        // Stop all motors when OpMode ends
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
        intake.setPower(0.0);
    }
}