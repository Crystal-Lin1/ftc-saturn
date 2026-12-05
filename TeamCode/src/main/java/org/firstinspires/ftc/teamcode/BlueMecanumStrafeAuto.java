package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@Autonomous(name = "Blue Strafe Auto", preselectTeleOp = "MecanumTeleOp")
public class BlueMecanumStrafeAuto extends LinearOpMode {

    public static double DRIVE_POWER = 0.25;
    public static double FORWARD_DURATION_S = 3.0;
    public static double STRAFE_DURATION_S = 2.0;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotor[] motors = {
                hardwareMap.get(DcMotor.class, MecanumTeleOp.FL),
                hardwareMap.get(DcMotor.class, MecanumTeleOp.FR),
                hardwareMap.get(DcMotor.class, MecanumTeleOp.BL),
                hardwareMap.get(DcMotor.class, MecanumTeleOp.BR)
        };

        for (DcMotor motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setPower(0.0);
        }
        motors[1].setDirection(DcMotor.Direction.REVERSE);
        motors[3].setDirection(DcMotor.Direction.REVERSE);

        telemetry.addLine("Blue strafe auto");
        telemetry.addData("Forward / strafe durations", "%.1f / %.1f s",
                FORWARD_DURATION_S, STRAFE_DURATION_S);
        telemetry.update();

        try {
            waitForStart();
            if (!opModeIsActive()) return;

            driveFor(motors, DRIVE_POWER, 0.0, FORWARD_DURATION_S, "Forward");
            driveFor(motors, 0.0, DRIVE_POWER, STRAFE_DURATION_S, "Strafe right");
            driveFor(motors, DRIVE_POWER, 0.0, FORWARD_DURATION_S, "Forward");
            driveFor(motors, 0.0, -DRIVE_POWER, STRAFE_DURATION_S, "Strafe left");
        } finally {
            for (DcMotor motor : motors) motor.setPower(0.0);
        }
    }

    private void driveFor(DcMotor[] motors, double drive, double strafe,
                          double durationSeconds, String movement) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < durationSeconds) {
            double fl = drive + strafe;
            double fr = drive - strafe;
            double bl = drive + strafe;
            double br = drive - strafe;
            double maxPower = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br))));
            motors[0].setPower(fl / maxPower);
            motors[1].setPower(fr / maxPower);
            motors[2].setPower(bl / maxPower);
            motors[3].setPower(br / maxPower);
            telemetry.addData(movement, "%.1f / %.1f s", timer.seconds(), durationSeconds);
            telemetry.update();
            idle();
        }
        for (DcMotor motor : motors) motor.setPower(0.0);
    }
}
