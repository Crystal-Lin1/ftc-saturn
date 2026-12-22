package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@Autonomous(name = "Blue Forward Auto", preselectTeleOp = "MecanumTeleOp")
public class BlueMecanumAuto extends LinearOpMode {

    public static double DRIVE_POWER = 0.25;
    public static double DRIVE_DURATION_S = 1.5;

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

        telemetry.addLine("Blue forward-only auto");
        telemetry.addData("Power / duration", "%.2f / %.1f s",
                DRIVE_POWER, DRIVE_DURATION_S);
        telemetry.update();

        try {
            waitForStart();
            if (!opModeIsActive()) return;

            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.seconds() < DRIVE_DURATION_S) {
                for (DcMotor motor : motors) motor.setPower(DRIVE_POWER);
                telemetry.addData("Driving forward", "%.1f / %.1f s",
                        timer.seconds(), DRIVE_DURATION_S);
                telemetry.update();
                idle();
            }
        } finally {
            for (DcMotor motor : motors) motor.setPower(0.0);
        }
    }
}
