package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "IntakeTest")
public class IntakeTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) {
                intake.setPower(0.8);
            } else if (gamepad1.b) {
                intake.setPower(-0.8);
            } else {
                intake.setPower(0);
            }

            telemetry.addData("Intake Power", intake.getPower());
            telemetry.update();
        }
    }
}