package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Dual Intake Button Test", group = "Test")
public class DualIntakeTest extends LinearOpMode {

    private DcMotor intakeLeft;
    private DcMotor intakeRight;

    @Override
    public void runOpMode() {
        intakeLeft = hardwareMap.get(DcMotor.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotor.class, "intakeRight");

        intakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Reverse one side so both spin inward together
        intakeLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeRight.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addLine("Ready. Hold A to Intake, Hold B to Outtake.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double power = 0.0;

            if (gamepad1.a) {
                power = 1.0;   // 100% Intake
            } else if (gamepad1.b) {
                power = -1.0;  // 100% Outtake
            }

            intakeLeft.setPower(power);
            intakeRight.setPower(power);

            telemetry.addData("Status", power > 0 ? "INTAKING" : (power < 0 ? "OUTTAKING" : "STOPPED"));
            telemetry.addData("Power", power);
            telemetry.update();
        }
    }
}