package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Motor Test", group = "Test")
public class MotorTest extends LinearOpMode {

    private DcMotorEx fr;
    private DcMotorEx fl;
    private DcMotorEx br;
    private DcMotorEx bl;



    @Override
    public void runOpMode() {
        // 1. Match this name ("test_motor") to your Robot Configuration on the Driver Hub
        fr = hardwareMap.get(DcMotorEx.class, "fr");
        fl = hardwareMap.get(DcMotorEx.class, "fl");
        br = hardwareMap.get(DcMotorEx.class, "br");
        bl = hardwareMap.get(DcMotorEx.class, "bl");

        // 2. Set direction (change to REVERSE if positive power spins the wrong way)
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        fl.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);
        bl.setDirection(DcMotorSimple.Direction.FORWARD);



        telemetry.addData("Status", "Initialized. Press Start.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double power = 0.0;

            // Left stick Y controls variable speed (-1.0 to 1.0)
            if (Math.abs(gamepad1.left_stick_y) > 0.05) {
                power = -gamepad1.left_stick_y;
            }
            // Quick fixed-power buttons for RPM / consistency checks
            else if (gamepad1.a) {
                power = 0.25;
            } else if (gamepad1.b) {
                power = 0.50;
            } else if (gamepad1.y) {
                power = 1.00;
            } else if (gamepad1.x) {
                power = -0.50;
            }



            fl.setPower(power);
            fr.setPower(power);
            bl.setPower(power);
            br.setPower(power);


        }
    }
}
