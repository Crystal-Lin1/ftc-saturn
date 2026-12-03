package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.MecanumTeleOp;

public class Constants {
    // Same motor names and directions as MecanumTeleOp. Re-run the Mecanum Tuner to confirm.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("Fl");
        c.frontRightName.set("Fr");
        c.backLeftName.set("Bl");
        c.backRightName.set("Br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    // Pod offsets and directions come from MecanumTeleOp so there is one place to edit them.
    // Run the Pinpoint Tuner and put its results there (it reports offsets in inches; x25.4 for mm).
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(MecanumTeleOp.X_POD_OFFSET_MM);
        c.yPodOffset.set(MecanumTeleOp.Y_POD_OFFSET_MM);
        c.xPodDirection.set(MecanumTeleOp.X_POD_REVERSED
                ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(MecanumTeleOp.Y_POD_REVERSED
                ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.MM);
    });

    public static Follower create(HardwareMap h) {
        // TODO: needs the ForesightConfig produced by the Foresight Tuner:
        // return new Follower(new PinpointLocalizer(h, localizerConfig),
        //         new Mecanum(h, drivetrainConfig), new Foresight(foresightConfig));
        return null;
    }
}
