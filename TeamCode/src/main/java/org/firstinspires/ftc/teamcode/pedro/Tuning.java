package org.firstinspires.ftc.teamcode.pedro;


import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
<<<<<<< Updated upstream
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;
=======
import org.firstinspires.ftc.teamcode.pedro.procedures.TwoWheelTuner;
>>>>>>> Stashed changes

public class Tuning {
    // Tuners go here. Run them in this order: Mecanum, Pinpoint, Foresight, then Tests.
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }
<<<<<<< Updated upstream

    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                h -> new PinpointLocalizer(h, Constants.localizerConfig),
                h -> new Mecanum(h, Constants.drivetrainConfig));
    }

    // Localization, odometry and driving tests. Path-following tests need the Foresight
    // algorithm (third argument) once the Foresight Tuner has produced its config.
    @Tuner
    public static Procedure tests() {
        return new Tests(
                h -> new Mecanum(h, Constants.drivetrainConfig),
                h -> new PinpointLocalizer(h, Constants.localizerConfig),
                null);
=======
    @Tuner
    public static Procedure twoWheelTuner() {
        return new TwoWheelTuner();
>>>>>>> Stashed changes
    }
}
