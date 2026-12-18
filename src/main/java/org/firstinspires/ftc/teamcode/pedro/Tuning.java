package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.SOTMTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

public class Tuning {
    @Tuner(name = "Pinpoint Tuner")
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    @Tuner(name = "Foresight Tuner")
    public static Procedure foresightTuner() {
        return new ForesightTuner(h -> new PinpointLocalizer(h, Constants.localizerConfig), h -> new Mecanum(h, Constants.drivetrainConfig));
    }

    @Tuner(name = "Tests")
    public static Procedure tests() {
        return new Tests(h -> new Follower(new PinpointLocalizer(h, Constants.localizerConfig), new Mecanum(h, Constants.drivetrainConfig), new Foresight(Constants.foresightConfig)));
    }

    @Tuner(name = "SOTM Tuner")
    public static Procedure sotm() {
        return new SOTMTuner(h -> new PinpointLocalizer(h, Constants.localizerConfig), h -> new Mecanum(h, Constants.drivetrainConfig));
    }
}
