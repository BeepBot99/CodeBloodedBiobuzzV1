package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.opmodes.RobotOpMode;

import static org.firstinspires.ftc.teamcode.control.LockController.angleWrap;
import static org.firstinspires.ftc.teamcode.subsystems.Drivetrain.*;

@Utility(name = "Drive Heading Tuner")
@Config("Drive Heading Tuner")
public class DriveHeadingTunerPID extends RobotOpMode {
    public static boolean on = false;
    public static double target = 0;
    public static boolean waveEnabled = false;
    public static boolean sineWave = false;
    public static double wavePeriod = 1;
    public static double waveHigh = 90;
    public static double waveLow = 0;
    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void init() {
        super.init();
        turret.setStartingAngle(0);
        corbicula.up();
    }

    @Override
    public void loop() {
        Controller controller = Controller.sum(
                Controller.proportional(() -> headingP),
                Controller.derivative(() -> headingD)
                .plus(staticDeadZoneFeedforward(() -> headingS, () -> headingDeadZone))
        );
        wrapLoop(() -> {
            if (on) {
                if (waveEnabled) {
                    if (sineWave) {
                        target = waveLow + (waveHigh - waveLow) / 2 * (Math.sin(2 * Math.PI * timer.seconds() / wavePeriod) + 1);
                    } else {
                        if (timer.seconds() > wavePeriod / 2) {
                            timer.reset();
                            target = target == waveLow ? waveHigh : waveLow;
                        }
                    }
                }
            }
            double error = Math.toDegrees(angleWrap(Math.toRadians(target) - drivetrain.follower.pose().heading()));
            Telemetry.log("targetHeading", target);
            Telemetry.log("error", error);
            drivetrain.follower.drivetrain.drive(new DrivePowers(0,0, controller.calculate(target, error)), true);
        });
    }
}