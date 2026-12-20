package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.photon.PhotonCore;
import dev.anygeneric.blazeftc.BlazeDummyPlug;
import dev.anygeneric.blazeftc.BlazeFTC;
import dev.anygeneric.blazeftc_pedro.Pedro3SingleDataLocalizer;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.ftc.FtcTelemetry;
import dev.nullftc.profiler.Profiler;
import org.firstinspires.ftc.teamcode.control.ShootingController;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.util.Context;

import java.util.List;

import static com.pedropathing.ivy.Scheduler.schedule;
import static org.firstinspires.ftc.teamcode.util.Context.useBlaze;
import static org.firstinspires.ftc.teamcode.util.Context.usePhoton;

public abstract class RobotOpMode extends OpMode {
    protected final ElapsedTime loopTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    protected Context context;
    protected Drivetrain drivetrain;
    protected Intake intake;
    protected Flywheel flywheel;
    protected Corbicula corbicula;
    protected Sensors sensors;
    protected Turret turret;
    protected ShootingController shootingController;
    protected TipDetector tipDetector;
    private List<LynxModule> hubs;
    protected Profiler profiler;
    protected boolean isAuto = true;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);

        if (useBlaze) {
            BlazeDummyPlug.initializeBlazeFTC(hardwareMap);
            BlazeDummyPlug.engageMotorAccel(hardwareMap);
        }
        else if (usePhoton) {
            PhotonCore.CONTROL_HUB.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            PhotonCore.EXPANSION_HUB.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            PhotonCore.experimental.setMaximumParallelCommands(8); // Can be adjusted based on user preference - but raising this number further can cause issues
            PhotonCore.enable();
        }
        else {
            hubs.forEach(hub -> hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL));
        }

        context = new Context(this, loopTimer);
        profiler = context.profiler;
        profiler.start("Init");

        Scheduler.reset();
        drivetrain = new Drivetrain(context);
        intake = new Intake(context);
        flywheel = new Flywheel(context);
        corbicula = new Corbicula(context);
        sensors = new Sensors(context);
        turret = new Turret(context);
        shootingController = new ShootingController(context, turret, flywheel);
        if (isAuto) {
            tipDetector = new TipDetector(context);
            schedule(tipDetector.periodic());
        }

        if (useBlaze) {
            ElapsedTime pedroTimer = new ElapsedTime();
            Pedro3SingleDataLocalizer.setup(drivetrain.follower, () -> {
                Telemetry.log("Pedro/Loop/Time (ms)", pedroTimer.milliseconds());
                pedroTimer.reset();
                drivetrain.follower.update();
            }); // not thread safe
        }

        schedule(
                drivetrain.periodic(),
                intake.periodic(),
                flywheel.periodic(),
                corbicula.periodic(),
                sensors.periodic(),
                turret.periodic()
        );
        profiler.end("Init");
    }

    @Override
    public void start() {
        if (useBlaze) { BlazeFTC.run(0); }
    }

    @Override
    public void init_loop() {
        Telemetry.log("Robot/Loop/Time (ms)", loopTimer.milliseconds());
        loopTimer.reset();

        if (isAuto) Scheduler.execute();
        FtcTelemetry.update();
    }

    protected final void wrapLoop(Runnable runnable) {
        profiler.start("Loop");
        profiler.start("Pre Loop");
        Telemetry.log("Robot/Loop/Time (ms)", loopTimer.milliseconds());
        loopTimer.reset();
        if (usePhoton) {
            PhotonCore.CONTROL_HUB.clearBulkCache();
            PhotonCore.EXPANSION_HUB.clearBulkCache();
        } else hubs.forEach(LynxModule::clearBulkCache);

        profiler.end("Pre loop");

        profiler.start("Main Loop");
        runnable.run();
        profiler.end("Main Loop");

        profiler.start("Scheduler Run");
        Scheduler.execute();
        profiler.end("Scheduler Run");
        profiler.start("Telemetry Update");
        FtcTelemetry.update();
        profiler.end("Telemetry Update");
        profiler.end("Loop");
    }

    @Override
    public void loop() {
        wrapLoop(() -> {});
    }

    @Override
    public void stop() {
        if (isAuto) tipDetector.stop();
        context.close();
        if (useBlaze) { BlazeDummyPlug.closeBlazeFTC(); }
    }
}
