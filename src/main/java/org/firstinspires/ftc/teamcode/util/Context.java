package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;
import dev.frozenmilk.dairy.cachinghardware.CachingServo;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryBackend;
import dev.nextftc.telemetry.ftc.DriverStationBackend;
import dev.nullftc.profiler.Profiler;
import dev.nullftc.profiler.entry.BasicProfilerEntryFactory;
import dev.nullftc.profiler.exporter.CSVProfilerExporter;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

@Config("Settings")
public final class Context implements AutoCloseable {
    public final HardwareMap hardwareMap;
    public final ElapsedTime loopTimer;
    public final VoltageSensor voltageSensor;
    private final TelemetryBackend dashboardBackend;
    public final Profiler profiler;

    public Context(OpMode opMode, ElapsedTime loopTimer) {
        hardwareMap = opMode.hardwareMap;
        this.loopTimer = loopTimer;
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        dashboardBackend = new DriverStationBackend(FtcDashboard.getInstance().getTelemetry());

        Telemetry.getRegistry().register(dashboardBackend);

        File profileFolder = new File(AppUtil.FIRST_FOLDER, "profileLogs");
        if (!profileFolder.exists()) profileFolder.mkdirs();
        long timestamp = System.currentTimeMillis();
        File profileFile = new File(profileFolder, "profiler-" + timestamp + ".csv");

        profiler = Profiler.builder()
                .factory(new BasicProfilerEntryFactory())
                .exporter(new CSVProfilerExporter(profileFile))
                .debugLog(true)
                .build();
    }

    public Servo servo(String name) {
        return new CachingServo(hardwareMap.get(Servo.class, name));
    }

    public DcMotorEx motor(String name) {
        return new CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, name));
    }

    @Override
    public void close() {
        Telemetry.getRegistry().unregister(dashboardBackend);
        Thread exportThread = new Thread(() -> {
            try {
                profiler.export();
                profiler.shutdown();
            } catch (Exception e) {
                e.printStackTrace();
            }
        });

        exportThread.setDaemon(true);
        exportThread.start();
    }
}