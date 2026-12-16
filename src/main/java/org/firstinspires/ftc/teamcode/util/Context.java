package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.ElapsedTime;
import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;
import dev.frozenmilk.dairy.cachinghardware.CachingServo;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryBackend;
import dev.nextftc.telemetry.ftc.DriverStationBackend;
import dev.nextftc.telemetry.ftc.FtcTelemetry;
import dev.nullftc.profiler.Profiler;
import dev.nullftc.profiler.entry.BasicProfilerEntryFactory;
import dev.nullftc.profiler.exporter.CSVProfilerExporter;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

@Config("Settings")
public final class Context implements AutoCloseable {
    public static boolean usePhoton = false;
    public static boolean liveTelemetryServer = true;
    public static boolean driverStationTelemetry = true;
    public static boolean logTelemetryToFile = true;

    public final HardwareMap hardwareMap;
    public final ElapsedTime loopTimer;
    private final VoltageSensor voltageSensor;
    private double cachedVoltage;
    private long lastVoltageReadTime;
    public final Profiler profiler;
    private final TelemetryBackend dashboardBackend;

    public Context(OpMode opMode, ElapsedTime loopTimer) {
        hardwareMap = opMode.hardwareMap;
        this.loopTimer = loopTimer;
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        cachedVoltage = voltageSensor.getVoltage();
        lastVoltageReadTime = System.nanoTime();

        dashboardBackend = new DriverStationBackend(FtcDashboard.getInstance().getTelemetry());

        Telemetry.getRegistry().register(dashboardBackend);

        FtcTelemetry.getConfig().liveServer = liveTelemetryServer;
        FtcTelemetry.getConfig().driverStation = driverStationTelemetry;
        FtcTelemetry.getConfig().logToFile = logTelemetryToFile;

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

    public synchronized double getVoltage() {
        long now = System.currentTimeMillis();
        if (now - lastVoltageReadTime >= 5000) {
            cachedVoltage = voltageSensor.getVoltage();
            lastVoltageReadTime = now;
        }
        return cachedVoltage;
    }

    public PwmControl pwmControl(String name) {
        return hardwareMap.get(PwmControl.class, name);
    }

    public DcMotorEx motor(String name) {
        return new CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, name));
    }

    @Override
    public void close() {
        Thread exportThread = new Thread(() -> {
            try {
                profiler.export();
                profiler.shutdown();
            } catch (Exception e) {
                e.printStackTrace();
            } finally {
                Telemetry.getRegistry().unregister(dashboardBackend);
            }
        });

        exportThread.setDaemon(true);
        exportThread.start();
    }
}
