
package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;

import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryTable;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.util.Context;
import org.firstinspires.ftc.teamcode.util.Profiler;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

import static com.pedropathing.ivy.commands.Commands.infinite;

@Config
public class TipDetector {
    public static final int FRAMES_TO_COLLECT = 5;
    public static final int MIN_FRAMES = 3;
    public static final int REQUIRED_TIPPED_FRAMES = 2;
    public static final long DETECTION_TIMEOUT_MS = 1000;
    public static final int MINIMUM_PERCENTAGE_FOUND = 50;

    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;
    private final Profiler profiler;
    private final TelemetryTable table = Telemetry.table("TipDetector");

    private boolean isRed;
    private boolean detectionRequested;
    private boolean detectionComplete;
    private boolean processorEnabled;

    private int framesProcessed;
    private int tippedFrames;

    private long detectionDeadline;

    private Boolean result;

    public TipDetector(Context context) {
        profiler = context.profiler;

        aprilTag = new AprilTagProcessor.Builder()
                .setLensIntrinsics(544.2876017217492, 543.8059217350639, 332.20336755183894, 248.65289514406953)
                .build();

        aprilTag.setDecimation(3);

        visionPortal = new VisionPortal.Builder()
                .setCameraResolution(new Size(1280, 800)) // maybe lower this, try 630, 480
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .setCamera(context.hardwareMap.get(
                        WebcamName.class, "AprilTagWebcam"))
                .addProcessor(aprilTag)
                .build();

        visionPortal.setProcessorEnabled(aprilTag, false);

        setManualExposure(2, 150); // may not work if not streaming?
    }

    public void enableDetection(boolean isRed) {
        if (detectionRequested || processorEnabled) return;

        this.isRed = isRed;
        detectionRequested = true;
        detectionComplete = false;
        result = null;

        framesProcessed = 0;
        tippedFrames = 0;

        detectionDeadline = System.nanoTime()
                + TimeUnit.MILLISECONDS.toNanos(DETECTION_TIMEOUT_MS);

        visionPortal.setProcessorEnabled(aprilTag, true);
        processorEnabled = true;
    }

    public void disableDetection() {
        if (processorEnabled) {
            visionPortal.setProcessorEnabled(aprilTag, false);
            processorEnabled = false;
        }

        detectionRequested = false;
    }

    public boolean isDetectionComplete() {
        return detectionComplete;
    }

    public Boolean getResult() {
        return result;
    }

    public boolean isProcessing() {
        return detectionRequested && !detectionComplete;
    }

    public void processDetection() {
        if (!detectionRequested || detectionComplete) return;

        if (System.nanoTime() >= detectionDeadline) {
            finishDetection();
            return;
        }

        List<AprilTagDetection> detections = aprilTag.getFreshDetections();
        if (detections == null) return;

        framesProcessed++;

        boolean tippedThisFrame = false;

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) continue;

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null || cluster.percentClusterFound < MINIMUM_PERCENTAGE_FOUND) continue;

            String name = cluster.metadata.name;

            // Math.abs(cluster.ftcPose.roll) < 90 is up
            if ((isRed && name.startsWith("R")) || (!isRed && name.startsWith("B"))) {
                tippedThisFrame = true;
                break;
            }
        }

        if (tippedThisFrame) tippedFrames++;

        if (framesProcessed >= FRAMES_TO_COLLECT) finishDetection();
    }

    public Command periodic() {
        return infinite(() -> {
            profiler.start("TipDetector");

            processDetection();

            table.log("Processor Enabled", processorEnabled);
            table.log("Detection Requested", detectionRequested);
            table.log("Detection Complete", detectionComplete);
            table.log("Frames Processed", framesProcessed);
            table.log("Tipped Frames", tippedFrames);
            table.log("Result", result);

            profiler.end("TipDetector");
        });
    }

    private void finishDetection() {
        if (framesProcessed >= MIN_FRAMES) {
            result = tippedFrames >= REQUIRED_TIPPED_FRAMES;
        } else {
            result = null;
        }

        detectionComplete = true;
        detectionRequested = false;

        visionPortal.setProcessorEnabled(aprilTag, false);
        processorEnabled = false;
    }

    private void setManualExposure(int exposureMs, int gain) {
        ExposureControl exposureControl =
                visionPortal.getCameraControl(ExposureControl.class);

        if (exposureControl != null) {
            exposureControl.setMode(ExposureControl.Mode.Manual);
            exposureControl.setExposure(
                    exposureMs, TimeUnit.MILLISECONDS);
        }

        GainControl gainControl =
                visionPortal.getCameraControl(GainControl.class);

        if (gainControl != null) {
            gainControl.setGain(gain);
        }
    }

    public void stop() {
        disableDetection();
        visionPortal.close();
    }
}
