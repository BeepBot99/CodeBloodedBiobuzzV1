package org.firstinspires.ftc.teamcode.util;

import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;


public class Profiler {
    private static final Logger LOGGER = LoggerFactory.getLogger("FTCProfiler");

    private final File file;
    private final long originNanos = System.nanoTime();
    private final Map<String, Long> activeTimers = new HashMap<>();
    private final List<Sample> samples = new ArrayList<>();

    private static final class Sample {
        final String key;
        final long endNanos;
        final double durationMs;

        Sample(String key, long endNanos, double durationMs) {
            this.key = key;
            this.endNanos = endNanos;
            this.durationMs = durationMs;
        }
    }

    public Profiler(File file) {
        this.file = file;
    }

    public synchronized void start(String type) {
        activeTimers.put(type, System.nanoTime());
    }

    public synchronized void end(String type) {
        long now = System.nanoTime();
        Long start = activeTimers.remove(type);
        if (start == null) {
            LOGGER.warn("end() called for '{}' with no start()", type);
            return;
        }
        String key = "/Profiler/" + type.replaceAll("[,\"\\r\\n]", "_") + " (ms)";
        samples.add(new Sample(key, now - originNanos, (now - start) / 1e6));
    }

    public synchronized File export() {
        Set<String> keys = new LinkedHashSet<>();
        TreeMap<Long, List<Sample>> rows = new TreeMap<>();
        rows.put(0L, new ArrayList<>());
        for (Sample s : samples) {
            keys.add(s.key);
            rows.computeIfAbsent(s.endNanos, t -> new ArrayList<>()).add(s);
        }

        File parent = file.getAbsoluteFile().getParentFile();
        if (!parent.exists() && !parent.mkdirs()) {
            LOGGER.error("Could not create {}", parent);
        }

        try (Writer out = new BufferedWriter(new OutputStreamWriter(
                new FileOutputStream(file), StandardCharsets.UTF_8))) {
            out.write("Timestamp");
            for (String key : keys) out.write("," + key);
            out.write("\n");

            Map<String, Double> latest = new HashMap<>();
            for (Map.Entry<Long, List<Sample>> row : rows.entrySet()) {
                for (Sample s : row.getValue()) latest.put(s.key, s.durationMs);
                out.write(Double.toString(row.getKey() / 1e9));
                for (String key : keys) out.write("," + latest.get(key));
                out.write("\n");
            }
        } catch (IOException e) {
            LOGGER.error("Profiler export failed: {}", file, e);
        }
        return file;
    }

    public void shutdown() {
        activeTimers.clear();
    }
}