package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryTable;

import java.util.ArrayList;
import java.util.List;

@Config
@Utility(name = "Auto Flywheel SysId Tuner")
@Disabled
public class FlywheelSysIdTuner extends OpMode {

    public static double START_POWER = 0.1;
    public static double END_POWER = 1.0;
    public static double POWER_STEP = 0.1;

    // Settling: wait at least MIN, stop waiting once stable, give up at MAX
    public static double MIN_SETTLE_TIME_SECONDS = 1.5;
    public static double MAX_SETTLE_TIME_SECONDS = 6.0;
    public static double STABLE_TOLERANCE = 15.0;      // ticks/s change per check
    public static double STABLE_CHECK_SECONDS = 0.25;

    public static int SAMPLES_PER_STEP = 20;
    public static double SAMPLE_INTERVAL_SECONDS = 0.05;

    // Steps slower than this are in the static-friction dead zone; skip them
    public static double MIN_VALID_VELOCITY = 20.0;    // ticks/s

    public static boolean REVERSE = false;

    private final TelemetryTable table = Telemetry.table("Flywheel SysId Tuner");

    private final List<Double> velocities = new ArrayList<>();
    private final List<Double> powers = new ArrayList<>();

    private DcMotorEx motor;

    private int stepIndex;
    private double currentPower;

    private long stepStartTime;
    private long lastSampleTime;
    private long lastStableCheckTime;
    private double lastStableCheckVelocity;

    private double velocitySum;
    private int sampleCount;

    private boolean settling;
    private boolean finished;

    /**
     * Fits velocity = a + b * power (power is exact, velocity is noisy),
     * then inverts to the feedforward form power = kS + kV * velocity.
     * Returns {kS, kV, R^2}.
     */
    private static double[] fitFeedforward(List<Double> powerValues, List<Double> velocityValues) {
        int n = powerValues.size();
        if (n < 2) {
            return new double[]{Double.NaN, Double.NaN, Double.NaN};
        }

        double meanP = 0, meanV = 0;
        for (int i = 0; i < n; i++) {
            meanP += powerValues.get(i);
            meanV += velocityValues.get(i);
        }
        meanP /= n;
        meanV /= n;

        double sPV = 0, sPP = 0;
        for (int i = 0; i < n; i++) {
            double dp = powerValues.get(i) - meanP;
            double dv = velocityValues.get(i) - meanV;
            sPV += dp * dv;
            sPP += dp * dp;
        }

        if (sPP == 0 || sPV == 0) {
            return new double[]{Double.NaN, Double.NaN, Double.NaN};
        }

        double b = sPV / sPP;          // ticks/s per unit power
        double a = meanV - b * meanP;  // velocity intercept

        double residualSum = 0, totalSum = 0;
        for (int i = 0; i < n; i++) {
            double predicted = a + b * powerValues.get(i);
            double residual = velocityValues.get(i) - predicted;
            residualSum += residual * residual;

            double deviation = velocityValues.get(i) - meanV;
            totalSum += deviation * deviation;
        }
        double rSquared = totalSum == 0 ? Double.NaN : 1.0 - residualSum / totalSum;

        double kV = 1.0 / b;
        double kS = -a / b;

        return new double[]{kS, kV, rSquared};
    }

    private double readVelocity() {
        double v = motor.getVelocity();
        return REVERSE ? -v : v;
    }

    private double commandedPower() {
        return REVERSE ? -currentPower : currentPower;
    }

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotorEx.class, "flywheel");

        stepIndex = 0;
        currentPower = START_POWER;
        settling = true;
        finished = false;

        velocities.clear();
        powers.clear();

        table.log("Status", "Ready");
        table.log("Start Power", START_POWER);
        table.log("End Power", END_POWER);
        table.log("Power Step", POWER_STEP);
        table.log("Velocity", readVelocity());
    }

    @Override
    public void init_loop() {
        table.log("Velocity", readVelocity());
    }

    @Override
    public void start() {
        beginStep();
    }

    @Override
    public void loop() {
        // Always log velocity, every loop, in every state
        table.log("Velocity", readVelocity());

        if (finished) {
            motor.setPower(0);
            table.log("Status", "Complete");
            return;
        }

        long now = System.nanoTime();
        motor.setPower(commandedPower());

        table.log("Power", currentPower);

        if (settling) {
            double elapsed = (now - stepStartTime) / 1e9;
            table.log("Status", "Settling");
            table.log("Elapsed (s)", elapsed);

            boolean timedOut = elapsed >= MAX_SETTLE_TIME_SECONDS;
            boolean stable = false;

            if ((now - lastStableCheckTime) / 1e9 >= STABLE_CHECK_SECONDS) {
                double v = readVelocity();
                stable = Math.abs(v - lastStableCheckVelocity) < STABLE_TOLERANCE;
                lastStableCheckVelocity = v;
                lastStableCheckTime = now;
            }

            if (timedOut || (elapsed >= MIN_SETTLE_TIME_SECONDS && stable)) {
                settling = false;
                velocitySum = 0;
                sampleCount = 0;
                lastSampleTime = now;
            }
            return;
        }

        table.log("Status", "Sampling");

        if ((now - lastSampleTime) / 1e9 >= SAMPLE_INTERVAL_SECONDS) {
            lastSampleTime = now;

            velocitySum += readVelocity();
            sampleCount++;

            table.log("Sample Count", sampleCount);
        }

        if (sampleCount >= SAMPLES_PER_STEP) {
            recordStep();

            stepIndex++;
            currentPower = START_POWER + stepIndex * POWER_STEP;

            if (currentPower > END_POWER + 1e-9) {
                finish();
            } else {
                beginStep();
            }
        }
    }

    private void beginStep() {
        settling = true;
        stepStartTime = System.nanoTime();
        lastStableCheckTime = stepStartTime;
        lastStableCheckVelocity = readVelocity();
        velocitySum = 0;
        sampleCount = 0;

        motor.setPower(commandedPower());

        table.log("Step Power", currentPower);
    }

    private void recordStep() {
        if (sampleCount == 0) {
            return;
        }

        double avgVelocity = velocitySum / sampleCount;
        table.log("Average Velocity", avgVelocity);

        // Skip dead-zone steps where the wheel barely moved
        if (avgVelocity < MIN_VALID_VELOCITY) {
            table.log("Last Step", "Skipped (too slow)");
            return;
        }

        velocities.add(avgVelocity);
        powers.add(currentPower);

        table.log("Recorded Power", currentPower);
        table.log("Data Points", velocities.size());

        double[] fit = fitFeedforward(powers, velocities);
        table.log("kS Estimate", fit[0]);
        table.log("kV Estimate", fit[1]);
        table.log("R^2", fit[2]);
    }

    private void finish() {
        finished = true;
        motor.setPower(0);

        if (velocities.size() >= 2) {
            double[] fit = fitFeedforward(powers, velocities);

            table.log("Final kS", fit[0]);
            table.log("Final kV", fit[1]);
            table.log("Final R^2", fit[2]);
            table.log("Total Data Points", velocities.size());
        } else {
            table.log("Status", "Insufficient Data");
        }
    }

    @Override
    public void stop() {
        if (motor != null) {
            motor.setPower(0);
        }
    }
}