package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryTable;
import org.firstinspires.ftc.teamcode.util.Profiler;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.util.Context;

import java.util.function.Supplier;

import static com.pedropathing.ivy.commands.Commands.*;

@Config
public final class Turret {
    private static final double TICKS_PER_REVOLUTION = 8192 / (38.0 / 120.0);
    public static double minimumAngleDegrees = 0;
    public static double incrementDegrees = 2.5;
    public static double kP = 0.025;
    public static double kD = 0.0009;
    public static double kI = 0;
    public static double iZone = 2;
    public static double maxIntegral = 0.2;
    public static boolean logCurrent = false;

    private static double transferAngle = 0;
    private final Profiler profiler;

    private final Controller controller = Controller.sum(
            Controller.proportional(() -> kP),
            Controller.derivative(() -> kD),
            integral(() -> kI, () -> iZone, () -> maxIntegral)
    );
    private final DcMotorEx motor;
    private final Context context;
    private final TelemetryTable table = Telemetry.table("Turret");

    private double targetDegrees = 0;
    private Mode mode = Mode.OFF;
    private double angleOffsetDegrees = 0;

    public Turret(Context context) {
        this.context = context;
        this.profiler = context.profiler;
        motor = context.motor("turret");

        usePreviousStartingAngle();
    }

    public static void setTransferAngle(double angle) {
        transferAngle = angle;
    }

    private double legalizeAngle(double angle) {
        return ((angle - minimumAngleDegrees) % 360 + 360) % 360 + minimumAngleDegrees;
    }

    private double getRawAngleDegrees() {
        return motor.getCurrentPosition() / TICKS_PER_REVOLUTION * 360;
    }

    private double getRawDegreesPerSecond() {
        return motor.getVelocity() / TICKS_PER_REVOLUTION * 360;
    }

    public double getAngleDegrees() {
        return getRawAngleDegrees() + angleOffsetDegrees;
    }

    private void setAngleDegrees(double angle) {
        angleOffsetDegrees = angle - getRawAngleDegrees();
    }

    public void off() {
       mode = Mode.OFF;
    }

    public void on() {
        mode = Mode.POSITION;
    }

    public void usePreviousStartingAngle() {
        setAngleDegrees(transferAngle);
    }

    public double getTargetDegrees() {
        return targetDegrees;
    }

    public void setTargetDegrees(double targetDegrees) {
        this.targetDegrees = legalizeAngle(targetDegrees);
    }

    public void moveLeft() {
        setAngleDegrees(getAngleDegrees() - incrementDegrees);
    }

    public void moveRight() {
        setAngleDegrees(getAngleDegrees() + incrementDegrees);
    }

    public void setStartingAngle(double angle) {
        setAngleDegrees(angle);
    }

    public void toggle() {
        mode = mode == Mode.OFF ? Mode.POSITION : Mode.OFF;
    }

    public void setEnabled(boolean enabled) {
        mode = enabled ? Mode.POSITION : Mode.OFF;
    }

    public Command periodic() {
        return infinite(() -> {
            profiler.start("Turret");
            double current = getAngleDegrees();
            double error = targetDegrees - current;

            switch (mode) {
                case POSITION:
                    motor.setPower(-controller.calculate(targetDegrees, error));
                    break;
                case OFF:
                    motor.setPower(0);
                    controller.reset();
                    break;
            }


            table.log("Angle", current);
            table.log("Target", targetDegrees);
            table.log("Error", error);
            table.log("Power", motor.getPower());
            table.log("Velocity", getRawDegreesPerSecond());
            table.log("velocityFromPosition", (transferAngle - current) / context.loopTimer.seconds());
            table.log("Mode", mode);

            if (logCurrent) table.log("CurrentAMPS", motor.getCurrent(CurrentUnit.AMPS));

            transferAngle = current;
            profiler.end("Turret");
        });
    }

    enum Mode {
        POSITION,
        OFF
    }

    private static Controller integral(
            Supplier<Double> kI,
            Supplier<Double> iZone,
            Supplier<Double> maxPower
    ) {
        return new Controller() {
            private double integral = 0;
            double previousTime;
            double dt;
            private double lastError;

            @Override
            public double calculate(double target, double error) {
                double now = System.nanoTime();

                if (this.previousTime == 0) {
                    this.previousTime = now;
                    return 0;
                }

                dt = (now - previousTime) * 1e-9;
                previousTime = now;

                double gain = kI.get();

                if (Math.abs(error) > iZone.get() || gain == 0) {
                    integral = 0;
                    return 0;
                }

                if (Math.signum(lastError) != Math.signum(error)) {
                    integral = 0;
                }

                integral += error * dt;

                double limit = maxPower.get() / Math.abs(gain);
                integral = Math.max(-limit, Math.min(limit, integral));

                lastError = error;

                return gain * integral;
            }

            @Override
            public void reset() {
                integral = 0;
                previousTime = 0;
                dt = 0;
            }
        };
    }
}
