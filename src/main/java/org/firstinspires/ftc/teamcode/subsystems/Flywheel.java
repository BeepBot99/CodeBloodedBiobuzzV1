package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryTable;
import dev.nullftc.profiler.Profiler;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.util.Context;

import static com.pedropathing.ivy.commands.Commands.infinite;

@Config
public class Flywheel {
    public static double kP = 0.008;
    public static double kV = 0.000328;
    public static double kS = 0.064;
    private final Profiler profiler;

    public static boolean logCurrent = false;
    private final DcMotorEx motor;
    private final TelemetryTable table = Telemetry.table("Flywheel");
    private double target = 0;
    private Mode mode = Mode.OFF;

    public Flywheel(Context context) {
        motor = context.motor("flywheel");
        profiler = context.profiler;
    }

    public void off() {
        mode = Mode.OFF;
    }

    public void on() {
        mode = Mode.VELOCITY;
    }

    public void toggle() {
        mode = mode == Mode.OFF ? Mode.VELOCITY : Mode.OFF;
    }

    public double getTarget() {
        return target;
    }

    public void setTarget(double target) {
        this.target = target;
    }

    public boolean atTarget() {
        return Math.abs(motor.getVelocity() - target) < 30;
    }

    public Command periodic() {
        return infinite(() -> {
            profiler.start("Flywheel");
            switch (mode) {
                case OFF:
                    motor.setPower(0);
                    break;
                case VELOCITY:
                    double velocity = motor.getVelocity();
                    double power = kP * (target - velocity) + kV * target + kS * Math.signum(target);
                    motor.setPower(power);
                    break;
            }

            table.log("Velocity", motor.getVelocity());
            table.log("Target", target);
            table.log("Power", motor.getPower());
            table.log("Mode", mode);

            if (logCurrent) {
                table.log("Current", motor.getCurrent(CurrentUnit.AMPS));
            }
            profiler.end("Flywheel");
        });
    }

    enum Mode {
        OFF,
        VELOCITY
    }
}

