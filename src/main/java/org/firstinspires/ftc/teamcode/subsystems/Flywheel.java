package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryTable;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.control.VelocityController;
import org.firstinspires.ftc.teamcode.util.Context;
import org.firstinspires.ftc.teamcode.util.Profiler;

import static com.pedropathing.ivy.commands.Commands.infinite;

@Config
public class Flywheel {
    public static VelocityController.Coefficients pidCoefficients = new VelocityController.Coefficients(0.0005, 0.00038, 0.039);
    public final VelocityController velocityController = new VelocityController(() -> pidCoefficients);

    public static double fullPowerTicksThreshold = 70;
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

    public void setEnabled(boolean enabled) {
        mode = enabled ?  Mode.VELOCITY : Mode.OFF;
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
                    velocityController.reset();
                    break;
                case VELOCITY:
                    double velocity = motor.getVelocity();
                    double error = (target - velocity);
                    double power;
                    if (Math.abs(error) > fullPowerTicksThreshold) {
                        power = target > velocity ? 1 : 0;
                    }
                    else {
                        power = velocityController.calculate(target, error);
                    }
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