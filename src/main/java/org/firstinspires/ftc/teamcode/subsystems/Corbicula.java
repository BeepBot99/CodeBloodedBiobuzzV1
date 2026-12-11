package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryTable;
import dev.nullftc.profiler.Profiler;
import org.firstinspires.ftc.teamcode.util.Context;

import static com.pedropathing.ivy.commands.Commands.infinite;

@Config
public class Corbicula {
    public static double upPosition = 0.22;
    public static double downPosition = 0.635;

    private final Servo servo;
    private final PwmControl pwmControl;
    private final TelemetryTable table = Telemetry.table("Corbicula");
    private Mode mode = Mode.UP;
    private final Profiler profiler;

    public Corbicula(Context context) {
        this.servo = context.servo("corbicula");
        this.pwmControl = context.pwmControl("corbicula");
        this.profiler = context.profiler;
    }

    public void down() {
        mode = Mode.DOWN;
    }

    public void up() {
        mode = Mode.UP;
    }

    public void off() {
        mode = Mode.OFF;
    }

    public Command periodic() {
        return infinite(() -> {
            profiler.start("Corbicula");
            switch (mode) {
                case UP:
                    pwmControl.setPwmEnable();
                    servo.setPosition(upPosition);
                    break;
                case DOWN:
                    pwmControl.setPwmEnable();
                    servo.setPosition(downPosition);
                    break;
                case OFF:
                    pwmControl.setPwmDisable();
                    break;
            }

            table.log("Position", servo.getPosition());
            table.log("Mode", mode);
            profiler.end("Corbicula");
        });
    }

    enum Mode {
        UP,
        DOWN,
        OFF
    }
}
