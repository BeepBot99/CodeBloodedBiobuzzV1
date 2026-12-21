package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryTable;
import org.firstinspires.ftc.teamcode.control.VelocityController;
import org.firstinspires.ftc.teamcode.util.Profiler;
import org.firstinspires.ftc.teamcode.util.Context;

import static com.pedropathing.ivy.commands.Commands.*;

@Config
public final class Intake {
    public static boolean logCurrent = false;
    public static VelocityController.Coefficients lowerControlCoefficients = new VelocityController.Coefficients(0.005,0.0042,0.9);
    public static VelocityController.Coefficients upperControlCoefficients = new VelocityController.Coefficients(0, 0,0);
    public static double shootMs = 2000;

    public final IntakeShaft lower;
    public final IntakeShaft upper;
    private final TelemetryTable table = Telemetry.table("Intake");
    private final Profiler profiler;

    public Intake(Context context) {
        profiler = context.profiler;
        lower = new IntakeShaft(
                context,
                context.motor("lowerIntake"),
                1,
                700,
                IntakeShaft.Mode.POWER,
                table.table("Lower"),
                new VelocityController(() -> lowerControlCoefficients)
        );
        upper = new IntakeShaft(
                context,
                context.motor("upperIntake"),
                0.5,
                200,
                IntakeShaft.Mode.POWER,
                table.table("Upper"),
                new VelocityController(() -> upperControlCoefficients)
        );
    }

    public Command shoot() {
        return instant(() -> {
            upper.on();
            lower.on();
        }).then(waitMs(shootMs)).then(instant(() -> {
            upper.off();
            lower.off();
        }));
    }

    public Command periodic() {
        return infinite(() -> {
            profiler.start("Intake");
            upper.periodic(logCurrent);
            lower.periodic(logCurrent);
            profiler.end("Intake");
        });
    }
}