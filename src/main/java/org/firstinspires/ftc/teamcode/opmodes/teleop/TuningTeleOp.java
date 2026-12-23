package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import dev.anygeneric.blazeftc_pedro.Pedro3SingleDataLocalizer;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.ftc.FtcTelemetry;
import org.firstinspires.ftc.teamcode.opmodes.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.IntakeShaft;

import static com.pedropathing.ivy.Scheduler.schedule;
import static org.firstinspires.ftc.teamcode.util.Context.useBlaze;


@TeleOp(name = "Tuning TeleOp", group = "Tuning")
@Config("Tuning")
public class TuningTeleOp extends RobotOpMode {
    public static double flywheelTarget = 0;
    public static double upperIntakeSetpoint = 0.5;
    public static double lowerIntakeSetpoint = 1;
    public static boolean lowerIntakeVelocityMode = false;
    public static boolean upperIntakeVelocityMode = false;
    public static double turretDegrees = 0;
    public static boolean autoAim = true;
    public static boolean disableCorbicula = false;
    public static boolean enableTransfer = false;
    public static boolean enableIntake = false;
    public static boolean enableFlywheel = false;
    public static boolean enableTurret = false;

    @Override
    public void init_loop() {
        Telemetry.log("Robot/Loop/Time (ms)", loopTimer.milliseconds());
        loopTimer.reset();

        FtcTelemetry.update();
    }

    @Override
    public void loop() {
        wrapLoop(() -> {
            drivetrain.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

            if (gamepad1.right_bumper || enableIntake) intake.lower.set(lowerIntakeVelocityMode ? IntakeShaft.Mode.VELOCITY : IntakeShaft.Mode.POWER, lowerIntakeSetpoint);
            else intake.lower.off();

            if (gamepad1.leftBumperWasPressed()) enableFlywheel = !enableFlywheel;
            flywheel.setEnabled(enableFlywheel);
            flywheel.setTarget(flywheelTarget);

            if (gamepad1.right_trigger_pressed || enableTransfer) intake.upper.set(upperIntakeVelocityMode ? IntakeShaft.Mode.VELOCITY : IntakeShaft.Mode.POWER, upperIntakeSetpoint);
            else intake.upper.off();

            if (gamepad1.left_trigger_pressed) corbicula.down();
            else if (disableCorbicula) corbicula.off();
            else corbicula.off();

            if (gamepad1.triangleWasPressed()) enableTurret = !enableTurret;
            turret.setEnabled(enableTurret);

            if (autoAim) shootingController.aim(drivetrain.pose(), drivetrain.velocity());
            else turret.setTargetDegrees(turretDegrees - Math.toDegrees(drivetrain.pose().heading()));
        });
    }
}
