import android.os.Environment;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryType;
import dev.nextftc.telemetry.nt.NT4Backend;
import dev.nextftc.telemetry.nt.NT4Server;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.hardware.devices.SimMotor;
import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.ascope.SourceType;
import org.codeblooded.ftcodesim.ascope.boundaries.RobotGeometry;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.codeblooded.ftcodesim.hardware.devices.*;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedDrivetrain;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedMecanum;
import org.codeblooded.ftcodesim.simulator.SimConfig;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimMecanumConfig;
import org.codeblooded.ftcodesim.input.DefaultKeybinds;
import org.codeblooded.ftcodesim.simulator.FTCodeSim;
import org.firstinspires.ftc.teamcode.control.ShootingController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.PoseStructs;
import org.junit.Test;
import org.junit.runner.RunWith;
import org.robolectric.RobolectricTestRunner;
import org.robolectric.annotation.Config;
import java.io.IOException;

@RunWith(RobolectricTestRunner.class)
@Config(shadows = ShadowAppUtil.class)
public class Simulate {
    @Test
    public void test() throws IOException, InterruptedException {
        SimMecanumConfig config = new SimMecanumConfig();
        config.frontLeftMotorName = "frontLeft";
        config.frontRightMotorName = "frontRight";
        config.backLeftMotorName = "backLeft";
        config.backRightMotorName = "backRight";
        config.wheelbase = 16;
        config.trackWidth = 16;
        config.wheelRadius = 1.889765;
        config.staticVelocityRegion = 4;
        config.staticFriction = 30;

        config.maxAcceleration = 250;
        config.turnNaturalDeceleration = 2.5;
        config.maxTurnAccel = 10;
        config.maxAngularVelocity = 8;
        config.field = SeasonField.BIOBUZZ;

        config.robotGeometry = new RobotGeometry(6.15 * 2, 7.28 * 2, 0, 0);
        config.robotModel = SourceType.ROBOT_MECANUM_BASE;

        config.foresightConfig = Constants.foresightConfig;

        SimulatedDrivetrain drivetrain = new SimulatedMecanum(config);

        SimHardwareMap simHardwareMap = new SimHardwareMap();
        simHardwareMap.register(drivetrain);
        simHardwareMap.register("octoquad", new SimOctoquad(drivetrain));
        simHardwareMap.register("pinpoint", new SimPinpoint(drivetrain));
        simHardwareMap.register("lowerIntake", simHardwareMap.motor(2000));
        simHardwareMap.register("upperIntake", simHardwareMap.motor(2000));

        SimMotor flywheel = simHardwareMap.motor(8000);
        flywheel.setLoad(10);
        simHardwareMap.register("flywheel", flywheel);

        SimMotor turret = simHardwareMap.motor(50, 8192 / (38.0 / 120.0));
        turret.setDirection(DcMotorSimple.Direction.REVERSE);
        turret.setEncoderFollowsDirection(false);
        turret.setLoad(1);
        simHardwareMap.register("turret", turret);
        simHardwareMap.register("corbicula", new ServoEx());
        simHardwareMap.register("pollenSensor1", new SimTouchSensor());
        simHardwareMap.register("pollenSensor2", new SimTouchSensor());
        simHardwareMap.register("pollenSensor3", new SimTouchSensor());
        simHardwareMap.register("pollenSensor4", new SimTouchSensor());

        SimConfig simConfig = new SimConfig();
        simConfig.gamepad1Keybinds = new DefaultKeybinds();
        simConfig.gamepad2Keybinds = new DefaultKeybinds();
        simConfig.simHardwareMap = simHardwareMap;
        simConfig.loopTimeMs = 10;
        simConfig.field = SeasonField.BIOBUZZ;
        simConfig.autoConfigureAscope = true;
//
//        RLOGTelemetry simBackend = new RLOGTelemetry();
//        Telemetry.getRegistry().register(simBackend);

        PoseStructs.register();

        NT4Server server = new NT4Server(5810);
        NT4Backend backend = new NT4Backend(server);
        Telemetry.getRegistry().register(backend);
        server.start();

        FTCodeSim sim = new FTCodeSim(simConfig);

        Thread loggingThread = new Thread(() -> {
            double hiveHeight = 59.55;

            while (sim.windowIsRunning()) {
                new MotionVector(
                        141.5-ShootingController.hivePositionLeft.x(),
                        ShootingController.hivePositionLeft.y()
                ).log3d("Hive/Left", hiveHeight);

                new MotionVector(
                        141.5-ShootingController.hivePositionRight.x(),
                        ShootingController.hivePositionRight.y()
                ).log3d("Hive/Right", hiveHeight);

                try {
                    Thread.sleep(100);
                } catch (InterruptedException e) {
                    return;
                }
            }
        });

        loggingThread.setDaemon(true);
        loggingThread.start();

        Thread loggingThread2 = new Thread(() -> {

            while (sim.windowIsRunning()) {
                try {
                    Thread.sleep(15000);
                } catch (InterruptedException e) {
                    throw new RuntimeException(e);
                }

                System.out.println("TELEPORTED");
                drivetrain.setPosition(new MotionVector(72,72,0));
            }
        });

        loggingThread2.setDaemon(true);
        loggingThread2.start();

        sim.run();

        server.close();
        //simBackend.close();
    }
}
