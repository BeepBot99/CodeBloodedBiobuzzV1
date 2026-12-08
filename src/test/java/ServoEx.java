import androidx.annotation.NonNull;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.ServoConfigurationType;

public class ServoEx extends ServoImplEx {
    public ServoEx() {
        super(new ServoControllerEx() {
            @Override
            public void setServoPwmRange(int servo, @NonNull PwmRange range) {

            }

            @NonNull
            @Override
            public PwmRange getServoPwmRange(int servo) {
                return null;
            }

            @Override
            public void setServoPwmEnable(int servo) {

            }

            @Override
            public void setServoPwmDisable(int servo) {

            }

            @Override
            public boolean isServoPwmEnabled(int servo) {
                return false;
            }

            @Override
            public void setServoType(int servo, ServoConfigurationType servoType) {

            }

            @Override
            public void setPulseWidth(int servo, double usWidth) {

            }

            @Override
            public double getPulseWidth(int servo) {
                return 0;
            }

            @Override
            public void pwmEnable() {

            }

            @Override
            public void pwmDisable() {

            }

            @Override
            public PwmStatus getPwmStatus() {
                return null;
            }

            @Override
            public void setServoPosition(int servo, double position) {

            }

            @Override
            public double getServoPosition(int servo) {
                return 0;
            }

            @Override
            public void forgetLastKnownPosition(int servo) {

            }

            @Override
            public Manufacturer getManufacturer() {
                return null;
            }

            @Override
            public String getDeviceName() {
                return "";
            }

            @Override
            public String getConnectionInfo() {
                return "";
            }

            @Override
            public int getVersion() {
                return 0;
            }

            @Override
            public void resetDeviceConfigurationForOpMode() {

            }

            @Override
            public void close() {

            }
        }, 0, new ServoConfigurationType());
    }
}
