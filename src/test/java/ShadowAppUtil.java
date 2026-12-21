import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.robolectric.annotation.Implementation;
import org.robolectric.annotation.Implements;
import org.robolectric.util.ReflectionHelpers;

import java.io.File;

@Implements(AppUtil.class)
public final class ShadowAppUtil {
    @Implementation
    protected static void __staticInitializer__() {
        ReflectionHelpers.setStaticField(AppUtil.class, "FIRST_FOLDER",
                new File("build/sim").getAbsoluteFile());
    }
}