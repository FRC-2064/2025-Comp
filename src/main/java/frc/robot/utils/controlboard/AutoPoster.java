package frc.robot.utils.controlboard;

import edu.wpi.first.wpilibj.Filesystem;
import java.io.File;

/**
 * Publishes available PathPlanner autonomous routine names to the Control Board.
 */
public final class AutoPoster {
    private AutoPoster() {}

    public static void postAutos() {
        File autosDir = new File(Filesystem.getDeployDirectory(), "pathplanner/autos");
        File[] autos = autosDir.listFiles((dir, name) -> name.endsWith(".auto"));
        if (autos == null) {
            return;
        }

        String[] autoNames = new String[autos.length];
        for (int i = 0; i < autos.length; i++) {
            autoNames[i] = autos[i].getName().replace(".auto", "");
        }

        ControlBoardHelpers.setAutos(autoNames);
    }
}
