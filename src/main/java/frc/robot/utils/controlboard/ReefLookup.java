package frc.robot.utils.controlboard;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.utils.Constants.ControlBoardConstants;
import frc.robot.utils.Constants.OTFPaths;
import java.util.Map;

/**
 * Lookup tables mapping Control Board reef identifiers (A–L) to field poses and algae heights.
 */
public final class ReefLookup {
    private ReefLookup() {}

    public record HeadingResult(double closestHeading, boolean usingFront) {}

    public record AlgaePair(Pose2d endPose, AlgaeHeight algaeHeight) {}

    public enum AlgaeHeight {
        HIGH,
        LOW
    }

    public static final Map<String, AlgaePair> algaePoses = Map.ofEntries(
        Map.entry(ControlBoardConstants.REEF_LOCATION_A, new AlgaePair(OTFPaths.ALGAE_LOCATION_AB, AlgaeHeight.HIGH)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_B, new AlgaePair(OTFPaths.ALGAE_LOCATION_AB, AlgaeHeight.HIGH)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_C, new AlgaePair(OTFPaths.ALGAE_LOCATION_CD, AlgaeHeight.LOW)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_D, new AlgaePair(OTFPaths.ALGAE_LOCATION_CD, AlgaeHeight.LOW)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_E, new AlgaePair(OTFPaths.ALGAE_LOCATION_EF, AlgaeHeight.HIGH)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_F, new AlgaePair(OTFPaths.ALGAE_LOCATION_EF, AlgaeHeight.HIGH)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_G, new AlgaePair(OTFPaths.ALGAE_LOCATION_GH, AlgaeHeight.LOW)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_H, new AlgaePair(OTFPaths.ALGAE_LOCATION_GH, AlgaeHeight.LOW)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_I, new AlgaePair(OTFPaths.ALGAE_LOCATION_IJ, AlgaeHeight.HIGH)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_J, new AlgaePair(OTFPaths.ALGAE_LOCATION_IJ, AlgaeHeight.HIGH)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_K, new AlgaePair(OTFPaths.ALGAE_LOCATION_KL, AlgaeHeight.LOW)),
        Map.entry(ControlBoardConstants.REEF_LOCATION_L, new AlgaePair(OTFPaths.ALGAE_LOCATION_KL, AlgaeHeight.LOW))
    );

    public static final Map<String, Pose2d> coralPoses = Map.ofEntries(
        Map.entry(ControlBoardConstants.REEF_LOCATION_A, OTFPaths.CORAL_LOCATION_A),
        Map.entry(ControlBoardConstants.REEF_LOCATION_B, OTFPaths.CORAL_LOCATION_B),
        Map.entry(ControlBoardConstants.REEF_LOCATION_C, OTFPaths.CORAL_LOCATION_C),
        Map.entry(ControlBoardConstants.REEF_LOCATION_D, OTFPaths.CORAL_LOCATION_D),
        Map.entry(ControlBoardConstants.REEF_LOCATION_E, OTFPaths.CORAL_LOCATION_E),
        Map.entry(ControlBoardConstants.REEF_LOCATION_F, OTFPaths.CORAL_LOCATION_F),
        Map.entry(ControlBoardConstants.REEF_LOCATION_G, OTFPaths.CORAL_LOCATION_G),
        Map.entry(ControlBoardConstants.REEF_LOCATION_H, OTFPaths.CORAL_LOCATION_H),
        Map.entry(ControlBoardConstants.REEF_LOCATION_I, OTFPaths.CORAL_LOCATION_I),
        Map.entry(ControlBoardConstants.REEF_LOCATION_J, OTFPaths.CORAL_LOCATION_J),
        Map.entry(ControlBoardConstants.REEF_LOCATION_K, OTFPaths.CORAL_LOCATION_K),
        Map.entry(ControlBoardConstants.REEF_LOCATION_L, OTFPaths.CORAL_LOCATION_L)
    );
}
