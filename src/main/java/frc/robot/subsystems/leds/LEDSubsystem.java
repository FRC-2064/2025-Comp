package frc.robot.subsystems.leds;

import com.ctre.phoenix.led.CANdle;
import com.ctre.phoenix.led.CANdle.LEDStripType;
import com.ctre.phoenix.led.CANdleConfiguration;
import com.ctre.phoenix.led.RainbowAnimation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utils.Constants.LEDConstants;

/**
 * Controls the robot's CANdle addressable LED strip.
 */
public class LEDSubsystem extends SubsystemBase {
    private final CANdle candle = new CANdle(LEDConstants.CANDLE_ID);

    public LEDSubsystem() {
        CANdleConfiguration config = new CANdleConfiguration();
        config.stripType = LEDStripType.GRB;
        candle.configAllSettings(config);
        candle.clearAnimation(0);
        off();
    }

    public void climbed() {
        candle.animate(new RainbowAnimation(1, 1, LEDConstants.NUM_LEDS));
    }

    public void off() {
        candle.clearAnimation(0);
        candle.setLEDs(0, 0, 0);
    }
}
