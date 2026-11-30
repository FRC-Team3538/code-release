package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Hertz;

import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.controls.StrobeAnimation;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.RGBWColor;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants.LEDConfig;

public class LEDs extends SubsystemBase {
  private CANdle candle;
  private final LEDConfig config;

  public LEDs(LEDConfig config) {
    this.config = config;
    this.candle = config.CANdleID().CANdle();
  }

  private SolidColor solidColor = new SolidColor(0, 22);

  private void setColor(Color color) {
    candle.clearAllAnimations();
    candle.setControl(solidColor.withColor(new RGBWColor(color)));
  }

  private StrobeAnimation blink = new StrobeAnimation(0, 22).withFrameRate(Hertz.of(10));

  private void blinkColor(Color color) {
    candle.setControl(blink.withColor(new RGBWColor(color)));
  }

  private RainbowAnimation rainbow = new RainbowAnimation(0, 22).withFrameRate(Hertz.of(500));

  private void rainbow() {
    candle.setControl(rainbow);
  }

  public void updateCANdle(
      boolean intakeJammed,
      boolean DefaultMode,
      boolean turretAligned,
      boolean shooterAtSpeed,
      boolean rotorJammed,
      boolean rollerJammed,
      boolean firing) {
    if (intakeJammed) {
      rainbow();
      return;
    }
    if (!DefaultMode) {
      setColor(Color.kBlue);
      return;
    }
    if (!turretAligned) {
      setColor(Color.kYellow);
      return;
    }
    if (!shooterAtSpeed) {
      setColor(Color.kRed);
      return;
    }
    if (rotorJammed) {
      setColor(Color.kPurple);
      return;
    }
    if (rollerJammed) {
      blinkColor(Color.kPurple);
      return;
    }
    if (firing) {
      setColor(Color.kGreen);
      return;
    }

    if (DefaultMode && turretAligned && shooterAtSpeed && !firing) {
      blinkColor(Color.kBlue);
      return;
    }
    setColor(Color.kBlack);
  }
}
