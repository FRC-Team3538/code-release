package frc.robot;

import edu.wpi.first.wpilibj.Timer;

public class CountdownTimer {
  private final double startTime;
  private final Timer timer = new Timer();

  public CountdownTimer(double startTime) {
    this.startTime = startTime;
  }

  public double get() {
    return startTime - timer.get();
  }

  public void reset() {
    timer.reset();
  }

  public void start() {
    timer.start();
  }

  public void restart() {
    timer.restart();
  }

  public void stop() {
    timer.stop();
  }

  public boolean isFinished() {
    return timer.hasElapsed(startTime);
  }
}
